//! Runs programs and jogging against the virtual robot. The real arm follows the resulting joint angles.
use crate::expr::{Vars, eval};
use crate::kin::{Joints, Pose, wrap};
use crate::plan::{self, Traj};
use crate::program::{Cmd, HOME, Node, Project, Target, describe};
use crate::world::{Item, collision, deeper, drop_item};
use std::collections::HashMap;

/// Simulated input signals, 0 or 1.
pub const INPUTS: [&str; 8] = ["in1", "in2", "in3", "in4", "in5", "in6", "in7", "in8"];

#[derive(Clone, Debug)]
enum Op {
    Do(Node),
    JumpIfNot(Node, String, usize),
    Jump(usize),
    LoopInit(Node, usize),
    LoopTest(usize, usize),
    Ret,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State { Idle, Running, Paused, Fault }

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Jog { Joint([f64; 6]), Cart([f64; 6]) }

#[derive(Clone)]
struct Active { traj: Traj, t: f64, node: u64, blend: f64 }

#[derive(Clone)]
struct CallFrame { ret: usize, loops: HashMap<usize, f64> }

#[derive(Clone)]
struct Vm {
    ops: Vec<Op>,
    entry: HashMap<String, usize>,
    pc: usize,
    calls: Vec<CallFrame>,
    frame: Option<crate::program::Frame>,
    /// Joint angles at the end of everything planned so far.
    planned: Joints,
    skip_break: bool,
    steps_left: Option<u32>,
}

#[derive(Clone)]
enum Waiting { Time(f64), Cond(String) }

enum Next { Motion(Active), Wait, Again, Blocked, End, Pause }

#[derive(Clone)]
pub struct Controller {
    pub q: Joints,
    pub state: State,
    pub node: Option<u64>,
    pub vars: Vars,
    pub items: Vec<Item>,
    pub held: Option<(usize, [f64; 3])>,
    pub tool: f64,
    pub speed_override: f64,
    pub cycle: f64,
    pub last_cycle: Option<f64>,
    pub log: Vec<(bool, String)>,
    project: Project,
    vm: Option<Vm>,
    active: Option<Active>,
    next: Option<Active>,
    waiting: Option<Waiting>,
    ramp: f64,
    jog: Joints,
    jog_blocked: bool,
}

fn compile(project: &Project) -> Result<(Vec<Op>, HashMap<String, usize>), String> {
    fn block(b: &[Node], ops: &mut Vec<Op>) {
        for n in b.iter().filter(|n| n.enabled) {
            // Children are compiled separately, so the stored node does not need them.
            let bare = |cmd: Cmd| Node { id: n.id, enabled: true, breakpoint: n.breakpoint, cmd };
            match &n.cmd {
                Cmd::Comment { .. } => {}
                Cmd::If { cond, then, other } => {
                    let at = ops.len();
                    ops.push(Op::Jump(0));
                    block(then, ops);
                    let skip = ops.len();
                    ops.push(Op::Jump(0));
                    let head = bare(Cmd::If { cond: cond.clone(), then: vec![], other: vec![] });
                    ops[at] = Op::JumpIfNot(head, cond.clone(), ops.len());
                    block(other, ops);
                    ops[skip] = Op::Jump(ops.len());
                }
                Cmd::While { cond, body } => {
                    let at = ops.len();
                    ops.push(Op::Jump(0));
                    block(body, ops);
                    ops.push(Op::Jump(at));
                    let head = bare(Cmd::While { cond: cond.clone(), body: vec![] });
                    ops[at] = Op::JumpIfNot(head, cond.clone(), ops.len());
                }
                Cmd::Repeat { count, body } => {
                    let at = ops.len();
                    ops.push(Op::LoopInit(bare(Cmd::Repeat { count: count.clone(), body: vec![] }), at));
                    let test = ops.len();
                    ops.push(Op::Jump(0));
                    block(body, ops);
                    ops.push(Op::Jump(test));
                    ops[test] = Op::LoopTest(at, ops.len());
                }
                c => ops.push(Op::Do(bare(c.clone()))),
            }
        }
    }
    let mut ops = vec![];
    let mut entry = HashMap::new();
    for p in &project.programs {
        if entry.insert(p.name.clone(), ops.len()).is_some() { return Err(format!("two programs are called '{}'", p.name)); }
        block(&p.body, &mut ops);
        ops.push(Op::Ret);
    }
    Ok((ops, entry))
}

impl Controller {
    pub fn new(project: &Project) -> Self {
        Self {
            q: HOME, state: State::Idle, node: None, vars: project.vars.clone(), items: project.items.clone(), held: None,
            tool: 0.0, speed_override: 1.0, cycle: 0.0, last_cycle: None, log: vec![], project: project.clone(), vm: None,
            active: None, next: None, waiting: None, ramp: 0.0, jog: [0.0; 6], jog_blocked: false,
        }
    }

    pub fn note(&mut self, s: impl Into<String>) { self.log.push((false, s.into())); }

    pub fn fault(&mut self, s: impl Into<String>) {
        self.log.push((true, s.into()));
        self.state = State::Fault;
    }

    pub fn moving(&self) -> bool {
        (self.active.is_some() && self.ramp > 0.0) || self.jog.iter().any(|v| v.abs() > 1e-3)
    }

    /// Takes over robot, cell and point edits. Refused while a program is loaded for execution.
    pub fn sync(&mut self, p: &Project) {
        if self.vm.is_none() && self.active.is_none() {
            if self.project.items != p.items { self.items = p.items.clone(); self.held = None; }
            if self.project.vars != p.vars { self.vars = p.vars.clone(); }
            if self.project != *p { self.project = p.clone(); }
        }
    }

    pub fn reset_cell(&mut self) {
        self.items = self.project.items.clone();
        self.held = None;
    }

    pub fn start(&mut self, program: &str, step: bool) {
        if matches!(self.state, State::Paused | State::Running) { return self.resume(step); }
        self.abort();
        // Inputs keep their state. One that was never switched is off.
        let inputs: Vec<_> = INPUTS.iter().map(|k| (k.to_string(), self.vars.get(*k).copied().unwrap_or(0.0))).collect();
        self.vars = self.project.vars.clone();
        self.vars.extend(inputs);
        match compile(&self.project) {
            Err(e) => self.fault(e),
            Ok((ops, entry)) => {
                let Some(&pc) = entry.get(program) else { return self.fault(format!("no program '{program}'")) };
                self.vm = Some(Vm {
                    ops, entry, pc, calls: vec![CallFrame { ret: usize::MAX, loops: HashMap::new() }], frame: None,
                    planned: self.q, skip_break: false, steps_left: step.then_some(1),
                });
                self.tool = 0.0;
                self.cycle = 0.0;
                self.state = State::Running;
                self.note(format!("Started {program}"));
            }
        }
    }

    pub fn resume(&mut self, step: bool) {
        if let Some(vm) = &mut self.vm {
            vm.skip_break = true;
            vm.steps_left = step.then_some(1);
            self.state = State::Running;
        }
    }

    /// Brakes along the path; the program can continue.
    pub fn pause(&mut self) { if self.state == State::Running { self.state = State::Paused; } }

    /// Stops at once and unloads the program. Also clears a fault.
    pub fn abort(&mut self) {
        self.vm = None;
        self.active = None;
        self.next = None;
        self.waiting = None;
        self.ramp = 0.0;
        self.jog = [0.0; 6];
        self.node = None;
        self.state = State::Idle;
    }

    /// Moves to a pose outside any program, for example to a taught point.
    pub fn go_to(&mut self, q: &Joints, percent: f64) {
        if self.vm.is_some() { return self.note("Stop the program first"); }
        self.abort();
        match plan::ptp(&self.project.robot, &self.q, q, percent) {
            Err(e) => self.note(format!("Cannot move there: {e}")),
            Ok(traj) => {
                self.active = Some(Active { traj, t: 0.0, node: 0, blend: 0.0 });
                self.state = State::Running;
            }
        }
    }

    pub fn pose(&self) -> Pose { self.project.robot.fk(&self.q, self.tool) }

    fn target(&self, vm: &Vm, t: &Target) -> Result<(Joints, Pose), String> {
        let pt = self.project.points.iter().find(|p| p.name == t.point).ok_or(format!("no point '{}'", t.point))?;
        let mut o = [0.0; 3];
        for i in 0..3 { o[i] = eval(&t.offset[i], &self.vars)?; }
        let mut q = pt.q;
        q[5] = vm.planned[5];
        let cfg = &self.project.robot;
        let mut p = cfg.fk(&q, self.tool);
        if o == [0.0; 3] && vm.frame.is_none() { return Ok((q, p)); }
        p.x += o[0];
        p.y += o[1];
        p.z += o[2];
        if let Some(f) = &vm.frame {
            let (s, c) = f.rot.to_radians().sin_cos();
            (p.x, p.y) = (c * p.x - s * p.y + f.pos[0], s * p.x + c * p.y + f.pos[1]);
            p.z += f.pos[2];
        }
        let q = cfg.ik(&p, self.tool, &q).map_err(|_| format!("{} is not reachable", t.text()))?;
        Ok((q, p))
    }

    fn motion(&self, vm: &Vm, n: &Node) -> Result<Active, String> {
        let cfg = &self.project.robot;
        let from = &vm.planned;
        let (traj, blend) = match &n.cmd {
            Cmd::Ptp { to, speed, blend } => (plan::ptp(cfg, from, &self.target(vm, to)?.0, *speed)?, *blend),
            Cmd::Lin { to, speed, blend } => (plan::lin(cfg, from, &self.target(vm, to)?.1, self.tool, *speed)?, *blend),
            Cmd::Circ { via, to, speed, blend } =>
                (plan::circ(cfg, from, &self.target(vm, via)?.1, &self.target(vm, to)?.1, self.tool, *speed)?, *blend),
            Cmd::Gripper { angle } => { let mut q = *from; q[5] = *angle; (plan::ptp(cfg, from, &q, 100.0)?, 0.0) }
            _ => unreachable!("only motion blocks are planned"),
        };
        Ok(Active { traj, t: 0.0, node: n.id, blend: blend.clamp(0.0, 100.0) / 100.0 })
    }

    /// Executes one operation. With `ahead`, only operations that may run before the current motion ends.
    fn fetch(&mut self, vm: &mut Vm, ahead: bool) -> Result<Next, String> {
        let Some(op) = vm.ops.get(vm.pc).cloned() else { return Ok(Next::End) };
        if let Op::Do(n) | Op::JumpIfNot(n, ..) | Op::LoopInit(n, _) = &op {
            let fine = !matches!(n.cmd, Cmd::Gripper { .. } | Cmd::Wait { .. } | Cmd::WaitFor { .. } | Cmd::Message { .. } | Cmd::Halt | Cmd::Tool { .. });
            if ahead && (!fine || n.breakpoint || vm.steps_left.is_some()) { return Ok(Next::Blocked); }
            if !ahead {
                self.node = Some(n.id);
                if vm.steps_left == Some(0) || (n.breakpoint && !vm.skip_break) { return Ok(Next::Pause); }
                vm.steps_left = vm.steps_left.map(|s| s - 1);
            }
            vm.skip_break = false;
        }
        let depth = vm.calls.len();
        let frame = vm.calls.last_mut().expect("a running program has a call frame");
        match op {
            Op::Jump(a) => vm.pc = a,
            Op::JumpIfNot(_, c, a) => vm.pc = if eval(&c, &self.vars)? != 0.0 { vm.pc + 1 } else { a },
            Op::LoopInit(n, slot) => {
                let Cmd::Repeat { count, .. } = &n.cmd else { unreachable!() };
                frame.loops.insert(slot, eval(count, &self.vars)?.round());
                vm.pc += 1;
            }
            Op::LoopTest(slot, end) => {
                let left = frame.loops.entry(slot).or_insert(0.0);
                if *left > 0.0 { *left -= 1.0; vm.pc += 1 } else { vm.pc = end }
            }
            Op::Ret => {
                if depth == 1 { return Ok(if ahead { Next::Blocked } else { Next::End }); }
                vm.pc = vm.calls.pop().expect("checked above").ret;
            }
            Op::Do(n) => {
                match &n.cmd {
                    Cmd::Ptp { .. } | Cmd::Lin { .. } | Cmd::Circ { .. } | Cmd::Gripper { .. } => {
                        let m = self.motion(vm, &n).map_err(|e| format!("{}: {e}", describe(&n.cmd)))?;
                        vm.planned = m.traj.end();
                        vm.pc += 1;
                        return Ok(Next::Motion(m));
                    }
                    Cmd::Wait { seconds } => self.waiting = Some(Waiting::Time(eval(seconds, &self.vars)?.max(0.0))),
                    Cmd::WaitFor { cond } => { eval(cond, &self.vars)?; self.waiting = Some(Waiting::Cond(cond.clone())) }
                    Cmd::Set { var, expr } => {
                        let v = var.trim();
                        if v.is_empty() || !v.chars().all(|c| c.is_alphanumeric() || c == '_') || v.starts_with(|c: char| c.is_ascii_digit()) {
                            return Err(format!("'{var}' is not a valid variable name"));
                        }
                        let x = eval(expr, &self.vars)?;
                        self.vars.insert(v.to_string(), x);
                    }
                    Cmd::Call { program } => {
                        if depth >= 32 { return Err("too many nested program calls".into()); }
                        let at = *vm.entry.get(program).ok_or(format!("no program '{program}'"))?;
                        vm.calls.push(CallFrame { ret: vm.pc + 1, loops: HashMap::new() });
                        vm.pc = at;
                        return Ok(Next::Again);
                    }
                    Cmd::Frame { name } => vm.frame = if name.is_empty() { None } else {
                        Some(self.project.frames.iter().find(|f| f.name == *name).ok_or(format!("no base '{name}'"))?.clone())
                    },
                    Cmd::Tool { name } => self.tool = if name.is_empty() { 0.0 } else {
                        self.project.tools.iter().find(|f| f.name == *name).ok_or(format!("no tool '{name}'"))?.length
                    },
                    Cmd::Message { text } => self.note(text.clone()),
                    Cmd::Halt => { vm.pc += 1; vm.skip_break = true; self.note("HALT"); return Ok(Next::Pause); }
                    Cmd::If { .. } | Cmd::Repeat { .. } | Cmd::While { .. } | Cmd::Comment { .. } => unreachable!("compiled away"),
                }
                vm.pc += 1;
                if self.waiting.is_some() { return Ok(Next::Wait); }
            }
        }
        Ok(Next::Again)
    }

    fn advance(&mut self) {
        let Some(mut vm) = self.vm.take() else { return };
        // Bounded, so an endless loop without motion cannot freeze the app.
        for _ in 0..500 {
            match self.fetch(&mut vm, false) {
                Err(e) => { self.vm = Some(vm); return self.fault(e); }
                Ok(Next::Again) => continue,
                Ok(Next::Motion(m)) => { self.active = Some(m); self.look_ahead(&mut vm); }
                Ok(Next::Pause) => { self.state = State::Paused; self.ramp = 0.0; }
                Ok(Next::End) => {
                    self.last_cycle = Some(self.cycle);
                    self.note(format!("Program finished in {:.1} s", self.cycle));
                    self.state = State::Idle;
                    self.node = None;
                    return;
                }
                Ok(Next::Wait | Next::Blocked) => {}
            }
            break;
        }
        self.vm = Some(vm);
    }

    fn look_ahead(&mut self, vm: &mut Vm) {
        if self.active.as_ref().is_none_or(|a| a.blend == 0.0) { return; }
        for _ in 0..50 {
            // A problem ahead is reported when the program actually gets there.
            let saved = (vm.clone(), self.vars.clone());
            match self.fetch(vm, true) {
                Ok(Next::Again) => {}
                Ok(Next::Motion(m)) => { self.next = Some(m); return; }
                Err(_) => { (*vm, self.vars) = saved; return; }
                _ => return,
            }
        }
    }

    pub fn tick(&mut self, dt: f64, jog: Option<Jog>) {
        let want = if self.state == State::Running { 1.0 } else { 0.0 };
        self.ramp += (want - self.ramp).clamp(-dt / 0.25, dt / 0.25);
        let before = self.q;
        if self.state == State::Running && self.vm.is_some() { self.cycle += dt; }
        if self.active.is_some() { self.follow(dt * self.speed_override * self.ramp); }
        else if self.state == State::Running {
            match &mut self.waiting {
                Some(Waiting::Time(t)) => { *t -= dt; if *t <= 0.0 { self.waiting = None; } }
                Some(Waiting::Cond(c)) => match eval(c, &self.vars) {
                    Ok(v) => if v != 0.0 { self.waiting = None; },
                    Err(e) => self.fault(e),
                },
                None if self.vm.is_some() => self.advance(),
                None => self.state = State::Idle,
            }
        } else if self.state == State::Idle { self.do_jog(dt, jog); }
        if self.q != before {
            if collision(&self.project.robot, &self.q, self.tool, &self.items).is_some() {
                // Allow moving out of a collision, but never further into one.
                if let Some(c) = deeper(&self.project.robot, &before, &self.q, self.tool, &self.items) {
                    self.q = before;
                    self.jog = [0.0; 6];
                    if self.active.is_some() { self.ramp = 0.0; self.fault(format!("Stopped: {c}")); }
                    else if !self.jog_blocked { self.jog_blocked = true; self.note(format!("Jog blocked: {c}")); }
                } else { self.jog_blocked = false; }
            } else { self.jog_blocked = false; }
            self.grip(before[5]);
        }
    }

    fn follow(&mut self, dt: f64) {
        let Some(a) = &mut self.active else { return };
        a.t += dt;
        let (total, mut q, done) = (a.traj.duration(), a.traj.sample(a.t), a.t >= a.traj.duration());
        if let Some(n) = &mut self.next {
            let overlap = a.blend * a.traj.ramp_time().min(n.traj.ramp_time());
            if a.t > total - overlap {
                n.t += dt.min(a.t - (total - overlap));
                let s = n.traj.sample(n.t);
                for i in 0..6 { q[i] += s[i] - n.traj.pts[0][i]; }
            }
        }
        self.q = q;
        if done {
            self.active = self.next.take();
            match &self.active {
                Some(n) => {
                    self.node = Some(n.node);
                    if let Some(mut vm) = self.vm.take() { self.look_ahead(&mut vm); self.vm = Some(vm); }
                }
                None if self.vm.is_none() && self.state == State::Running => self.state = State::Idle,
                None => {}
            }
        }
    }

    fn do_jog(&mut self, dt: f64, jog: Option<Jog>) {
        let cfg = self.project.robot.clone();
        let (want, cart) = match jog { Some(Jog::Joint(v)) => (v, false), Some(Jog::Cart(v)) => (v, true), None => ([0.0; 6], false) };
        if cart {
            // mm/s and deg/s; joint speeds are limited by shortening the step.
            let mut p = self.pose();
            p.x += want[0] * dt; p.y += want[1] * dt; p.z += want[2] * dt;
            p.pitch = wrap(p.pitch + want[3] * dt);
            p.roll += want[4] * dt;
            if want[..5].iter().all(|v| *v == 0.0) && want[5] == 0.0 { return; }
            let mut q = self.q;
            if want[..5].iter().any(|v| *v != 0.0) {
                match cfg.ik(&p, self.tool, &self.q) {
                    Ok(n) if (0..5).all(|i| (n[i] - q[i]).abs() < 12.0) => q = n,
                    _ => if !self.jog_blocked { self.jog_blocked = true; self.note("Jog blocked: limit, reach or singularity"); },
                }
            }
            q[5] = (q[5] + want[5] * dt).clamp(cfg.lo[5], cfg.hi[5]);
            let k = (0..6).map(|i| (q[i] - self.q[i]).abs() / (cfg.vmax[i] * dt)).fold(1.0, f64::max);
            for i in 0..6 { self.q[i] += (q[i] - self.q[i]) / k; }
        } else {
            for i in 0..6 {
                // Brake ahead of the joint limit instead of stopping dead at it.
                let room = |d: f64| (1.6 * cfg.acc[i] * d.max(0.0)).sqrt().min(cfg.vmax[i]).min(d.max(0.0) / dt);
                let v = want[i].clamp(-room(self.q[i] - cfg.lo[i]), room(cfg.hi[i] - self.q[i]));
                self.jog[i] += (v - self.jog[i]).clamp(-cfg.acc[i] * dt, cfg.acc[i] * dt);
                if self.jog[i] == 0.0 { continue; }
                let mut q = self.q;
                q[i] += self.jog[i] * dt;
                // A joint outside its range, for example after new limits were set, may still move back in.
                let (new, old) = (cfg.excesses(&q, i), cfg.excesses(&self.q, i));
                if (0..4).any(|k| new[k] > 1e-6 && new[k] >= old[k]) { self.jog[i] = 0.0; } else { self.q = q; }
            }
        }
    }

    /// Simulated gripping: closing next to a part picks it up, opening drops it.
    fn grip(&mut self, before: f64) {
        let p = self.pose();
        let tip = [p.x, p.y, p.z];
        if let Some((k, rel)) = self.held {
            for i in 0..3 { self.items[k].pos[i] = tip[i] + rel[i]; }
            if self.q[5] < 45.0 { self.held = None; drop_item(&mut self.items, k); }
        } else if self.q[5] >= 55.0 && before < 55.0 {
            let near = |it: &Item| crate::world::box_distance(tip, it);
            let k = (0..self.items.len()).filter(|&k| self.items[k].part && near(&self.items[k]) < 12.0)
                .min_by(|&a, &b| near(&self.items[a]).total_cmp(&near(&self.items[b])));
            if let Some(k) = k { self.held = Some((k, std::array::from_fn(|i| self.items[k].pos[i] - tip[i]))); }
        }
    }
}

pub struct DryRun { pub seconds: f64, pub problem: Option<(Option<u64>, String)>, pub assumed: bool, pub path: Vec<[f64; 3]> }

/// Runs a program on a copy of the robot at full speed and reports what would happen.
pub fn dry_run(c: &Controller, program: &str) -> DryRun {
    let mut c = c.clone();
    c.abort();
    c.log.clear();
    c.speed_override = 1.0;
    c.start(program, false);
    let mut out = DryRun { seconds: 0.0, problem: None, assumed: false, path: vec![] };
    let dt = c.project.robot.step();
    for i in 0..(1200.0 / dt) as usize {
        c.tick(dt, None);
        if i % 3 == 0 { let p = c.pose(); out.path.push([p.x, p.y, p.z]); }
        if let Some(Waiting::Cond(_)) = c.waiting { c.waiting = None; out.assumed = true; }
        match c.state {
            State::Paused => c.resume(false),
            State::Fault => {
                out.problem = Some((c.node, c.log.last().map(|l| l.1.clone()).unwrap_or_default()));
                break;
            }
            State::Idle => break,
            State::Running => {}
        }
    }
    if c.state == State::Running { out.problem = Some((c.node, "still running after 20 minutes".into())); }
    out.seconds = c.cycle;
    out
}
