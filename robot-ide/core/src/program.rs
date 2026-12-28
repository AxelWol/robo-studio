//! The project file: programs made of blocks, taught points, frames, tools and the cell layout.
use crate::kin::{Joints, RobotCfg};
use crate::world::Item;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Target {
    pub point: String,
    /// Offsets in mm; expressions, so they may use variables.
    pub offset: [String; 3],
}

impl Target {
    pub fn new(p: &str) -> Self { Self { point: p.into(), offset: ["0", "0", "0"].map(String::from) } }
    pub fn z(p: &str, z: &str) -> Self { let mut t = Self::new(p); t.offset[2] = z.into(); t }
    pub fn text(&self) -> String {
        if self.offset.iter().all(|o| o.trim() == "0") { self.point.clone() }
        else { format!("{}:{{X {}, Y {}, Z {}}}", self.point, self.offset[0], self.offset[1], self.offset[2]) }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Cmd {
    Ptp { to: Target, speed: f64, blend: f64 },
    Lin { to: Target, speed: f64, blend: f64 },
    Circ { via: Target, to: Target, speed: f64, blend: f64 },
    Gripper { angle: f64 },
    Wait { seconds: String },
    WaitFor { cond: String },
    Set { var: String, expr: String },
    If { cond: String, then: Vec<Node>, other: Vec<Node> },
    Repeat { count: String, body: Vec<Node> },
    While { cond: String, body: Vec<Node> },
    Call { program: String },
    Frame { name: String },
    Tool { name: String },
    Message { text: String },
    Comment { text: String },
    Halt,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Node { pub id: u64, pub enabled: bool, pub breakpoint: bool, pub cmd: Cmd }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Program { pub name: String, pub body: Vec<Node> }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Point { pub name: String, pub q: Joints }

/// Shifts every following target: rotation about the robot's vertical axis, then translation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Frame { pub name: String, pub pos: [f64; 3], pub rot: f64 }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Tool { pub name: String, pub length: f64 }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Project {
    pub version: u32,
    pub name: String,
    pub robot: RobotCfg,
    pub programs: Vec<Program>,
    pub points: Vec<Point>,
    pub frames: Vec<Frame>,
    pub tools: Vec<Tool>,
    pub vars: BTreeMap<String, f64>,
    pub items: Vec<Item>,
    pub next_id: u64,
}

pub const HOME: Joints = [90.0, 90.0, 90.0, 90.0, 90.0, 45.0];

impl Project {
    pub fn node(&mut self, cmd: Cmd) -> Node {
        self.next_id += 1;
        Node { id: self.next_id, enabled: true, breakpoint: false, cmd }
    }

    pub fn empty() -> Self {
        Self {
            version: 1, name: "New project".into(), robot: RobotCfg::default(),
            programs: vec![Program { name: "Main".into(), body: vec![] }],
            points: vec![Point { name: "HOME".into(), q: HOME }],
            frames: vec![], tools: vec![], vars: BTreeMap::new(), items: vec![], next_id: 0,
        }
    }

    /// Pick and place with a counter, frames, blending and a subprogram.
    pub fn pick_and_place(robot: &RobotCfg) -> Result<Self, String> {
        let mut p = Self::empty();
        p.robot = robot.clone();
        p.name = "Pick and place demo".into();
        let cube = |n: &str, x: f64, y: f64, s: f64| Item { name: n.into(), pos: [x, y, s / 2.0], size: [s; 3], part: true };
        p.items = vec![
            cube("Cube 1", 245.0, -60.0, 30.0), cube("Cube 2", 245.0, 0.0, 30.0),
            Item { name: "Tray".into(), pos: [55.0, 250.0, 5.0], size: [120.0, 60.0, 10.0], part: false },
        ];
        let mut teach = |n: &str, x: f64, y: f64, z: f64| -> Result<(), String> {
            let pose = crate::kin::Pose { x, y, z, pitch: 150.0, roll: 0.0 };
            let q = robot.ik(&pose, 0.0, &[90.0, 60.0, 150.0, 150.0, 90.0, 20.0]).map_err(|_| format!("{n} is not reachable with the current robot settings"))?;
            p.points.push(Point { name: n.into(), q });
            Ok(())
        };
        teach("PICK", 245.0, -60.0, 20.0)?;
        teach("PLACE", 30.0, 250.0, 31.0)?;
        p.vars.insert("n".into(), 0.0);
        let t = Target::new;
        let shift = |pt: &str, step: &str, axis: usize, z: &str| { let mut t = Target::z(pt, z); t.offset[axis] = step.into(); t };
        let body = vec![
            p.node(Cmd::Comment { text: "Moves two cubes onto the tray".into() }),
            p.node(Cmd::Set { var: "n".into(), expr: "0".into() }),
            p.node(Cmd::Ptp { to: t("HOME"), speed: 100.0, blend: 0.0 }),
        ];
        let inner = vec![
            p.node(Cmd::Gripper { angle: 15.0 }),
            p.node(Cmd::Ptp { to: shift("PICK", "n * 60", 1, "45"), speed: 100.0, blend: 0.0 }),
            p.node(Cmd::Lin { to: shift("PICK", "n * 60", 1, "0"), speed: 40.0, blend: 0.0 }),
            p.node(Cmd::Gripper { angle: 65.0 }),
            p.node(Cmd::Lin { to: shift("PICK", "n * 60", 1, "46"), speed: 60.0, blend: 50.0 }),
            p.node(Cmd::Ptp { to: shift("PLACE", "n * 50", 0, "33"), speed: 100.0, blend: 0.0 }),
            p.node(Cmd::Lin { to: shift("PLACE", "n * 50", 0, "0"), speed: 40.0, blend: 0.0 }),
            p.node(Cmd::Gripper { angle: 15.0 }),
            p.node(Cmd::Lin { to: shift("PLACE", "n * 50", 0, "33"), speed: 60.0, blend: 0.0 }),
            p.node(Cmd::Set { var: "n".into(), expr: "n + 1".into() }),
        ];
        let tail = vec![
            p.node(Cmd::Repeat { count: "2".into(), body: inner }),
            p.node(Cmd::Call { program: "Finish".into() }),
        ];
        p.programs[0].body = body.into_iter().chain(tail).collect();
        let fin = vec![
            p.node(Cmd::Ptp { to: t("HOME"), speed: 100.0, blend: 0.0 }),
            p.node(Cmd::Message { text: "Done".into() }),
        ];
        p.programs.push(Program { name: "Finish".into(), body: fin });
        Ok(p)
    }
    /// The project shown on the first start.
    pub fn demo() -> Self { Self::pick_and_place(&RobotCfg::default()).expect("reachable with default settings") }

    pub fn load(s: &str) -> Result<Self, String> {
        let mut p: Self = serde_json::from_str(s).map_err(|e| format!("not a valid project file: {e}"))?;
        if p.version != 1 { return Err(format!("project version {} is not supported", p.version)); }
        if p.programs.is_empty() { return Err("the project has no program".into()); }
        if p.robot.servo_offset.iter().any(|o| o.abs() > crate::calib::MAX_OFFSET) { return Err("implausible servo offset".into()); }
        let (lo, hi) = p.robot.widest();
        let r = &mut p.robot;
        if r.links.iter().any(|l| !(10.0..=500.0).contains(l)) { return Err("implausible robot dimensions".into()); }
        for i in 0..6 {
            r.vmax[i] = r.vmax[i].clamp(1.0, crate::kin::TOP_VMAX[i]);
            r.acc[i] = r.acc[i].clamp(5.0, crate::kin::TOP_ACC[i]);
            r.lo[i] = r.lo[i].clamp(lo[i], hi[i]);
            r.hi[i] = r.hi[i].clamp(r.lo[i], hi[i]);
        }
        let mut max = 0;
        fn walk(b: &[Node], m: &mut u64) {
            for n in b { *m = (*m).max(n.id); for c in children(&n.cmd) { walk(c, m); } }
        }
        for g in &p.programs { walk(&g.body, &mut max); }
        p.next_id = p.next_id.max(max);
        Ok(p)
    }

    pub fn save(&self) -> String { serde_json::to_string_pretty(self).expect("project serialises") }
}

pub fn children(c: &Cmd) -> Vec<&Vec<Node>> {
    match c {
        Cmd::If { then, other, .. } => vec![then, other],
        Cmd::Repeat { body, .. } | Cmd::While { body, .. } => vec![body],
        _ => vec![],
    }
}

pub fn children_mut(c: &mut Cmd) -> Vec<&mut Vec<Node>> {
    match c {
        Cmd::If { then, other, .. } => vec![then, other],
        Cmd::Repeat { body, .. } | Cmd::While { body, .. } => vec![body],
        _ => vec![],
    }
}

/// One-line description, in a KRL-like style.
pub fn describe(c: &Cmd) -> String {
    let bl = |b: &f64| if *b > 0.0 { format!(" BLEND {b:.0}%") } else { String::new() };
    match c {
        Cmd::Ptp { to, speed, blend } => format!("PTP {} VEL={speed:.0}%{}", to.text(), bl(blend)),
        Cmd::Lin { to, speed, blend } => format!("LIN {} VEL={speed:.0} mm/s{}", to.text(), bl(blend)),
        Cmd::Circ { via, to, speed, blend } => format!("CIRC {}, {} VEL={speed:.0} mm/s{}", via.text(), to.text(), bl(blend)),
        Cmd::Gripper { angle } => format!("GRIPPER {angle:.0}°"),
        Cmd::Wait { seconds } => format!("WAIT SEC {seconds}"),
        Cmd::WaitFor { cond } => format!("WAIT FOR {cond}"),
        Cmd::Set { var, expr } => format!("{var} = {expr}"),
        Cmd::If { cond, .. } => format!("IF {cond} THEN"),
        Cmd::Repeat { count, .. } => format!("REPEAT {count} TIMES"),
        Cmd::While { cond, .. } => format!("WHILE {cond}"),
        Cmd::Call { program } => format!("{program}()"),
        Cmd::Frame { name } => format!("BASE = {}", if name.is_empty() { "WORLD" } else { name }),
        Cmd::Tool { name } => format!("TOOL = {}", if name.is_empty() { "GRIPPER" } else { name }),
        Cmd::Message { text } => format!("MESSAGE \"{text}\""),
        Cmd::Comment { text } => format!("; {text}"),
        Cmd::Halt => "HALT".into(),
    }
}

pub fn listing(p: &Project) -> String {
    fn block(b: &[Node], ind: usize, out: &mut String) {
        for n in b {
            let pad = "  ".repeat(ind);
            let off = if n.enabled { "" } else { "; (disabled) " };
            out.push_str(&format!("{pad}{off}{}\n", describe(&n.cmd)));
            match &n.cmd {
                Cmd::If { then, other, .. } => {
                    block(then, ind + 1, out);
                    if !other.is_empty() { out.push_str(&format!("{pad}ELSE\n")); block(other, ind + 1, out); }
                    out.push_str(&format!("{pad}ENDIF\n"));
                }
                Cmd::Repeat { body, .. } => { block(body, ind + 1, out); out.push_str(&format!("{pad}ENDREPEAT\n")); }
                Cmd::While { body, .. } => { block(body, ind + 1, out); out.push_str(&format!("{pad}ENDWHILE\n")); }
                _ => {}
            }
        }
    }
    let mut out = format!("; {}\n", p.name);
    for (k, v) in &p.vars { out.push_str(&format!("DECL REAL {k} = {v}\n")); }
    for pt in &p.points {
        let q = pt.q.map(|v| format!("{v:.1}"));
        out.push_str(&format!("DECL E6AXIS {} = {{A1 {}, A2 {}, A3 {}, A4 {}, A5 {}, GRIP {}}}\n", pt.name, q[0], q[1], q[2], q[3], q[4], q[5]));
    }
    for g in &p.programs {
        out.push_str(&format!("\nDEF {}()\n", g.name));
        block(&g.body, 1, &mut out);
        out.push_str("END\n");
    }
    out
}
