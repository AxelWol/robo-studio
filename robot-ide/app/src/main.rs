//! Braccio Studio: visual programming, simulation and monitoring for the robot arm.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]
mod blocks;
#[cfg_attr(target_arch = "wasm32", path = "host_web.rs")]
#[cfg_attr(windows, path = "host_windows.rs")]
mod host;
mod view;

use blocks::{Drag, Edit, Loc};
use eframe::egui::{self, Align2, Color32, DragValue, FontId, Key, Rect, RichText, Sense, Stroke, Ui, vec2};
use robot_core::calib::{AT_END, Calibration, Kind, MARGIN, Marks, STEPS, search_range};
use robot_core::demo::{DEMOS, Demo};
use robot_core::exec::{Controller, DryRun, INPUTS, Jog, State, dry_run};
use robot_core::kin::*;
use robot_core::link::{OffStep, power_off_step};
use robot_core::program::*;
use robot_core::world::Item;
use std::collections::VecDeque;
use std::sync::Arc;

const GREEN: Color32 = Color32::from_rgb(70, 190, 110);
const AMBER: Color32 = Color32::from_rgb(240, 180, 60);
const RED: Color32 = Color32::from_rgb(225, 62, 52);
const CURVES: [Color32; 6] = [
    Color32::from_rgb(240, 110, 90), Color32::from_rgb(250, 190, 80), Color32::from_rgb(110, 210, 120),
    Color32::from_rgb(90, 180, 250), Color32::from_rgb(190, 140, 250), Color32::from_rgb(200, 205, 215),
];
/// Speed limit in the slow test mode, as on industrial controllers' T1. It stays the same above 3x.
const SLOW: f64 = 0.3;

#[derive(PartialEq, Clone, Copy)]
enum Left { Program, Points, Cell, Setup }
#[derive(PartialEq, Clone, Copy)]
enum Bottom { Joints, Speed, Io, Log, Code }
#[derive(PartialEq, Clone, Copy)]
enum Mode { Slow, Auto }

struct Sample { t: f64, q: Joints, arm: Option<Joints>, speed: f64 }
struct PowerOn { matched: bool, since: Option<f64> }
struct PowerOff { held: bool, since: Option<f64> }
/// The open calibration window. `real`: it moves the real arm, not just the simulation.
struct Calibrating {
    page: CalPage,
    /// The arm was upright since this step began, so its joint may be moved.
    ready: bool,
    fine: bool,
    real: bool,
    /// The last result, and whether it is a problem.
    note: Option<(bool, String)>,
}
#[derive(PartialEq, Clone, Copy)]
enum CalPage { Step(usize), Summary, Saved }
/// What to do in each step of `STEPS`.
const HOW: [&str; 17] = [
    "Look from above. Turn the base until the arm faces exactly forward.",
    "Hold − and let the base turn as far as it goes. Watch the cables.",
    "Hold + and let the base turn the other way as far as it goes. Watch the cables.",
    "Look from the side. Move the shoulder until the lower part of the arm stands vertical.",
    "Hold − and let the whole arm lean over to one side. It needs a lot of space.",
    "Hold + and let the whole arm lean over to the other side. It needs a lot of space.",
    "Look from the side. Move the elbow until both parts of the arm are in one line.",
    "Hold − and let the elbow bend to one side.",
    "Hold + and let the elbow bend to the other side.",
    "Look from the side. Move the wrist until the gripper is in line with the arm.",
    "Hold − and let the wrist bend to one side.",
    "Hold + and let the wrist bend to the other side.",
    "Look at the gripper from the front. Turn it until it is not twisted, as in the 3D view.",
    "Hold − and let the gripper turn to one side.",
    "Hold + and let the gripper turn to the other side.",
    "Hold − until the gripper is wide open.",
    "Hold + until the fingers just touch. Do not let them squeeze.",
];

struct App {
    renderer: Option<Arc<view::Renderer>>,
    p: Project,
    c: Controller,
    cam: view::Camera,
    left: Left,
    bottom: Bottom,
    prog: usize,
    sel: Option<u64>,
    sel_item: Option<usize>,
    check: Option<DryRun>,
    show_reach: bool,
    show_trace: bool,
    hist: VecDeque<Sample>,
    trace: VecDeque<[f64; 3]>,
    log: Vec<(f64, bool, String)>,
    cart_jog: bool,
    jog_speed: f64,
    // Link to the real arm.
    port: String,
    mode: Mode,
    live: bool,
    arm: Option<Joints>,
    arm_power: f64,
    arm_top: f64,
    was_connected: bool,
    last_send: f64,
    power_on: Option<PowerOn>,
    power_off: Option<PowerOff>,
    calibrating: Option<Calibrating>,
    /// Kept when the window closes, so that a stop does not cost the work done. The flag is `Calibrating::real`.
    marks: (bool, Marks),
    /// The calibration that `c.q` refers to.
    calibration: Calibration,
    /// Whether the calibration window was open in the last frame.
    was_calibrating: bool,
    /// The simulated cell from before the calibration: project items, their current state and the held part.
    cell: Option<(Vec<Item>, Vec<Item>, Option<(usize, [f64; 3])>)>,
    // Gamepad.
    pad_prev: [bool; 17],
    pad_on: bool,
    pad_enable: bool,
    // Undo.
    seen: Project,
    committed: Project,
    changed: f64,
    undo: Vec<Project>,
    redo: Vec<Project>,
    last_time: f64,
}

impl App {
    fn new(cc: &eframe::CreationContext<'_>) -> Self {
        cc.egui_ctx.set_theme(egui::Theme::Dark);
        cc.egui_ctx.global_style_mut(|s| {
            s.spacing.item_spacing = vec2(6.0, 5.0);
            s.visuals.panel_fill = Color32::from_rgb(27, 30, 36);
            s.visuals.override_text_color = Some(Color32::from_rgb(222, 226, 232));
        });
        let mut log = vec![];
        let renderer = match cc.gl.as_ref().map(|g| view::Renderer::new(g)) {
            Some(Ok(r)) => Some(Arc::new(r)),
            Some(Err(e)) => { log.push((0.0, true, format!("3D view unavailable: {e}"))); None }
            None => { log.push((0.0, true, "3D view unavailable: no WebGL".into())); None }
        };
        let p = match host::restore().map(|s| Project::load(&s)) {
            Some(Ok(p)) => p,
            Some(Err(e)) => { log.push((0.0, true, format!("The autosaved project could not be read: {e}"))); Project::demo() }
            None => Project::demo(),
        };
        Self {
            renderer, c: Controller::new(&p), cam: Default::default(), left: Left::Program, bottom: Bottom::Joints, prog: 0, sel: None, sel_item: None,
            check: None, show_reach: false, show_trace: true, hist: VecDeque::new(), trace: VecDeque::new(), log, cart_jog: false, jog_speed: 0.5,
            port: "COM11".into(), mode: Mode::Slow, live: false, arm: None, arm_power: 0.0, arm_top: 1.0, was_connected: false, last_send: 0.0, power_on: None, power_off: None,
            calibrating: None, marks: Default::default(), calibration: Calibration::of(&p.robot), was_calibrating: false, cell: None,
            pad_prev: [false; 17], pad_on: false, pad_enable: false, seen: p.clone(), committed: p.clone(), changed: 0.0, undo: vec![], redo: vec![], last_time: 0.0, p,
        }
    }

    fn locked(&self) -> bool { matches!(self.c.state, State::Running | State::Paused) || self.calibrating.is_some() }
    fn say(&mut self, bad: bool, s: impl Into<String>) { self.log.push((self.last_time, bad, s.into())); }

    fn replace(&mut self, p: Project) {
        self.c.abort();
        self.p = p;
        self.prog = 0;
        self.sel = None;
        self.sel_item = None;
        self.check = None;
        let q = self.c.q;
        self.c = Controller::new(&self.p);
        self.c.q = q;
    }

    /// Opens a new or loaded project. The calibration belongs to the arm, so it stays.
    fn open_project(&mut self, mut p: Project) {
        if Calibration::of(&self.p.robot).carry_over(&mut p.robot) { self.say(false, "Kept the calibration of your arm"); }
        self.replace(p);
    }

    /// A file chosen under Open or Import: a project or a calibration.
    fn load_file(&mut self, text: &str) {
        if self.locked() { return self.say(true, "End the program or the calibration before opening a file"); }
        if self.live { return self.say(true, "Leave live mode before opening a file"); }
        if Calibration::is_file(text) {
            match Calibration::load(text) {
                Ok(c) => { c.apply(&mut self.p.robot); self.left = Left::Setup; self.say(false, "Calibration imported. Undo brings the old one back"); }
                Err(e) => self.say(true, format!("Could not import the calibration: {e}")),
            }
            return;
        }
        match Project::load(text) { Ok(p) => self.open_project(p), Err(e) => self.say(true, format!("Could not open the file: {e}")) }
    }

    /// When the calibration changes, the same servo angles mean another pose. Taking that over keeps the arm still.
    /// While calibrating, each straight position counts as soon as it is marked, so that collision checks fit the real arm.
    fn follow_calibration(&mut self) {
        let guided = self.calibrating.is_some();
        // While powering on, the arm already gets the pose, although it is not live yet.
        let keep = self.live || self.powering() || guided || self.was_calibrating;
        self.was_calibrating = guided;
        let new = Calibration::of(&if guided { self.marks.1.frame(&self.p.robot) } else { self.p.robot.clone() });
        if new == self.calibration { return; }
        let old = self.frame();
        self.calibration = new;
        // The servos would now go somewhere else than when the pose was confirmed.
        if let Some(p) = &mut self.power_on { p.matched = false; }
        if keep {
            self.c.abort();
            self.c.q = self.frame().from_servo(&old.to_servo(&self.c.q));
        }
    }

    fn powering(&self) -> bool { self.power_on.as_ref().is_some_and(|p| p.since.is_some()) }

    /// The robot settings that `c.q` refers to.
    fn frame(&self) -> RobotCfg {
        let mut r = self.p.robot.clone();
        self.calibration.apply(&mut r);
        r
    }

    fn open_demo(&mut self, d: &Demo) {
        // The time since the start, down to fractions of a microsecond, is random enough here.
        match d.open(&self.p.robot, self.last_time.to_bits()) {
            Ok(p) => { self.replace(p); self.left = Left::Program; self.say(false, format!("Opened the demo \"{}\". Undo brings your project back", d.name)); }
            Err(e) => self.say(true, format!("Could not open the demo: {e}")),
        }
    }

    /// Stops everything: program, jogging and the real arm.
    fn stop_all(&mut self, why: &str) {
        if self.was_connected { host::stop(); }
        self.c.abort();
        self.live = false;
        self.power_on = None;
        self.power_off = None;
        self.say(true, format!("STOP ({why})"));
    }

    fn run(&mut self, step: bool) {
        if self.calibrating.is_some() { return self.say(false, "Close the calibration first"); }
        if self.c.state == State::Fault { self.say(false, "Fault cleared"); self.c.abort(); }
        self.c.sync(&self.p);
        if self.c.state == State::Idle { self.trace.clear(); self.c.reset_cell(); }
        self.c.start(&self.p.programs[self.prog].name.clone(), step);
    }

    fn check_program(&mut self) {
        self.c.sync(&self.p);
        self.c.reset_cell();
        let d = dry_run(&self.c, &self.p.programs[self.prog].name);
        match &d.problem {
            None => { let s = format!("Check passed. Cycle time {:.1} s{}", d.seconds, if d.assumed { " (WAIT FOR conditions assumed true)" } else { "" }); self.say(false, s) }
            Some((_, e)) => { let s = format!("Check failed after {:.1} s: {e}", d.seconds); self.say(true, s) }
        }
        self.check = Some(d);
    }

    fn teach(&mut self) {
        let n = (1..).map(|i| format!("P{i}")).find(|n| self.p.points.iter().all(|p| p.name != *n)).expect("unbounded range");
        self.say(false, format!("Taught {n}"));
        self.p.points.push(Point { name: n, q: self.c.q });
    }

    /// Follows the arm's reported pose so that going live never makes it jump.
    fn go_live(&mut self) {
        let Some(q) = self.arm else { return };
        self.c.abort();
        if self.p.robot.speed_factor() > self.arm_top + 0.01 {
            self.p.robot.set_speed_factor(self.arm_top);
            self.say(true, format!("Speed set to {:.0}x: the board has an older firmware", self.arm_top));
        }
        self.c.q = q;
        self.live = true;
        self.say(false, "Live: the arm now follows the simulation");
    }

    fn link(&mut self, now: f64) {
        let l = host::link();
        let connected = l[0] > 0.0;
        if connected && l[2] > 0.0 {
            self.arm = Some(self.frame().from_servo(&std::array::from_fn(|i| l[7 + i])));
            self.arm_power = l[6];
            self.arm_top = l.get(13).copied().unwrap_or(1.0);
        }
        if connected != self.was_connected {
            self.was_connected = connected;
            if self.live { self.c.pause(); }
            let why = host::link_error();
            if connected { self.say(false, "Arm connected"); } else if why.is_empty() { self.say(false, "Arm disconnected"); } else { self.say(true, format!("Lost the arm: {why}")); }
            if !connected {
                if self.power_off.take().is_some_and(|p| p.since.is_some()) { self.say(true, "Servo power may still be on. Keep holding the arm and unplug its power supply"); }
                self.live = false;
                self.arm = None;
                self.arm_power = 0.0;
                self.power_on = None;
            }
        }
        if !connected { return; }
        if self.live && (l[3] >= 3.0 || l[4] > 1500.0) {
            self.live = false;
            self.c.pause();
            self.say(true, format!("Lost contact with the arm: {}", host::link_error()));
        }
        if self.live && self.arm_power != 2.0 { self.live = false; self.c.pause(); self.say(true, "The arm lost servo power"); }
        if self.live && let Some(a) = self.arm {
            let lag = (0..6).map(|i| (a[i] - self.c.q[i]).abs()).fold(0.0, f64::max);
            // At higher speeds the arm trails further behind, because of the time each command takes.
            if lag > 15.0 + 3.0 * self.p.robot.speed_factor() && self.c.state == State::Running { self.c.pause(); self.say(true, format!("Paused: the arm lags {lag:.0}° behind")); }
        }
        let off = self.power_off.as_ref().and_then(|p| p.since).map(|t| power_off_step(now - t, self.arm_power as u8));
        match off {
            Some(OffStep::Done) => { self.power_off = None; self.say(false, "Servo power is off. Lower the arm onto the table"); }
            Some(OffStep::Failed) => { self.power_off = None; self.say(true, "The arm did not confirm power off. Keep holding it and unplug its power supply"); }
            _ => {}
        }
        if l[1] > 0.0 { return; }
        if off == Some(OffStep::Send) {
            // The arm keeps its own reported pose, so nothing moves before the power goes.
            if now - self.last_send > 0.2 { self.last_send = now; host::send(0, &l[7..13]); }
            return;
        }
        let powering = self.power_on.as_ref().and_then(|p| p.since);
        if let Some(t0) = powering {
            if now - self.last_send > 0.2 {
                self.last_send = now;
                let s = self.frame().to_servo(&self.c.q);
                if now - t0 < 3.0 { host::send(1, &s); } else if self.arm_power == 2.0 { self.power_on = None; self.go_live(); } else { host::send(2, &s); }
            }
        } else if self.live {
            if now - self.last_send > 0.012 { self.last_send = now; host::send(2, &self.frame().to_servo(&self.c.q)); }
        } else if now - self.last_send > 0.5 { self.last_send = now; host::state(); }
    }

    /// Reads the controller; returns a jog request. On the real arm LB must be held, like an enabling switch.
    fn gamepad(&mut self) -> Option<Jog> {
        let g = host::pad();
        if (g[0] > 0.0) != self.pad_on {
            self.pad_on = g[0] > 0.0;
            self.say(false, if self.pad_on { "Controller connected" } else { "Controller disconnected" });
        }
        if !self.pad_on && self.pad_enable && self.live && self.c.state == State::Running { self.c.pause(); self.say(true, "Paused: controller lost"); }
        if !self.pad_on { self.pad_enable = false; self.pad_prev = [false; 17]; return None; }
        let b = |i: usize| g[1 + i];
        let now: [bool; 17] = std::array::from_fn(|i| b(i) > 0.5);
        let hit: [bool; 17] = std::array::from_fn(|i| now[i] && !self.pad_prev[i]);
        self.pad_prev = now;
        let released = self.pad_enable && !now[4];
        self.pad_enable = now[4];
        let allowed = !self.live || self.pad_enable;
        if hit[1] { self.stop_all("controller B"); return None; }
        if released && self.live && self.c.state == State::Running { self.c.pause(); self.say(false, "Paused: LB released"); }
        // The calibration moves one joint at a time, from its own window.
        if self.calibrating.is_some() { return None; }
        if hit[3] { self.cart_jog = !self.cart_jog; }
        if hit[2] { self.teach(); }
        if hit[14] || hit[15] { self.jog_speed = (self.jog_speed + if hit[15] { 0.1 } else { -0.1 }).clamp(0.05, 1.0); }
        if hit[0] { if self.c.state == State::Running { self.c.pause(); } else if allowed { self.run(false); } else { self.say(false, "Hold LB to start the arm"); } }
        if !allowed { return None; }
        let ax = |i: usize| { let v = g[18 + i]; if v.abs() < 0.18 { 0.0 } else { (v.abs() - 0.18) / 0.82 * v.signum() } };
        let dpad = b(12) - b(13);
        let grip = b(7) - b(6);
        let v = if self.cart_jog { [-ax(1), -ax(0), -ax(3), dpad, ax(2), grip] } else { [-ax(0), -ax(1), -ax(3), dpad, ax(2), grip] };
        if v.iter().all(|x| *x == 0.0) { return None; }
        // RB: fine positioning.
        Some(self.jog(if now[5] { v.map(|x| x * 0.25) } else { v }))
    }

    /// Keeps the slow mode's absolute speed when the arm speed goes above 3x.
    fn slow(&self) -> f64 { (3.0 / self.p.robot.speed_factor()).min(1.0) }

    /// Turns -1..1 per axis into a jog at the chosen speed.
    fn jog(&self, v: [f64; 6]) -> Jog {
        let k = self.jog_speed * if self.mode == Mode::Slow { 0.6 * self.slow() } else { 1.0 };
        let r = &self.p.robot;
        let mm = (80.0 * r.speed_factor() * k).min(300.0);
        if self.cart_jog { Jog::Cart([v[0] * mm, v[1] * mm, v[2] * mm, v[3] * r.vmax[3] * k, v[4] * r.vmax[4] * k, v[5] * r.vmax[5] * k]) }
        else { Jog::Joint(std::array::from_fn(|i| v[i] * r.vmax[i] * k)) }
    }

    fn history(&mut self, now: f64, down: bool) {
        if self.p != self.seen { self.seen = self.p.clone(); self.changed = now; self.check = None; }
        if self.seen != self.committed && now - self.changed > 0.4 && !down { self.commit(); }
    }
    fn commit(&mut self) {
        self.undo.push(std::mem::replace(&mut self.committed, self.seen.clone()));
        if self.undo.len() > 200 { self.undo.remove(0); }
        self.redo.clear();
        host::store(&self.p.save());
    }
    fn undo_redo(&mut self, back: bool) {
        if self.locked() { return; }
        if self.p != self.committed { self.seen = self.p.clone(); self.commit(); }
        let Some(p) = (if back { self.undo.pop() } else { self.redo.pop() }) else { return };
        let old = std::mem::replace(&mut self.committed, p.clone());
        if back { self.redo.push(old) } else { self.undo.push(old) }
        self.seen = p.clone();
        self.p = p;
        self.prog = self.prog.min(self.p.programs.len() - 1);
        self.sel_item = None;
        host::store(&self.p.save());
    }

    fn delete_selected(&mut self) {
        if let Some(id) = self.sel.take() && !self.locked() { blocks::remove(&mut self.p.programs[self.prog].body, id); }
    }

    fn toolbar(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.menu_button("File", |ui| {
                ui.add_enabled_ui(!self.locked(), |ui| {
                    if ui.add_enabled(!self.live, egui::Button::new("New project")).clicked() { self.open_project(Project::empty()); ui.close(); }
                    if ui.add_enabled(!self.live, egui::Button::new("Open…")).clicked() { host::open_file(); ui.close(); }
                    ui.menu_button("Demos", |ui| for (i, d) in DEMOS.iter().enumerate() {
                        if i == 0 || DEMOS[i - 1].group != d.group { if i > 0 { ui.separator(); } ui.weak(d.group); }
                        if ui.button(d.name).on_hover_text(d.about).clicked() { self.open_demo(d); ui.close(); }
                    });
                });
                if ui.button("Save project").clicked() { host::download(&format!("{}.json", self.p.name), &self.p.save()); ui.close(); }
                if ui.button("Export program listing").clicked() { host::download(&format!("{}.txt", self.p.name), &listing(&self.p)); ui.close(); }
            });
            ui.add_enabled_ui(!self.locked(), |ui| {
                if ui.add_enabled(!self.undo.is_empty(), egui::Button::new("Undo")).clicked() { self.undo_redo(true); }
                if ui.add_enabled(!self.redo.is_empty(), egui::Button::new("Redo")).clicked() { self.undo_redo(false); }
            });
            ui.separator();
            let running = self.c.state == State::Running || self.calibrating.is_some();
            let big = |t: &str, c: Color32| egui::Button::new(RichText::new(t).color(Color32::WHITE).strong()).fill(c).min_size(vec2(0.0, 28.0));
            let label = if self.c.state == State::Paused { "Continue" } else { "Run" };
            if ui.add_enabled(!running, big(label, Color32::from_rgb(34, 120, 70))).on_hover_text("F5").clicked() { self.run(false); }
            if ui.add_enabled(self.c.state == State::Running, big("Pause", Color32::from_rgb(130, 95, 25))).on_hover_text("F6").clicked() { self.c.pause(); }
            if ui.add_enabled(!running, big("Step", Color32::from_rgb(52, 76, 116))).on_hover_text("F10: run one block").clicked() { self.run(true); }
            if ui.add_enabled(self.locked(), big("End", Color32::from_gray(75))).on_hover_text("Unload the program").clicked() { self.c.abort(); }
            if ui.add_enabled(!self.locked(), big("Check", Color32::from_rgb(52, 76, 116))).on_hover_text("Run the program virtually: reach, limits, collisions, cycle time").clicked() { self.check_program(); }
            ui.separator();
            ui.label("Speed");
            let mut pct = self.c.speed_override * 100.0;
            ui.add(egui::Slider::new(&mut pct, 1.0..=100.0).suffix(" %").fixed_decimals(0));
            self.c.speed_override = pct / 100.0;
            ui.separator();
            let (t, col) = match self.c.state {
                State::Idle => ("READY", Color32::from_gray(150)), State::Running => ("RUNNING", GREEN), State::Paused => ("PAUSED", AMBER), State::Fault => ("FAULT", RED),
            };
            ui.label(RichText::new(t).color(col).strong());
            if self.c.state == State::Fault && ui.button("Acknowledge").clicked() { self.c.abort(); }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.add(big("  STOP  ", RED).min_size(vec2(86.0, 32.0))).on_hover_text("Esc. Software stop only: the power plug is the emergency stop").clicked() { self.stop_all("button"); }
                let (s, c) = if self.live { ("LIVE ARM", RED) } else { ("SIMULATION", GREEN) };
                ui.label(RichText::new(s).color(c).strong());
                if self.pad_on { ui.colored_label(GREEN, "Controller on"); }
            });
        });
    }

    fn arm_panel(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            if !self.was_connected {
                ui.add(egui::TextEdit::singleline(&mut self.port).desired_width(60.0)).on_hover_text("If this port does not exist, the Arduino is searched for");
                if ui.button("Connect").clicked() { host::connect(self.port.trim()); }
                return;
            }
            if ui.add_enabled(!self.live && self.power_off.is_none(), egui::Button::new("Disconnect")).on_hover_text("The arm keeps its power and holds its pose").clicked() { host::disconnect(); }
            ui.label(if self.arm_power > 0.0 { "Servo power on" } else { "Servo power off" });
        });
        if !self.was_connected { let e = host::link_error(); if !e.is_empty() { ui.colored_label(RED, e); } return; }
        ui.add_enabled_ui(self.power_on.is_none() && self.power_off.is_none(), |ui| ui.horizontal(|ui| {
            if self.arm_power != 2.0 {
                if ui.button("Power on…").clicked() { self.calibrating = None; self.c.abort(); self.power_on = Some(PowerOn { matched: false, since: None }); }
            } else if self.live {
                if ui.button("Leave live mode").clicked() { self.live = false; self.c.abort(); }
            } else if ui.add(egui::Button::new(RichText::new("Go live").color(Color32::WHITE)).fill(RED)).on_hover_text("The simulation takes over the arm's current pose, then the arm follows it").clicked() { self.go_live(); }
            if self.arm_power > 0.0 && ui.button("Power off…").on_hover_text("Stops the arm, then asks you to hold it").clicked() {
                // Nobody should have to take hold of a moving arm.
                host::stop();
                self.live = false;
                self.c.abort();
                self.power_off = Some(PowerOff { held: false, since: None });
            }
        }));
        ui.horizontal(|ui| {
            ui.add_enabled_ui(!self.locked(), |ui| {
                ui.selectable_value(&mut self.mode, Mode::Slow, "T1 slow").on_hover_text("Programs run at 30 %, and never faster than 16°/s per joint");
                ui.selectable_value(&mut self.mode, Mode::Auto, "Automatic");
            });
        });
        ui.small("The arm has no position sensors. It reports commanded angles.");
    }

    /// Speed and acceleration of the whole robot, for programs and jogging alike.
    fn speed_setting(&mut self, ui: &mut Ui) {
        let max = if self.was_connected { self.arm_top } else { MAX_FACTOR };
        let mut f = self.p.robot.speed_factor();
        ui.horizontal(|ui| {
            ui.strong("Arm speed");
            for s in [1.0, 3.0, 5.0, 8.0] { if ui.add_enabled(!self.locked() && s <= max, egui::Button::selectable((f - s).abs() < 0.01, format!("{s:.0}x"))).clicked() { f = s; } }
            if ui.add_enabled(!self.locked(), DragValue::new(&mut f).range(0.2..=max).speed(0.02).fixed_decimals(1).suffix("x")).changed() || (f - self.p.robot.speed_factor()).abs() > 0.01 { self.p.robot.set_speed_factor(f); }
        }).response.on_hover_text("1x is 18°/s per joint, 8x is 144°/s. Base and shoulder stop at 5x and the elbow at 6x, because the arm swings too much above that");
        if max < MAX_FACTOR { ui.small(format!("The board has an older firmware. Install the new one with flash.ps1 for up to {MAX_FACTOR:.0}x.")); }
    }

    fn power_dialog(&mut self, ctx: &egui::Context, now: f64) {
        let Some(po) = &mut self.power_on else { return };
        let mut cancel = false;
        let mut start = false;
        egui::Window::new("Power on the arm").collapsible(false).resizable(false).anchor(Align2::CENTER_TOP, vec2(0.0, 90.0)).show(ctx, |ui| {
            if let Some(t) = po.since { ui.label(format!("Powering up… {:.0} s", (3.5 - (now - t)).max(0.0))); return; }
            ui.set_max_width(400.0);
            ui.label("At power-on the servos snap to the pose shown in the 3D view. Jog the simulation until it matches how the arm really stands, or hold the arm upright and choose Home.");
            ui.checkbox(&mut po.matched, "The arm matches the 3D view and the area is clear");
            ui.horizontal(|ui| {
                if ui.button("Home (upright)").clicked() { self.c.q = HOME; }
                start = ui.add_enabled(po.matched, egui::Button::new("Power on").fill(RED)).clicked();
                cancel = ui.button("Cancel").clicked();
            });
        });
        if start { po.since = Some(now); }
        if cancel { self.power_on = None; }
    }

    fn power_off_dialog(&mut self, ctx: &egui::Context, now: f64) {
        let Some(po) = &mut self.power_off else { return };
        let (mut start, mut cancel) = (false, false);
        egui::Window::new("Power off the arm").collapsible(false).resizable(false).anchor(Align2::CENTER_TOP, vec2(0.0, 90.0)).show(ctx, |ui| {
            ui.set_max_width(400.0);
            if let Some(t) = po.since {
                match power_off_step(now - t, self.arm_power as u8) {
                    OffStep::Wait(s) => {
                        ui.label(RichText::new(format!("Hold the arm. Power off in {:.0} s", s.ceil())).color(AMBER).strong());
                        cancel = ui.button("Cancel").clicked();
                    }
                    _ => { ui.label("Switching off… Keep holding the arm."); }
                }
                return;
            }
            ui.label("Without power the arm drops at once. Hold it, then switch off. You have 3 seconds after the click to use both hands.");
            ui.checkbox(&mut po.held, "I am holding the arm");
            ui.horizontal(|ui| {
                start = ui.add_enabled(po.held, egui::Button::new("Power off").fill(RED)).clicked();
                cancel = ui.button("Cancel").clicked();
            });
        });
        if start { po.since = Some(now); }
        if cancel { self.power_off = None; }
    }

    fn program_panel(&mut self, ui: &mut Ui) {
        let locked = self.locked();
        ui.horizontal(|ui| {
            ui.add_enabled_ui(!locked, |ui| {
                egui::ComboBox::from_id_salt("prog").selected_text(self.p.programs[self.prog].name.clone()).show_ui(ui, |ui| {
                    for i in 0..self.p.programs.len() { if ui.selectable_value(&mut self.prog, i, self.p.programs[i].name.clone()).changed() { self.sel = None; self.check = None; } }
                });
                if ui.button("+").on_hover_text("New program").clicked() {
                    let n = (1..).map(|i| format!("Program{i}")).find(|n| self.p.programs.iter().all(|p| p.name != *n)).expect("unbounded range");
                    self.p.programs.push(Program { name: n, body: vec![] });
                    self.prog = self.p.programs.len() - 1;
                }
                if ui.add_enabled(self.p.programs.len() > 1, egui::Button::new("Delete")).clicked() { self.p.programs.remove(self.prog); self.prog = 0; self.sel = None; }
                let old = self.p.programs[self.prog].name.clone();
                let mut name = old.clone();
                if ui.add(egui::TextEdit::singleline(&mut name).desired_width(90.0)).changed() && !name.is_empty() && self.p.programs.iter().all(|p| p.name != name) {
                    self.p.programs[self.prog].name = name.clone();
                    rename(&mut self.p, &|c| if let Cmd::Call { program } = c && *program == old { *program = name.clone(); });
                }
            });
        });
        let mut edits = vec![];
        if !locked {
            let first = self.p.points.first().map(|p| p.name.clone()).unwrap_or_default();
            for (group, cmds) in blocks::palette(&first) {
                ui.horizontal(|ui| {
                    ui.add_sized([42.0, 20.0], egui::Label::new(RichText::new(group).small()));
                    for (name, cmd) in cmds {
                        let r = ui.add(egui::Button::new(RichText::new(name).color(Color32::WHITE)).fill(blocks::colour(&cmd)).sense(Sense::click_and_drag()));
                        r.dnd_set_drag_payload(Drag::New(cmd.clone()));
                        if r.on_hover_text("Click to add after the selection, or drag into place").clicked() {
                            let body = &self.p.programs[self.prog].body;
                            let l = self.sel.and_then(|id| blocks::locate(body, id, None, 0)).map(|l| Loc { at: l.at + 1, ..l }).unwrap_or(Loc { parent: None, child: 0, at: body.len() });
                            edits.push(Edit::Insert(l, Drag::New(cmd)));
                        }
                    }
                });
            }
        } else { ui.colored_label(AMBER, if self.calibrating.is_some() { "Calibration in progress" } else { "Program loaded: end it to edit" }); }
        ui.separator();
        egui::ScrollArea::vertical().auto_shrink([false; 2]).show(ui, |ui| {
            let mut v = blocks::View {
                selected: self.sel, running: self.c.node, bad: self.check.as_ref().and_then(|c| c.problem.as_ref()).and_then(|p| p.0), edits: &mut edits, locked,
            };
            blocks::blocks(ui, &mut v, &self.p.programs[self.prog].body, None, 0);
        });
        for e in edits {
            match e {
                Edit::Select(id) => self.sel = Some(id),
                Edit::Breakpoint(id) => if !locked && let Some(n) = blocks::find(&mut self.p.programs[self.prog].body, id) { n.breakpoint = !n.breakpoint; },
                Edit::Insert(l, d) => if let Some(id) = blocks::insert(&mut self.p, self.prog, l, d) { self.sel = Some(id); },
            }
        }
    }

    fn points_panel(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            if ui.add_enabled(self.calibrating.is_none(), egui::Button::new("Teach current pose")).clicked() { self.teach(); }
            ui.small("Go uses 50 % speed");
        });
        let locked = self.locked();
        let (mut del, mut go) = (None, None);
        egui::ScrollArea::vertical().auto_shrink([false; 2]).show(ui, |ui| {
            for i in 0..self.p.points.len() {
                ui.push_id(i, |ui| {
                    let pose = self.p.robot.fk(&self.p.points[i].q, 0.0);
                    ui.horizontal(|ui| {
                        let old = self.p.points[i].name.clone();
                        let mut name = old.clone();
                        let ok = ui.add_enabled(!locked, egui::TextEdit::singleline(&mut name).desired_width(80.0)).changed();
                        if ok && !name.is_empty() && self.p.points.iter().all(|p| p.name != name) {
                            self.p.points[i].name = name.clone();
                            rename(&mut self.p, &|c| match c {
                                Cmd::Ptp { to, .. } | Cmd::Lin { to, .. } => if to.point == old { to.point = name.clone(); },
                                Cmd::Circ { via, to, .. } => for t in [via, to] { if t.point == old { t.point = name.clone(); } },
                                _ => {}
                            });
                        }
                        if ui.add_enabled(!locked, egui::Button::new("Go")).clicked() { go = Some(self.p.points[i].q); }
                        if ui.add_enabled(!locked, egui::Button::new("Update")).on_hover_text("Overwrite with the current pose").clicked() { self.p.points[i].q = self.c.q; }
                        if ui.add_enabled(!locked, egui::Button::new("Delete")).clicked() { del = Some(i); }
                    });
                    ui.small(format!("X {:.0}  Y {:.0}  Z {:.0}  tilt {:.0}°", pose.x, pose.y, pose.z, pose.pitch));
                    ui.collapsing("Edit", |ui| {
                        let mut q = self.p.points[i].q;
                        ui.horizontal_wrapped(|ui| for k in 0..6 { ui.add(DragValue::new(&mut q[k]).speed(0.2).range(self.p.robot.lo[k]..=self.p.robot.hi[k]).prefix(format!("A{} ", k + 1)).suffix("°").max_decimals(1)); });
                        let mut e = pose;
                        ui.horizontal_wrapped(|ui| {
                            for (v, n) in [(&mut e.x, "X "), (&mut e.y, "Y "), (&mut e.z, "Z ")] { ui.add(DragValue::new(v).speed(0.5).prefix(n).suffix(" mm").max_decimals(1)); }
                            ui.add(DragValue::new(&mut e.pitch).speed(0.3).prefix("tilt ").suffix("°").max_decimals(1));
                        });
                        if e != pose && let Ok(n) = self.p.robot.ik(&e, 0.0, &q) { q = n; }
                        if !locked { self.p.points[i].q = q; }
                    });
                    ui.separator();
                });
            }
        });
        if let Some(i) = del { self.p.points.remove(i); }
        if let Some(q) = go { self.c.sync(&self.p); self.c.speed_override = self.c.speed_override.max(0.05); self.c.go_to(&q, 50.0); }
    }

    fn cell_panel(&mut self, ui: &mut Ui) {
        let locked = self.locked();
        ui.add_enabled_ui(!locked, |ui| egui::ScrollArea::vertical().auto_shrink([false; 2]).show(ui, |ui| {
            ui.horizontal(|ui| {
                if ui.button("+ Obstacle").clicked() { self.p.items.push(Item { name: "Obstacle".into(), pos: [200.0, -150.0, 50.0], size: [60.0, 60.0, 100.0], part: false }); }
                if ui.button("+ Part").clicked() { self.p.items.push(Item { name: "Part".into(), pos: [245.0, 60.0, 15.0], size: [30.0; 3], part: true }); }
                if ui.button("Reset parts").on_hover_text("Put simulated parts back where they started").clicked() { self.c.reset_cell(); }
            });
            let mut del = None;
            for (i, it) in self.p.items.iter_mut().enumerate() {
                ui.push_id(i, |ui| {
                    ui.horizontal(|ui| {
                        if ui.selectable_label(self.sel_item == Some(i), if it.part { "Part" } else { "Obstacle" }).clicked() { self.sel_item = Some(i); }
                        ui.add(egui::TextEdit::singleline(&mut it.name).desired_width(90.0));
                        if ui.button("Delete").clicked() { del = Some(i); }
                    });
                    ui.horizontal(|ui| { ui.small("Centre"); for (k, n) in ["X ", "Y ", "Z "].into_iter().enumerate() { ui.add(DragValue::new(&mut it.pos[k]).prefix(n).max_decimals(1)); } });
                    ui.horizontal(|ui| { ui.small("Size"); for (k, n) in ["X ", "Y ", "Z "].into_iter().enumerate() { ui.add(DragValue::new(&mut it.size[k]).range(1.0..=1000.0).prefix(n).max_decimals(1)); } });
                });
                ui.separator();
            }
            if let Some(i) = del { self.p.items.remove(i); self.sel_item = None; }
            ui.heading("Bases");
            if ui.button("+ Base").clicked() { let n = format!("BASE{}", self.p.frames.len() + 1); self.p.frames.push(Frame { name: n, pos: [0.0; 3], rot: 0.0 }); }
            let mut del = None;
            for (i, f) in self.p.frames.iter_mut().enumerate() {
                ui.push_id(("f", i), |ui| ui.horizontal(|ui| {
                    ui.add(egui::TextEdit::singleline(&mut f.name).desired_width(60.0));
                    for (k, n) in ["X ", "Y ", "Z "].into_iter().enumerate() { ui.add(DragValue::new(&mut f.pos[k]).prefix(n).max_decimals(1)); }
                    ui.add(DragValue::new(&mut f.rot).prefix("rot ").suffix("°").max_decimals(1));
                    if ui.button("×").clicked() { del = Some(i); }
                }));
            }
            if let Some(i) = del { self.p.frames.remove(i); }
            ui.heading("Tools");
            if ui.button("+ Tool").clicked() { let n = format!("TOOL{}", self.p.tools.len() + 1); self.p.tools.push(Tool { name: n, length: 0.0 }); }
            let mut del = None;
            for (i, t) in self.p.tools.iter_mut().enumerate() {
                ui.push_id(("t", i), |ui| ui.horizontal(|ui| {
                    ui.add(egui::TextEdit::singleline(&mut t.name).desired_width(80.0));
                    ui.add(DragValue::new(&mut t.length).range(-60.0..=200.0).prefix("extra length ").suffix(" mm"));
                    if ui.button("×").clicked() { del = Some(i); }
                }));
            }
            if let Some(i) = del { self.p.tools.remove(i); }
        }));
    }

    fn setup_panel(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| { ui.label("Project"); ui.text_edit_singleline(&mut self.p.name); });
        let locked = self.locked();
        ui.heading("Servo calibration");
        ui.horizontal(|ui| {
            if ui.add_enabled(!locked && self.power_on.is_none() && self.power_off.is_none(), egui::Button::new("Calibrate…")).on_hover_text("Step by step: where each joint is straight, and how far it can move").clicked() { self.start_calibration(); }
            if ui.button("Export").on_hover_text("Save the calibration as a file").clicked() { host::download("braccio-calibration.json", &Calibration::of(&self.p.robot).save()); }
            ui.add_enabled_ui(!locked && !self.live, |ui| {
                if ui.button("Import…").clicked() { host::open_file(); }
                if ui.button("Reset").on_hover_text("Back to the standard values. Undo brings yours back").clicked() { Calibration::default().apply(&mut self.p.robot); self.say(false, "Calibration reset to the standard values"); }
            });
        });
        if self.live { ui.small("To type in values or import a file, leave live mode first."); }
        let (lo, hi) = self.p.robot.widest();
        let before = Calibration::of(&self.p.robot);
        let r = &mut self.p.robot;
        ui.add_enabled_ui(!self.live && !locked, |ui| {
            egui::Grid::new("cal").striped(true).show(ui, |ui| {
                for h in ["Joint", "Offset", "Reversed", "Min", "Max", "°/s", "°/s²"] { ui.strong(h); }
                ui.end_row();
                for i in 0..6 {
                    ui.label(NAMES[i]);
                    ui.add(DragValue::new(&mut r.servo_offset[i]).speed(0.1).range(-30.0..=30.0).suffix("°").max_decimals(1));
                    ui.add_enabled(i < 5, egui::Checkbox::without_text(&mut r.servo_reversed[i]));
                    ui.add(DragValue::new(&mut r.lo[i]).range(lo[i]..=hi[i]).max_decimals(0));
                    ui.add(DragValue::new(&mut r.hi[i]).range(lo[i]..=hi[i]).max_decimals(0));
                    ui.add(DragValue::new(&mut r.vmax[i]).range(1.0..=TOP_VMAX[i]).max_decimals(0));
                    ui.add(DragValue::new(&mut r.acc[i]).range(5.0..=TOP_ACC[i]).max_decimals(0));
                    r.hi[i] = r.hi[i].max(r.lo[i]);
                    ui.end_row();
                }
            });
            ui.heading("Dimensions (mm)");
            ui.horizontal_wrapped(|ui| for (k, n) in ["Shoulder height ", "Upper arm ", "Forearm ", "Wrist to tip "].into_iter().enumerate() { ui.add(DragValue::new(&mut r.links[k]).range(10.0..=500.0).prefix(n)); });
            ui.add(DragValue::new(&mut r.table_clearance).range(0.0..=100.0).prefix("Fingertip clearance to table ").suffix(" mm"));
        });
        // Values typed in here are meant for this arm.
        if Calibration::of(r) != before { r.borrowed = false; }
        ui.separator();
        ui.checkbox(&mut self.show_reach, "Show reachable area at the current height and tilt");
        ui.checkbox(&mut self.show_trace, "Show tool path");
    }

    fn start_calibration(&mut self) {
        self.c.abort();
        // Marks from practice say nothing about the real arm.
        if self.marks.0 != self.live { self.marks = (self.live, Marks::default()); }
        // After an interruption, go on at the first step that is still open.
        let page = STEPS.iter().position(|s| self.marks.1.get(*s).is_none()).map_or(CalPage::Summary, CalPage::Step);
        self.calibrating = Some(Calibrating { page, ready: false, fine: false, real: self.live, note: None });
    }

    /// The calibration window: one step at a time. Returns the jog it asks for.
    fn calibrate_dialog(&mut self, ctx: &egui::Context) -> Option<Jog> {
        let robot = &self.frame();
        let cal = self.calibrating.as_mut()?;
        if cal.real != self.live {
            self.calibrating = None;
            self.c.abort();
            self.say(false, "Calibration closed, because the arm went live or left live mode. Your marks are kept until you start the other mode");
            return None;
        }
        let old = &self.p.robot;
        let marks = &mut self.marks.1;
        let q = self.c.q;
        let idle = self.c.state == State::Idle;
        // How far the real arm is behind the pose it was sent.
        let lag = if !cal.real { 0.0 } else { self.arm.map_or(f64::MAX, |a| (0..6).map(|k| (a[k] - q[k]).abs()).fold(0.0, f64::max)) };
        let still = idle && !self.c.moving() && lag < 0.2;
        let upright = marks.upright(robot);
        let is_upright = (0..6).all(|k| (q[k] - upright[k]).abs() < 0.5);
        if still && is_upright { cal.ready = true; }
        let result = marks.result(old);
        let (mut v, mut go, mut move_up, mut save, mut close) = (0.0, None, false, false, false);
        let mut joint = 0;
        let big = |t: &str, c: Color32| egui::Button::new(RichText::new(t).color(Color32::WHITE).strong()).fill(c).min_size(vec2(0.0, 32.0));
        let (blue, green) = (Color32::from_rgb(40, 90, 150), Color32::from_rgb(34, 120, 70));
        egui::Window::new("Calibrate the servos").collapsible(false).resizable(false).default_pos([6.0, 48.0]).show(ctx, |ui| {
            ui.set_width(390.0);
            if cal.real { ui.colored_label(AMBER, "Keep the area clear and one hand near the power plug."); }
            else { ui.colored_label(AMBER, "Practice in the simulation. To calibrate your arm, go live first."); }
            // Overview: every mark, and a way to jump to it.
            if cal.page != CalPage::Saved {
                egui::Grid::new("marks").num_columns(4).min_col_width(86.0).show(ui, |ui| {
                    for h in ["", "Straight", "Lowest", "Highest"] { ui.weak(h); }
                    ui.end_row();
                    for k in 0..6 {
                        let done = STEPS.iter().filter(|s| s.0 == k).all(|s| marks.get(*s).is_some());
                        ui.label(RichText::new(NAMES[k]).color(if done { GREEN } else { Color32::from_gray(205) }));
                        for kind in [Kind::Straight, Kind::Lowest, Kind::Highest] {
                            let Some(n) = STEPS.iter().position(|s| *s == (k, kind)) else { ui.label(""); continue };
                            let text = match marks.get(STEPS[n]) { Some(s) => RichText::new(format!("{s:.0}°")).color(GREEN), None => RichText::new("to do").color(Color32::from_gray(130)) };
                            if ui.add_enabled(still, egui::Button::selectable(cal.page == CalPage::Step(n), text)).on_hover_text("Go to this step").clicked() { go = Some(CalPage::Step(n)); cal.note = None; }
                        }
                        ui.end_row();
                    }
                });
                ui.separator();
            }
            match cal.page {
                CalPage::Step(n) => {
                    let (i, kind) = STEPS[n];
                    joint = i;
                    let what = match (i, kind) { (5, Kind::Lowest) => "open", (5, _) => "closed", (_, Kind::Straight) => "straight", (_, Kind::Lowest) => "lowest", _ => "highest" };
                    ui.weak(format!("Step {} of {}, joint {} of 6", n + 1, STEPS.len(), i + 1));
                    ui.heading(format!("{}: {what}", NAMES[i]));
                    if let Some((bad, s)) = &cal.note { ui.colored_label(if *bad { RED } else { GREEN }, s); }
                    if !cal.ready {
                        ui.label("First bring the arm back upright. It moves slowly, all joints together.");
                        if still {
                            ui.horizontal(|ui| {
                                move_up = ui.add(big("Move upright", blue)).clicked();
                                if ui.button("Stay here").on_hover_text("Go on from the current pose, for example if something is in the way").clicked() { cal.ready = true; }
                            });
                        } else { ui.colored_label(AMBER, if matches!(self.c.state, State::Running | State::Idle) { "Moving… Esc stops the arm." } else { "The arm stopped on its way. Press End or Acknowledge at the top, then try again." }); }
                    } else {
                        ui.label(HOW[n]);
                        ui.horizontal(|ui| {
                            let b = |t, on| { let b = egui::Button::new(RichText::new(t).size(20.0)).min_size(vec2(70.0, 36.0)).sense(Sense::click_and_drag()); if on { b.fill(blue) } else { b } };
                            ui.add_enabled_ui(idle, |ui| {
                                if ui.add(b("−", kind != Kind::Highest)).is_pointer_button_down_on() { v = -1.0; }
                                if ui.add(b("+", kind != Kind::Lowest)).is_pointer_button_down_on() { v = 1.0; }
                            });
                            ui.selectable_value(&mut cal.fine, false, "Slow");
                            ui.selectable_value(&mut cal.fine, true, "Fine");
                            ui.monospace(format!("{:.1}°", robot.to_servo(&q)[i]));
                        });
                        let wide = search_range(robot);
                        let at_end = match kind { Kind::Straight => false, Kind::Lowest => q[i] < wide.lo[i] + AT_END, Kind::Highest => q[i] > wide.hi[i] - AT_END };
                        if at_end { ui.colored_label(GREEN, "This is the end of the allowed range. If the servo is quiet, mark it."); }
                        else if kind != Kind::Straight { ui.colored_label(AMBER, "Let go just before the joint touches something. If it buzzes, move back at once: a blocked servo overheats."); }
                        if ui.add_enabled(still, big(&format!("{} is {what} here: mark it", NAMES[i]), green)).clicked() {
                            cal.note = Some(match marks.mark(STEPS[n], robot, &q) {
                                Err(e) => (true, e),
                                Ok(()) => {
                                    go = Some(if n + 1 < STEPS.len() { CalPage::Step(n + 1) } else { CalPage::Summary });
                                    (false, format!("Marked: {} {what} at {:.0}°", NAMES[i], robot.to_servo(&q)[i]))
                                }
                            });
                        }
                    }
                    ui.separator();
                    ui.horizontal(|ui| {
                        ui.add_enabled_ui(still, |ui| {
                            if ui.add_enabled(n > 0, egui::Button::new("Back")).clicked() { go = Some(CalPage::Step(n - 1)); cal.note = None; }
                            if ui.button("Skip").on_hover_text("Leave this value as it is").clicked() { go = Some(if n + 1 < STEPS.len() { CalPage::Step(n + 1) } else { CalPage::Summary }); cal.note = None; }
                            if ui.button("Finish…").on_hover_text("Check and save what you have marked so far").clicked() { go = Some(CalPage::Summary); cal.note = None; }
                        });
                        close = ui.button("Close").on_hover_text("Your marks are kept until you close the app").clicked();
                    });
                }
                CalPage::Summary => {
                    ui.heading("Check and save");
                    match &result {
                        Err(e) => { ui.colored_label(RED, e); }
                        Ok(_) if marks.is_empty() => { ui.label("Nothing is marked yet. Choose a step in the table above."); }
                        Ok(r) => {
                            egui::Grid::new("result").striped(true).num_columns(4).min_col_width(86.0).show(ui, |ui| {
                                for h in ["New values", "Offset", "Min", "Max"] { ui.strong(h); }
                                ui.end_row();
                                for k in 0..6 {
                                    ui.label(NAMES[k]);
                                    for (new, old, d) in [(r.servo_offset[k], old.servo_offset[k], 1), (r.lo[k], old.lo[k], 0), (r.hi[k], old.hi[k], 0)] {
                                        let changed = (new - old).abs() > 0.04;
                                        ui.label(RichText::new(format!("{new:.d$}°")).color(if changed { GREEN } else { Color32::from_gray(140) }));
                                    }
                                    ui.end_row();
                                }
                            });
                            ui.small(format!("Green values are new. The app keeps {MARGIN:.0}° away from the ends you marked. Steps you skipped change nothing."));
                        }
                    }
                    ui.horizontal(|ui| {
                        save = ui.add_enabled(cal.real && still && !marks.is_empty() && result.is_ok(), big("Save calibration", green)).on_disabled_hover_text("Needs a live arm that stands still, and at least one mark").clicked();
                        if ui.add_enabled(!marks.is_empty(), egui::Button::new("Start over")).on_hover_text("Delete all marks").clicked() { *marks = Marks::default(); go = Some(CalPage::Step(0)); }
                        close = ui.button("Close").clicked();
                    });
                }
                CalPage::Saved => {
                    ui.heading("Calibration saved");
                    ui.label("Now check it: press Move upright. The arm should stand exactly straight.");
                    ui.label("If you taught points before, check them too. The real arm now stands a little differently there.");
                    ui.horizontal(|ui| {
                        move_up = ui.add_enabled(still, big("Move upright", blue)).clicked();
                        if ui.button("Export").on_hover_text("Save the calibration as a file").clicked() { host::download("braccio-calibration.json", &Calibration::of(old).save()); }
                        close = ui.button("Close").clicked();
                    });
                }
            }
        });
        if let Some(p) = go { (cal.page, cal.ready, cal.fine) = (p, false, false); }
        let speed: f64 = if cal.fine { 2.0 } else { 8.0 };
        if move_up {
            let top = self.p.robot.vmax.iter().copied().fold(1.0, f64::max);
            self.c.go_to(&upright, 1500.0 / top);
        }
        if save && let Ok(r) = result {
            cal.page = CalPage::Saved;
            self.p.robot = r;
            self.marks.1 = Marks::default();
            // Written at once, in case the app is closed right away.
            self.seen = self.p.clone();
            self.check = None;
            self.commit();
            self.say(false, "Calibration saved");
        }
        if close { self.calibrating = None; self.c.abort(); return None; }
        // Do not run ahead of the arm, and stop at once when the button is let go.
        if lag > 3.0 { v = 0.0; }
        if v == 0.0 && self.c.state == State::Idle && self.c.moving() { self.c.abort(); }
        (v != 0.0).then(|| Jog::Joint(std::array::from_fn(|k| if k == joint { v * speed.min(self.p.robot.vmax[k]) } else { 0.0 })))
    }
    fn inspector(&mut self, ui: &mut Ui) {
        let Some(id) = self.sel else { ui.weak("Select a block to edit it"); return };
        let (points, programs, frames, tools): (Vec<_>, Vec<_>, Vec<_>, Vec<_>) = (
            self.p.points.iter().map(|p| p.name.clone()).collect(), self.p.programs.iter().map(|p| p.name.clone()).collect(),
            std::iter::once(String::new()).chain(self.p.frames.iter().map(|p| p.name.clone())).collect(), std::iter::once(String::new()).chain(self.p.tools.iter().map(|p| p.name.clone())).collect(),
        );
        let q = self.c.q;
        let locked = self.locked();
        let Some(n) = blocks::find(&mut self.p.programs[self.prog].body, id) else { self.sel = None; return };
        fn pick(ui: &mut Ui, id: &str, v: &mut String, all: &[String], none: &str) {
            let show = |s: &str| if s.is_empty() { none.to_string() } else { s.to_string() };
            egui::ComboBox::from_id_salt(id).selected_text(show(v)).show_ui(ui, |ui| for a in all { ui.selectable_value(v, a.clone(), show(a)); });
        }
        fn target(ui: &mut Ui, label: &str, t: &mut Target, points: &[String]) {
            ui.horizontal(|ui| { ui.label(label); pick(ui, label, &mut t.point, points, "-"); });
            ui.horizontal(|ui| { ui.small("Offset"); for (k, n) in ["X", "Y", "Z"].into_iter().enumerate() { ui.small(n); ui.add(egui::TextEdit::singleline(&mut t.offset[k]).desired_width(52.0)); } });
        }
        fn text(ui: &mut Ui, label: &str, s: &mut String) { ui.horizontal(|ui| { ui.label(label); ui.add(egui::TextEdit::singleline(s).desired_width(170.0)); }); }
        let (mut dup, mut del, mut teach) = (false, false, None);
        ui.add_enabled_ui(!locked, |ui| {
            ui.strong(describe(&n.cmd));
            match &mut n.cmd {
                Cmd::Ptp { to, speed, blend } => {
                    target(ui, "Target", to, &points);
                    ui.add(egui::Slider::new(speed, 1.0..=100.0).text("speed %"));
                    ui.add(egui::Slider::new(blend, 0.0..=100.0).text("blend %"));
                    if ui.button("Teach target here").clicked() { teach = Some(to.point.clone()); }
                }
                Cmd::Lin { to, speed, blend } => {
                    target(ui, "Target", to, &points);
                    ui.add(egui::Slider::new(speed, 1.0..=300.0).text("mm/s"));
                    ui.add(egui::Slider::new(blend, 0.0..=100.0).text("blend %"));
                    if ui.button("Teach target here").clicked() { teach = Some(to.point.clone()); }
                }
                Cmd::Circ { via, to, speed, blend } => {
                    target(ui, "Via", via, &points);
                    target(ui, "End", to, &points);
                    ui.add(egui::Slider::new(speed, 1.0..=300.0).text("mm/s"));
                    ui.add(egui::Slider::new(blend, 0.0..=100.0).text("blend %"));
                }
                Cmd::Gripper { angle } => { ui.add(egui::Slider::new(angle, 10.0..=73.0).text("° (10 open, 73 closed)")); }
                Cmd::Wait { seconds } => text(ui, "Seconds", seconds),
                Cmd::WaitFor { cond } | Cmd::If { cond, .. } | Cmd::While { cond, .. } => text(ui, "Condition", cond),
                Cmd::Set { var, expr } => { text(ui, "Variable", var); text(ui, "Value", expr); }
                Cmd::Repeat { count, .. } => text(ui, "Times", count),
                Cmd::Call { program } => pick(ui, "call", program, &programs, "-"),
                Cmd::Frame { name } => pick(ui, "frame", name, &frames, "World"),
                Cmd::Tool { name } => pick(ui, "tool", name, &tools, "Gripper"),
                Cmd::Message { text: s } | Cmd::Comment { text: s } => text(ui, "Text", s),
                Cmd::Halt => { ui.label("Pauses until you continue"); }
            }
            ui.horizontal(|ui| {
                ui.checkbox(&mut n.enabled, "Enabled");
                ui.checkbox(&mut n.breakpoint, "Breakpoint");
                dup = ui.button("Duplicate").clicked();
                del = ui.button("Delete").clicked();
            });
        });
        let copy = dup.then(|| n.clone());
        if let Some(name) = teach && let Some(p) = self.p.points.iter_mut().find(|p| p.name == name) { p.q = q; self.say(false, format!("Taught {name}")); }
        if let Some(mut n) = copy {
            blocks::renumber(&mut n, &mut self.p.next_id);
            let body = &mut self.p.programs[self.prog].body;
            let l = blocks::locate(body, id, None, 0).expect("the block was just found");
            let new = n.id;
            let list = match l.parent { None => body, Some(p) => children_mut(&mut blocks::find(body, p).expect("parent exists").cmd).into_iter().nth(l.child).expect("child list exists") };
            list.insert(l.at + 1, n);
            self.sel = Some(new);
        }
        if del { self.delete_selected(); }
    }

    fn jog_panel(&mut self, ui: &mut Ui) -> Option<Jog> {
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.cart_jog, false, "Joints");
            ui.selectable_value(&mut self.cart_jog, true, "Cartesian");
            ui.add(egui::Slider::new(&mut self.jog_speed, 0.05..=1.0).show_value(false).text("speed"));
        });
        let pose = self.c.pose();
        let mut v = [0.0; 6];
        let names = if self.cart_jog { ["X", "Y", "Z", "Tilt", "Roll", "Gripper"] } else { NAMES };
        let vals = if self.cart_jog { [pose.x, pose.y, pose.z, pose.pitch, pose.roll, self.c.q[5]] } else { self.c.q };
        ui.add_enabled_ui(self.c.state == State::Idle && self.calibrating.is_none(), |ui| egui::Grid::new("jog").num_columns(4).show(ui, |ui| {
            for i in 0..6 {
                ui.label(names[i]);
                let b = |t| egui::Button::new(t).min_size(vec2(38.0, 24.0)).sense(Sense::click_and_drag());
                if ui.add(b("−")).is_pointer_button_down_on() { v[i] = -1.0; }
                if ui.add(b("+")).is_pointer_button_down_on() { v[i] = 1.0; }
                ui.monospace(format!("{:7.1}{}", vals[i], if self.cart_jog && i < 3 { " mm" } else { "°" }));
                ui.end_row();
            }
        }));
        ui.horizontal(|ui| {
            if ui.add_enabled(self.calibrating.is_none(), egui::Button::new("Teach point")).clicked() { self.teach(); }
            if ui.add_enabled(!self.locked(), egui::Button::new("Home")).clicked() { self.c.go_to(&HOME, 50.0); }
        });
        v.iter().any(|x| *x != 0.0).then(|| self.jog(v))
    }

    fn chart(&self, ui: &mut Ui, now: f64, range: (f64, f64), unit: &str, series: &[(Color32, &str, &dyn Fn(&Sample) -> Option<f64>)]) {
        let (r, resp) = ui.allocate_exact_size(ui.available_size(), Sense::hover());
        let p = ui.painter_at(r);
        p.rect_filled(r, 4.0, Color32::from_rgb(18, 20, 25));
        let plot = Rect::from_min_max(r.min + vec2(44.0, 8.0), r.max - vec2(130.0, 18.0));
        let span = 30.0;
        let at = |t: f64, v: f64| egui::pos2(plot.right() - ((now - t) / span) as f32 * plot.width(), plot.bottom() - ((v - range.0) / (range.1 - range.0)) as f32 * plot.height());
        let grey = Color32::from_gray(140);
        for k in 0..=4 {
            let v = range.0 + (range.1 - range.0) * k as f64 / 4.0;
            let y = at(now, v).y;
            p.line_segment([egui::pos2(plot.left(), y), egui::pos2(plot.right(), y)], Stroke::new(1.0, Color32::from_gray(48)));
            p.text(egui::pos2(plot.left() - 6.0, y), Align2::RIGHT_CENTER, format!("{v:.0}{unit}"), FontId::proportional(11.0), grey);
        }
        for s in [0.0, 10.0, 20.0, 30.0] { p.text(egui::pos2(at(now - s, range.0).x, plot.bottom() + 3.0), Align2::CENTER_TOP, format!("−{s:.0} s"), FontId::proportional(11.0), grey); }
        let clip = p.with_clip_rect(plot);
        // Under the pointer the legend shows past values, otherwise the latest ones.
        let probe = resp.hover_pos().filter(|h| plot.contains(*h)).map(|h| now - ((plot.right() - h.x) / plot.width()) as f64 * span);
        let shown = match probe { Some(t) => self.hist.iter().min_by(|a, b| (a.t - t).abs().total_cmp(&(b.t - t).abs())), None => self.hist.back() };
        if let (Some(_), Some(s)) = (probe, shown) { let x = at(s.t, 0.0).x; clip.line_segment([egui::pos2(x, plot.top()), egui::pos2(x, plot.bottom())], Stroke::new(1.0, grey)); }
        for (i, (c, name, f)) in series.iter().enumerate() {
            let pts: Vec<_> = self.hist.iter().filter_map(|s| f(s).map(|v| at(s.t, v))).collect();
            clip.add(egui::Shape::line(pts, Stroke::new(1.6, *c)));
            let v = shown.and_then(f).map(|v| format!("{v:.1}")).unwrap_or("–".into());
            let y = plot.top() + 7.0 + i as f32 * 15.0;
            p.circle_filled(egui::pos2(plot.right() + 14.0, y), 4.0, *c);
            p.text(egui::pos2(plot.right() + 23.0, y), Align2::LEFT_CENTER, format!("{name}  {v}"), FontId::proportional(12.0), Color32::from_gray(215));
        }
    }

    fn bottom_panel(&mut self, ui: &mut Ui, now: f64) {
        ui.horizontal(|ui| {
            for (b, n) in [(Bottom::Joints, "Joint angles"), (Bottom::Speed, "Tool speed"), (Bottom::Io, "Signals and variables"), (Bottom::Log, "Log"), (Bottom::Code, "Listing")] { ui.selectable_value(&mut self.bottom, b, n); }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if let Some(c) = self.c.last_cycle { ui.small(format!("Last cycle {c:.1} s")); }
                if matches!(self.c.state, State::Running | State::Paused) { ui.small(format!("Cycle {:.1} s", self.c.cycle)); }
                if self.was_connected { ui.small(format!("Arm link {:.0} ms", host::link()[5])); }
                if let Some((_, bad, s)) = self.log.last() { ui.label(RichText::new(s).small().color(if *bad { RED } else { Color32::from_gray(170) })); }
            });
        });
        match self.bottom {
            Bottom::Joints => {
                let fs: [Box<dyn Fn(&Sample) -> Option<f64>>; 6] = std::array::from_fn(|i| Box::new(move |s: &Sample| Some(s.q[i])) as _);
                let series: Vec<_> = (0..6).map(|i| (CURVES[i], NAMES[i], &*fs[i])).collect();
                self.chart(ui, now, (0.0, 180.0), "°", &series);
            }
            Bottom::Speed => {
                let top = self.hist.iter().map(|s| s.speed).fold(50.0, f64::max);
                let lag = |s: &Sample| s.arm.map(|a| (0..6).map(|i| (a[i] - s.q[i]).abs()).fold(0.0, f64::max));
                self.chart(ui, now, (0.0, (top / 20.0).ceil() * 20.0), "", &[(CURVES[3], "Tool mm/s", &|s| Some(s.speed)), (CURVES[0], "Arm lag °", &lag)]);
            }
            Bottom::Io => {
                egui::ScrollArea::vertical().auto_shrink([false; 2]).show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label("Simulated inputs");
                        for k in INPUTS {
                            let on = self.c.vars.get(k).copied().unwrap_or(0.0) != 0.0;
                            if ui.selectable_label(on, k).clicked() { self.c.vars.insert(k.into(), if on { 0.0 } else { 1.0 }); }
                        }
                    });
                    let locked = self.locked();
                    let mut del = None;
                    egui::Grid::new("vars").striped(true).show(ui, |ui| {
                        for h in ["Variable", "Now", "Start value", ""] { ui.strong(h); }
                        ui.end_row();
                        for (k, v) in &mut self.p.vars {
                            ui.label(k);
                            ui.monospace(format!("{}", self.c.vars.get(k).copied().unwrap_or(*v)));
                            ui.add_enabled(!locked, DragValue::new(v));
                            if ui.add_enabled(!locked, egui::Button::new("Delete")).clicked() { del = Some(k.clone()); }
                            ui.end_row();
                        }
                        for (k, v) in self.c.vars.iter().filter(|(k, _)| !self.p.vars.contains_key(*k) && !INPUTS.contains(&k.as_str())) { ui.label(k); ui.monospace(format!("{v}")); ui.weak("set by program"); ui.end_row(); }
                    });
                    if let Some(k) = del { self.p.vars.remove(&k); }
                    if ui.add_enabled(!locked, egui::Button::new("+ Variable")).clicked() {
                        let n = (1..).map(|i| format!("v{i}")).find(|n| !self.p.vars.contains_key(n)).expect("unbounded range");
                        self.p.vars.insert(n, 0.0);
                    }
                });
            }
            Bottom::Log => { egui::ScrollArea::vertical().auto_shrink([false; 2]).stick_to_bottom(true).show(ui, |ui| for (t, bad, s) in &self.log { ui.label(RichText::new(format!("{t:8.1} s  {s}")).monospace().color(if *bad { Color32::from_rgb(255, 120, 105) } else { Color32::from_gray(205) })); }); }
            Bottom::Code => { egui::ScrollArea::both().auto_shrink([false; 2]).show(ui, |ui| ui.label(RichText::new(listing(&self.p)).monospace())); }
        }
    }

    fn view3d(&mut self, ui: &mut Ui) {
        let (rect, resp) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
        self.cam.input(ui, &resp);
        ui.painter().rect_filled(rect, 0.0, Color32::from_rgb(20, 23, 29));
        let mut s = view::Scene::default();
        s.floor();
        for (i, it) in self.c.items.iter().enumerate() { s.item(it, self.left == Left::Cell && self.sel_item == Some(i)); }
        s.robot(&self.p.robot, &self.c.q, self.c.tool, false);
        if let Some(a) = self.arm && self.arm_power == 2.0 && (0..6).any(|i| (a[i] - self.c.q[i]).abs() > 2.0) { s.robot(&self.p.robot, &a, self.c.tool, true); }
        let mut path = |pts: &mut dyn Iterator<Item = [f64; 3]>, c: Color32| { let mut last = None; for p in pts { let p = view::f3(p); if let Some(l) = last { s.line(l, p, c); } last = Some(p); } };
        if self.show_trace {
            if let Some(c) = &self.check { path(&mut c.path.iter().copied(), Color32::from_rgb(120, 130, 150)); }
            path(&mut self.trace.iter().copied(), Color32::from_rgb(255, 210, 70));
        }
        let pose = self.c.pose();
        if self.show_reach {
            for x in -24..=24 { for y in -24..=24 {
                let g = Pose { x: x as f64 * 18.0, y: y as f64 * 18.0, ..pose };
                if self.p.robot.ik(&g, self.c.tool, &self.c.q).is_ok() {
                    let p = view::f3([g.x, g.y, g.z]);
                    s.line([p[0] - 4.0, p[1], p[2]], [p[0] + 4.0, p[1], p[2]], GREEN);
                    s.line([p[0], p[1] - 4.0, p[2]], [p[0], p[1] + 4.0, p[2]], GREEN);
                }
            } }
        }
        let marks: Vec<_> = self.p.points.iter().map(|p| { let t = self.p.robot.fk(&p.q, 0.0); (view::f3([t.x, t.y, t.z]), p.name.clone()) }).collect();
        for (m, _) in &marks { s.triad(*m, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], 14.0); }
        for f in &self.p.frames { let (n, c) = (f.rot.to_radians() as f32).sin_cos(); s.triad(view::f3(f.pos), [[c, n, 0.0], [-n, c, 0.0], [0.0, 0.0, 1.0]], 60.0); }
        if let Some(r) = &self.renderer { r.show(ui, rect, s, &self.cam); }
        let p = ui.painter_at(rect);
        for (m, n) in marks.iter().map(|(m, n)| (*m, n.as_str())).chain(self.p.frames.iter().map(|f| (view::f3(f.pos), f.name.as_str()))).chain([([115.0, 0.0, 0.0], "X"), ([0.0, 115.0, 0.0], "Y")]) {
            if let Some(at) = self.cam.project(m, rect) { p.text(at + vec2(6.0, -6.0), Align2::LEFT_BOTTOM, n, FontId::proportional(12.0), Color32::from_gray(210)); }
        }
        p.text(rect.left_top() + vec2(12.0, 10.0), Align2::LEFT_TOP, format!("X {:.0}  Y {:.0}  Z {:.0} mm   tilt {:.0}°   roll {:.0}°", pose.x, pose.y, pose.z, pose.pitch, pose.roll), FontId::monospace(13.0), Color32::from_gray(225));
        p.text(rect.left_bottom() + vec2(12.0, -8.0), Align2::LEFT_BOTTOM, "Drag: turn   Right-drag: move   Wheel: zoom", FontId::proportional(11.5), Color32::from_gray(130));
        let mut x = rect.right() - 12.0;
        for (n, yaw, pitch) in [("Top", 0.0, 1.55), ("Side", -std::f32::consts::FRAC_PI_2, 0.05), ("Front", 0.0, 0.05), ("3D", 0.75, 0.42)] {
            let b = Rect::from_min_size(egui::pos2(x - 52.0, rect.top() + 8.0), vec2(52.0, 22.0));
            if ui.put(b, egui::Button::new(n).wrap_mode(egui::TextWrapMode::Extend)).clicked() { self.cam = view::Camera { yaw, pitch, ..Default::default() }; }
            x -= 56.0;
        }
    }

    fn keys(&mut self, ctx: &egui::Context) {
        let typing = ctx.egui_wants_keyboard_input();
        let k = |key| ctx.input(|i| i.key_pressed(key));
        if k(Key::Escape) { self.stop_all("Esc"); }
        if k(Key::F5) && self.c.state != State::Running { self.run(false); }
        if k(Key::F6) { self.c.pause(); }
        if k(Key::F10) && self.c.state != State::Running { self.run(true); }
        if typing { return; }
        if k(Key::Delete) { self.delete_selected(); }
        let (ctrl, shift) = ctx.input(|i| (i.modifiers.command, i.modifiers.shift));
        if ctrl && k(Key::Z) { self.undo_redo(!shift); }
        if ctrl && k(Key::Y) { self.undo_redo(false); }
    }
}

/// Applies a change to every block of every program.
fn rename(p: &mut Project, f: &dyn Fn(&mut Cmd)) {
    fn walk(b: &mut Vec<Node>, f: &dyn Fn(&mut Cmd)) { for n in b { f(&mut n.cmd); for c in children_mut(&mut n.cmd) { walk(c, f); } } }
    for g in &mut p.programs { walk(&mut g.body, f); }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        #[cfg(windows)]
        host::window_icon(_frame);
        let ctx = ui.ctx().clone();
        let now = ctx.input(|i| i.time);
        let dt = (now - self.last_time).clamp(0.0, 0.1);
        self.last_time = now;
        if let Some(f) = host::take_file() { self.load_file(&f); }
        self.keys(&ctx);
        let mut jog = self.gamepad();
        egui::Panel::top("bar").show(ui, |ui| { ui.add_space(4.0); self.toolbar(ui); ui.add_space(4.0); });
        egui::Panel::bottom("bottom").resizable(true).default_size(190.0).min_size(90.0).show(ui, |ui| self.bottom_panel(ui, now));
        egui::Panel::left("left").resizable(true).default_size(370.0).min_size(300.0).show(ui, |ui| {
            ui.horizontal(|ui| for (l, n) in [(Left::Program, "Program"), (Left::Points, "Points"), (Left::Cell, "Cell"), (Left::Setup, "Setup")] { ui.selectable_value(&mut self.left, l, n); });
            ui.separator();
            match self.left { Left::Program => self.program_panel(ui), Left::Points => self.points_panel(ui), Left::Cell => self.cell_panel(ui), Left::Setup => self.setup_panel(ui) }
        });
        egui::Panel::right("right").resizable(false).default_size(300.0).show(ui, |ui| egui::ScrollArea::vertical().auto_shrink([false; 2]).show(ui, |ui| {
            ui.heading("Real arm");
            self.arm_panel(ui);
            ui.separator();
            self.speed_setting(ui);
            ui.separator();
            ui.heading("Jog");
            if self.pad_on { ui.colored_label(GREEN, "Controller ready"); } else { ui.colored_label(AMBER, format!("Xbox: {}", host::pad_hint())); }
            ui.collapsing("Controller buttons", |ui| for s in [
                "LB: hold to move the real arm", "B: STOP", "A: run / pause", "X: save point", "Y: joint / Cartesian", "Left stick: base, shoulder (Y, X)",
                "Right stick: wrist roll, elbow (roll, Z)", "D-pad up/down: wrist pitch", "D-pad left/right: jog speed", "RB: hold for fine jogging", "RT / LT: close / open gripper",
            ] { ui.small(s); });
            if let Some(j) = self.jog_panel(ui) { jog = Some(j); }
            ui.separator();
            ui.heading("Block");
            self.inspector(ui);
        }));
        egui::CentralPanel::default().frame(egui::Frame::NONE).show(ui, |ui| self.view3d(ui));
        self.power_dialog(&ctx, now);
        self.power_off_dialog(&ctx, now);
        if self.calibrating.is_some() { jog = self.calibrate_dialog(&ctx); }

        // Simulation step, in slices so that collision checks stay fine-grained.
        self.follow_calibration();
        if self.calibrating.is_some() {
            if self.cell.is_none() { self.cell = Some((self.p.items.clone(), self.c.items.clone(), self.c.held)); }
            // Only the controller sees the widened limits, so they are never saved. Parts would only get in the way.
            let items = self.p.items.iter().filter(|i| !i.part).cloned().collect();
            self.c.sync(&Project { robot: search_range(&self.frame()), items, ..self.p.clone() });
        } else {
            self.c.sync(&self.p);
            if let Some((project, items, held)) = self.cell.take() && project == self.p.items { (self.c.items, self.c.held) = (items, held); }
        }
        // The arm must stand still while it powers on.
        if self.powering() { jog = None; self.c.abort(); }
        let chosen = self.c.speed_override;
        // The calibration has its own low speeds.
        if self.calibrating.is_some() { self.c.speed_override = 1.0; }
        else if self.live && self.mode == Mode::Slow { self.c.speed_override = chosen.min(SLOW * self.slow()); }
        let before = self.c.pose();
        let n = (dt / self.p.robot.step()).ceil().max(1.0) as usize;
        for _ in 0..n { self.c.tick(dt / n as f64, jog); }
        self.c.speed_override = chosen;
        for (bad, s) in std::mem::take(&mut self.c.log) { self.say(bad, s); }
        let a = self.c.pose();
        if dt > 0.0 {
            let speed = ((a.x - before.x).powi(2) + (a.y - before.y).powi(2) + (a.z - before.z).powi(2)).sqrt() / dt;
            self.hist.push_back(Sample { t: now, q: self.c.q, arm: self.arm, speed });
            while self.hist.front().is_some_and(|s| now - s.t > 31.0) { self.hist.pop_front(); }
            if self.trace.back().is_none_or(|t| (t[0] - a.x).abs() + (t[1] - a.y).abs() + (t[2] - a.z).abs() > 1.0) { self.trace.push_back([a.x, a.y, a.z]); if self.trace.len() > 4000 { self.trace.pop_front(); } }
        }
        self.link(now);
        let down = ctx.input(|i| i.pointer.any_down());
        self.history(now, down);
        if self.log.len() > 1000 { self.log.drain(..200); }
        ctx.request_repaint();
    }
}

#[cfg(windows)]
fn main() {
    let options = eframe::NativeOptions {
        depth_buffer: 24,
        viewport: egui::ViewportBuilder::default().with_inner_size([1400.0, 880.0]).with_min_inner_size([1000.0, 640.0])
            .with_icon(egui::IconData::default()), // empty: host::window_icon sets the real one
        ..Default::default()
    };
    if let Err(e) = eframe::run_native("Braccio Studio", options, Box::new(|cc| Ok(Box::new(App::new(cc))))) {
        rfd::MessageDialog::new().set_title("Braccio Studio").set_description(format!("The app could not start: {e}")).show();
    }
}

#[cfg(target_arch = "wasm32")]
fn main() {
    use wasm_bindgen::JsCast as _;
    wasm_bindgen_futures::spawn_local(async {
        let canvas = web_sys::window().and_then(|w| w.document()).and_then(|d| d.get_element_by_id("canvas"))
            .and_then(|e| e.dyn_into::<web_sys::HtmlCanvasElement>().ok()).expect("index.html has the canvas");
        let options = eframe::WebOptions { depth_buffer: 24, ..Default::default() };
        eframe::WebRunner::new().start(canvas, options, Box::new(|cc| Ok(Box::new(App::new(cc))))).await.expect("eframe starts");
    });
}
