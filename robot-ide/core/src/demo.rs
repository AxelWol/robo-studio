//! Demo projects offered in the app. They keep the user's robot settings, so calibration and speed stay as they are.
use crate::examples as ex;
use crate::kin::{Joints, Pose, RobotCfg, SERVO_HI, SERVO_LO};
use crate::plan::ptp;
use crate::program::{Cmd, HOME, Node, Point, Program, Project, Target, children_mut};
use crate::world::{Item, collision};

pub struct Demo {
    pub group: &'static str,
    pub name: &'static str,
    pub about: &'static str,
    make: fn(&RobotCfg, u64) -> Result<Project, String>,
}

impl Demo {
    /// Creates the project, or says why it cannot run with these settings. The seed varies demos that use chance.
    pub fn open(&self, robot: &RobotCfg, seed: u64) -> Result<Project, String> {
        // Create it with the standard gripper settings first, so that a narrower range gets its own message below.
        let standard = RobotCfg::default();
        let mut plain = robot.clone();
        (plain.lo[5], plain.hi[5], plain.servo_offset[5]) = (standard.lo[5], standard.hi[5], standard.servo_offset[5]);
        let mut p = (self.make)(&plain, seed)?;
        p.robot = robot.clone();

        let (mut from, mut to) = (HOME[5], HOME[5]);
        for program in &mut p.programs { gripper_range(&mut program.body, &mut from, &mut to); }
        let lo = robot.lo[5].max(SERVO_LO[5] - robot.servo_offset[5]);
        let hi = robot.hi[5].min(SERVO_HI[5] - robot.servo_offset[5]);
        if from >= lo - 1e-6 && to <= hi + 1e-6 { return Ok(p); }
        let needs = if from == to { format!("at {from:.0}°") } else { format!("from {from:.0}° to {to:.0}°") };
        // Rounded inwards, so the message never shows an angle that is not allowed.
        let (lo, hi) = ((lo - 1e-6).ceil() + 0.0, (hi + 1e-6).floor() + 0.0);
        if lo > hi { return Err(format!("it needs the gripper {needs}, but the gripper limits and offset in Setup leave no usable angle")); }
        Err(format!("it needs the gripper {needs}, but Setup allows {lo:.0}° to {hi:.0}°"))
    }
}

fn gripper_range(body: &mut [Node], from: &mut f64, to: &mut f64) {
    for n in body {
        if let Cmd::Gripper { angle } = n.cmd { (*from, *to) = (from.min(angle), to.max(angle)); }
        for c in children_mut(&mut n.cmd) { gripper_range(c, from, to); }
    }
}

const DEMO: &str = "Demos";
/// One idea each, explained in MANUAL.md.
const EXAMPLE: &str = "Examples from the manual";

pub const DEMOS: [Demo; 19] = [
    Demo { group: DEMO, name: "Pick and place", about: "Moves two cubes onto a tray", make: |r, _| Project::pick_and_place(r) },
    Demo { group: DEMO, name: "Stack four boxes", about: "Picks up four different boxes and stacks them, the largest at the bottom", make: |r, _| stack_boxes(r) },
    Demo { group: DEMO, name: "20 random points", about: "Visits 20 random points in space. Every time you open it, the points are new", make: random_points },
    Demo { group: EXAMPLE, name: "First moves", about: "PTP, speed and messages", make: |r, _| ex::first_moves(r) },
    Demo { group: EXAMPLE, name: "Wave hello", about: "Points taught joint by joint, with smooth moves", make: |r, _| ex::wave_hello(r) },
    Demo { group: EXAMPLE, name: "Straight lines", about: "LIN and offsets: a rectangle from a single point", make: |r, _| ex::straight_lines(r) },
    Demo { group: EXAMPLE, name: "Circle", about: "CIRC: a full circle from two arcs", make: |r, _| ex::circle(r) },
    Demo { group: EXAMPLE, name: "Smooth corners", about: "The same path with and without blending", make: |r, _| ex::smooth_corners(r) },
    Demo { group: EXAMPLE, name: "Gripper and wait", about: "GRIPPER, WAIT and REPEAT", make: |r, _| ex::gripper_and_wait(r) },
    Demo { group: EXAMPLE, name: "Rows and columns", about: "Nested loops and variables: a grid of positions", make: |r, _| ex::rows_and_columns(r) },
    Demo { group: EXAMPLE, name: "Growing square", about: "WHILE with a variable size", make: |r, _| ex::growing_square(r) },
    Demo { group: EXAMPLE, name: "Patrol", about: "Conditions with and, or and not", make: |r, _| ex::patrol(r) },
    Demo { group: EXAMPLE, name: "Left or right", about: "IF and ELSE: sorts cubes to two sides", make: |r, _| ex::left_or_right(r) },
    Demo { group: EXAMPLE, name: "Fill a tray", about: "Subprograms: places cubes in rows", make: |r, _| ex::fill_a_tray(r) },
    Demo { group: EXAMPLE, name: "Signals", about: "WAIT FOR: reacts to the inputs in1 and in2", make: |r, _| ex::signals(r) },
    Demo { group: EXAMPLE, name: "Stop and check", about: "HALT: waits until you continue", make: |r, _| ex::stop_and_check(r) },
    Demo { group: EXAMPLE, name: "Three bases", about: "BASE: one subprogram at three places", make: |r, _| ex::three_bases(r) },
    Demo { group: EXAMPLE, name: "Draw a house", about: "TOOL: draws with a pen in the gripper", make: |r, _| ex::draw_a_house(r) },
    Demo { group: EXAMPLE, name: "Over the wall", about: "Avoids an obstacle", make: |r, _| ex::over_the_wall(r) },
];

/// Boxes to stack, bottom first: heading seen from the arm, width (and depth), height.
const BOXES: [(f64, f64, f64); 4] = [(40.0, 40.0, 40.0), (-40.0, 35.0, 32.0), (75.0, 30.0, 36.0), (-75.0, 25.0, 30.0)];
/// Distance of the stack from the arm's axis. The boxes stand at least as far away.
const RADIUS: f64 = 265.0;
/// The fingertips grip this far above a box's bottom.
const GRIP_HEIGHT: f64 = 20.0;
const LIFT: f64 = 50.0;

fn stack_boxes(robot: &RobotCfg) -> Result<Project, String> {
    let mut p = Project::empty();
    p.name = "Stack four boxes demo".into();
    p.robot = robot.clone();
    let mut main = vec![Cmd::Comment { text: "Stacks four different boxes, largest first".into() }, Cmd::Ptp { to: Target::new("HOME"), speed: 100.0, blend: 0.0 }];
    let mut floor = 0.0;
    for (i, (heading, width, height)) in BOXES.into_iter().enumerate() {
        let n = i + 1;
        let (s, c) = heading.to_radians().sin_cos();
        // A box stays upright only if the gripper has the same tilt when picking and placing. Take the steepest tilt that
        // reaches both. High layers need a flatter one, which reaches the table only farther out.
        let (far, taught) = (18..=36).rev().flat_map(|t| (0..=14).map(move |k| (t, RADIUS + 10.0 * k as f64))).find_map(|(t, far)| {
            let spots = [(far * c, far * s, GRIP_HEIGHT), (RADIUS, 0.0, floor + GRIP_HEIGHT + 1.0)];
            let at = |(x, y, z): (f64, f64, f64), up: f64| robot.ik(&Pose { x, y, z: z + up, pitch: 5.0 * t as f64, roll: 0.0 }, 0.0, &[90.0, 60.0, 150.0, 150.0, 90.0, 20.0]).ok();
            for s in spots { at(s, LIFT)?; }
            Some((far, [at(spots[0], 0.0)?, at(spots[1], 0.0)?]))
        }).ok_or(format!("box {n} is not reachable with the current robot settings"))?;
        p.items.push(Item { name: format!("Box {n}"), pos: [far * c, far * s, height / 2.0], size: [width, width, height], part: true });
        let (from, to) = (format!("BOX{n}"), format!("STACK{n}"));
        for (name, q) in [&from, &to].into_iter().zip(taught) { p.points.push(Point { name: name.clone(), q }); }
        let up = LIFT.to_string();
        let ptp = |pt: &str| Cmd::Ptp { to: Target::z(pt, &up), speed: 100.0, blend: 0.0 };
        let lin = |pt: &str, z: &str, speed: f64| Cmd::Lin { to: Target::z(pt, z), speed, blend: 0.0 };
        let steps = [
            Cmd::Gripper { angle: OPEN }, ptp(&from), lin(&from, "0", 40.0), Cmd::Gripper { angle: CLOSED }, lin(&from, &up, 60.0),
            ptp(&to), lin(&to, "0", 30.0), Cmd::Gripper { angle: OPEN }, lin(&to, &up, 60.0),
        ];
        let body = steps.into_iter().map(|c| p.node(c)).collect();
        let name = format!("Box{n}");
        p.programs.push(Program { name: name.clone(), body });
        main.push(Cmd::Call { program: name });
        floor += height;
    }
    main.extend([Cmd::Ptp { to: Target::new("HOME"), speed: 100.0, blend: 0.0 }, Cmd::Message { text: "Stacked four boxes".into() }]);
    p.programs[0].body = main.into_iter().map(|c| p.node(c)).collect();
    Ok(p)
}

const OPEN: f64 = 15.0;
const CLOSED: f64 = 65.0;

const POINTS: usize = 20;
/// Kept free above the table on top of the robot's own clearance.
const EXTRA_CLEARANCE: f64 = 25.0;
const MIN_DISTANCE: f64 = 40.0;

/// Random number from 0 to 1 (SplitMix64).
fn random(state: &mut u64) -> f64 {
    *state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
    let mut z = *state;
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
}

fn random_points(robot: &RobotCfg, mut seed: u64) -> Result<Project, String> {
    let mut p = Project::empty();
    p.name = "20 random points demo".into();
    p.robot = robot.clone();
    let mut strict = robot.clone();
    strict.table_clearance += EXTRA_CLEARANCE;
    strict.set_speed_factor(1.0); // slow means finely sampled paths, and the path itself does not depend on the speed
    let free = |a: &Joints, b: &Joints| ptp(&strict, a, b, 100.0).is_ok_and(|t| t.pts.iter().all(|q| collision(&strict, q, 0.0, &[]).is_none()));
    let far = robot.links[1..].iter().sum::<f64>();
    let mut at = HOME;
    let mut spots: Vec<[f64; 3]> = vec![];
    for _ in 0..50_000 {
        if spots.len() == POINTS { break; }
        let mut between = |lo: f64, hi: f64| lo + (hi - lo) * random(&mut seed);
        let s = [between(-far, far), between(-far, far), between(0.0, robot.links[0] + far)];
        let pose = Pose { x: s[0], y: s[1], z: s[2], pitch: between(0.0, 180.0), roll: 0.0 };
        if spots.iter().any(|o| (0..3).map(|i| (o[i] - s[i]).powi(2)).sum::<f64>() < MIN_DISTANCE * MIN_DISTANCE) { continue; }
        let Ok(q) = strict.ik(&pose, 0.0, &at) else { continue };
        // The way there must be free, and so must the way home, because any point may be the last one.
        if !free(&at, &q) || !free(&q, &HOME) { continue; }
        spots.push(s);
        p.points.push(Point { name: format!("P{}", spots.len()), q });
        at = q;
    }
    if spots.len() < POINTS { return Err(format!("only {} of {POINTS} random points are reachable with the current robot settings", spots.len())); }
    let go = |n: &str| Cmd::Ptp { to: Target::new(n), speed: 100.0, blend: 0.0 };
    let mut cmds = vec![Cmd::Comment { text: format!("Visits {POINTS} random points") }, go("HOME")];
    cmds.extend((1..=POINTS).map(|i| go(&format!("P{i}"))));
    cmds.extend([go("HOME"), Cmd::Message { text: format!("Visited {POINTS} points") }]);
    p.programs[0].body = cmds.into_iter().map(|c| p.node(c)).collect();
    Ok(p)
}
