//! The example programs from MANUAL.md. Each shows one idea and runs without editing.
use crate::kin::{Joints, Pose, RobotCfg};
use crate::program::{Cmd, Frame, HOME, Node, Point, Program, Project, Target, Tool, children_mut};
use crate::world::Item;

type Made = Result<Project, String>;
type Spot<'a> = (&'a str, [f64; 3], f64);

const OPEN: f64 = 15.0;
const CLOSED: f64 = 65.0;

fn node(cmd: Cmd) -> Node { Node { id: 0, enabled: true, breakpoint: false, cmd } }
fn to(p: &str) -> Target { Target::new(p) }
fn off(p: &str, x: &str, y: &str, z: &str) -> Target { Target { point: p.into(), offset: [x, y, z].map(String::from) } }
fn ptp(to: Target) -> Node { node(Cmd::Ptp { to, speed: 100.0, blend: 0.0 }) }
fn lin(to: Target, speed: f64) -> Node { lin_blend(to, speed, 0.0) }
fn lin_blend(to: Target, speed: f64, blend: f64) -> Node { node(Cmd::Lin { to, speed, blend }) }
fn circ(via: Target, to: Target) -> Node { node(Cmd::Circ { via, to, speed: 50.0, blend: 0.0 }) }
fn grip(angle: f64) -> Node { node(Cmd::Gripper { angle }) }
fn wait(s: &str) -> Node { node(Cmd::Wait { seconds: s.into() }) }
fn wait_for(c: &str) -> Node { node(Cmd::WaitFor { cond: c.into() }) }
fn set(v: &str, e: &str) -> Node { node(Cmd::Set { var: v.into(), expr: e.into() }) }
fn when(c: &str, then: Vec<Node>, other: Vec<Node>) -> Node { node(Cmd::If { cond: c.into(), then, other }) }
fn repeat(n: &str, body: Vec<Node>) -> Node { node(Cmd::Repeat { count: n.into(), body }) }
fn during(c: &str, body: Vec<Node>) -> Node { node(Cmd::While { cond: c.into(), body }) }
fn call(p: &str) -> Node { node(Cmd::Call { program: p.into() }) }
fn base(n: &str) -> Node { node(Cmd::Frame { name: n.into() }) }
fn tool(n: &str) -> Node { node(Cmd::Tool { name: n.into() }) }
fn say(t: &str) -> Node { node(Cmd::Message { text: t.into() }) }
fn note(t: &str) -> Node { node(Cmd::Comment { text: t.into() }) }
fn halt() -> Node { node(Cmd::Halt) }
fn home() -> Node { ptp(to("HOME")) }

/// A project with taught points (position in mm and tilt) and programs; the first program is the one that runs.
fn project(robot: &RobotCfg, name: &str, spots: &[Spot], programs: Vec<(&str, Vec<Node>)>) -> Made {
    let mut p = Project::empty();
    p.name = format!("{name} example");
    p.robot = robot.clone();
    for (n, [x, y, z], pitch) in spots {
        let q = robot.ik(&Pose { x: *x, y: *y, z: *z, pitch: *pitch, roll: 0.0 }, 0.0, &[90.0, 60.0, 150.0, 150.0, 90.0, HOME[5]])
            .map_err(|_| format!("{n} is not reachable with the current robot settings"))?;
        // Points never move the gripper in a program; this is only where "Go" leaves it.
        p.points.push(Point { name: n.to_string(), q: std::array::from_fn(|i| if i == 5 { HOME[5] } else { q[i] }) });
    }
    fn number(b: &mut [Node], next: &mut u64) {
        for n in b { *next += 1; n.id = *next; for c in children_mut(&mut n.cmd) { number(c, next); } }
    }
    p.programs = programs.into_iter().map(|(n, mut body)| { number(&mut body, &mut p.next_id); Program { name: n.into(), body } }).collect();
    Ok(p)
}

fn cube(n: usize, x: f64, y: f64) -> Item { Item { name: format!("Cube {n}"), pos: [x, y, 15.0], size: [30.0; 3], part: true } }

pub fn first_moves(r: &RobotCfg) -> Made {
    project(r, "First moves", &[("LEFT", [280.0, 80.0, 120.0], 130.0), ("RIGHT", [280.0, -80.0, 120.0], 130.0)], vec![("Main", vec![
        note("Visits two points and returns"), home(), ptp(to("LEFT")),
        node(Cmd::Ptp { to: to("RIGHT"), speed: 50.0, blend: 0.0 }), home(), say("Hello from the arm"),
    ])])
}

pub fn straight_lines(r: &RobotCfg) -> Made {
    project(r, "Straight lines", &[("CORNER", [210.0, -40.0, 80.0], 140.0)], vec![("Main", vec![
        note("A rectangle, 60 x 80 mm"), home(), ptp(to("CORNER")),
        lin(off("CORNER", "60", "0", "0"), 50.0), lin(off("CORNER", "60", "80", "0"), 50.0),
        lin(off("CORNER", "0", "80", "0"), 50.0), lin(to("CORNER"), 50.0), home(),
    ])])
}

pub fn circle(r: &RobotCfg) -> Made {
    project(r, "Circle", &[("CENTRE", [240.0, 0.0, 100.0], 140.0)], vec![("Main", vec![
        note("Two half circles, radius 40 mm"), home(), ptp(off("CENTRE", "-40", "0", "0")),
        circ(off("CENTRE", "0", "40", "0"), off("CENTRE", "40", "0", "0")),
        circ(off("CENTRE", "0", "-40", "0"), off("CENTRE", "-40", "0", "0")), home(),
    ])])
}

pub fn smooth_corners(r: &RobotCfg) -> Made {
    let zigzag = |blend: f64| ["20", "40", "60", "80"].into_iter().enumerate().map(|(i, y)| lin_blend(off("START", if i % 2 == 0 { "50" } else { "0" }, y, "0"), 60.0, blend)).collect::<Vec<_>>();
    let mut b = vec![note("The same zigzag, first with stops, then smooth"), home(), ptp(to("START"))];
    b.extend(zigzag(0.0));
    b.extend([say("Now with blending"), ptp(to("START"))]);
    b.extend(zigzag(100.0));
    b.push(home());
    project(r, "Smooth corners", &[("START", [215.0, -40.0, 90.0], 140.0)], vec![("Main", b)])
}

pub fn gripper_and_wait(r: &RobotCfg) -> Made {
    project(r, "Gripper and wait", &[("SHOW", [280.0, 0.0, 180.0], 112.0)], vec![("Main", vec![
        note("Opens and closes the gripper three times"), home(), ptp(to("SHOW")),
        repeat("3", vec![grip(OPEN), wait("0.5"), grip(CLOSED), wait("0.5")]), grip(45.0), home(),
    ])])
}

pub fn rows_and_columns(r: &RobotCfg) -> Made {
    project(r, "Rows and columns", &[("GRID", [260.0, -40.0, 50.0], 140.0)], vec![("Main", vec![
        note("Dips into a grid of 3 x 3 positions"), home(), set("row", "0"),
        repeat("3", vec![
            set("col", "0"),
            repeat("3", vec![
                ptp(off("GRID", "row * 25", "col * 40", "25")), lin(off("GRID", "row * 25", "col * 40", "0"), 60.0),
                lin(off("GRID", "row * 25", "col * 40", "25"), 80.0), set("col", "col + 1"),
            ]),
            set("row", "row + 1"),
        ]),
        home(),
    ])])
}

pub fn growing_square(r: &RobotCfg) -> Made {
    project(r, "Growing square", &[("CORNER", [205.0, -40.0, 90.0], 140.0)], vec![("Main", vec![
        note("Squares of 20, 40, 60 and 80 mm"), home(), ptp(to("CORNER")), set("size", "20"),
        during("size <= 80", vec![
            lin(off("CORNER", "size", "0", "0"), 60.0), lin(off("CORNER", "size", "size", "0"), 60.0),
            lin(off("CORNER", "0", "size", "0"), 60.0), lin(to("CORNER"), 60.0), set("size", "size + 20"),
        ]),
        home(),
    ])])
}

pub fn patrol(r: &RobotCfg) -> Made {
    project(r, "Patrol", &[("LEFT", [260.0, 120.0, 150.0], 125.0), ("RIGHT", [260.0, -120.0, 150.0], 125.0)], vec![("Main", vec![
        note("Patrols, nods in rounds 2 and 4, ends after round 4"), home(), set("round", "1"), set("done", "false"),
        during("not done and round < 100", vec![
            ptp(to("LEFT")), ptp(to("RIGHT")),
            when("round == 2 or round == 4", vec![lin(off("RIGHT", "0", "0", "-40"), 80.0), lin(to("RIGHT"), 80.0)], vec![]),
            set("done", "round >= 4"), set("round", "round + 1"),
        ]),
        home(),
    ])])
}

pub fn left_or_right(r: &RobotCfg) -> Made {
    let drop = |p: &str| {
        let x = "(n - n % 2) / 2 * 50";
        vec![ptp(off(p, x, "0", "45")), lin(off(p, x, "0", "0"), 40.0), grip(OPEN), lin(off(p, x, "0", "45"), 60.0)]
    };
    let mut p = project(r, "Left or right", &[("PICK", [240.0, -90.0, 20.0], 150.0), ("LEFT", [30.0, 245.0, 21.0], 150.0), ("RIGHT", [30.0, -245.0, 21.0], 150.0)], vec![("Main", vec![
        note("Sorts four cubes by turns to the left and right"), home(), set("n", "0"),
        repeat("4", vec![
            grip(OPEN), ptp(off("PICK", "0", "n * 60", "45")), lin(off("PICK", "0", "n * 60", "0"), 40.0), grip(CLOSED),
            lin(off("PICK", "0", "n * 60", "45"), 60.0), when("n % 2 == 0", drop("LEFT"), drop("RIGHT")), set("n", "n + 1"),
        ]),
        home(),
    ])])?;
    p.items = (0..4).map(|i| cube(i + 1, 240.0, -90.0 + 60.0 * i as f64)).collect();
    Ok(p)
}

pub fn fill_a_tray(r: &RobotCfg) -> Made {
    let mut p = project(r, "Fill a tray", &[("PICK", [250.0, -90.0, 20.0], 145.0), ("TRAY", [-25.0, 250.0, 31.0], 145.0)], vec![
        ("Main", vec![
            note("Moves four cubes into 2 rows of 2"), home(), set("n", "0"),
            repeat("4", vec![call("Pick"), call("Place"), set("n", "n + 1")]), home(), say("Tray is full"),
        ]),
        ("Pick", vec![
            grip(OPEN), ptp(off("PICK", "0", "n * 60", "45")), lin(off("PICK", "0", "n * 60", "0"), 40.0), grip(CLOSED),
            lin(off("PICK", "0", "n * 60", "45"), 60.0),
        ]),
        ("Place", vec![
            set("col", "n % 2"), set("row", "(n - col) / 2"),
            ptp(off("TRAY", "row * 50", "col * 50", "35")), lin(off("TRAY", "row * 50", "col * 50", "0"), 40.0), grip(OPEN),
            lin(off("TRAY", "row * 50", "col * 50", "35"), 60.0),
        ]),
    ])?;
    p.items = (0..4).map(|i| cube(i + 1, 250.0, -90.0 + 60.0 * i as f64)).collect();
    p.items.push(Item { name: "Tray".into(), pos: [0.0, 275.0, 5.0], size: [110.0, 110.0, 10.0], part: false });
    Ok(p)
}

pub fn signals(r: &RobotCfg) -> Made {
    project(r, "Signals", &[("LEFT", [270.0, 100.0, 120.0], 130.0), ("RIGHT", [270.0, -100.0, 120.0], 130.0)], vec![("Main", vec![
        note("in1 starts a move, in2 chooses the side"), home(),
        repeat("3", vec![
            say("Waiting for in1"), wait_for("in1 == 1"), when("in2 == 1", vec![ptp(to("LEFT"))], vec![ptp(to("RIGHT"))]),
            say("Switch in1 off again"), wait_for("in1 == 0"),
        ]),
        home(),
    ])])
}

pub fn stop_and_check(r: &RobotCfg) -> Made {
    project(r, "Stop and check", &[("SHOW", [280.0, 0.0, 160.0], 115.0)], vec![("Main", vec![
        note("Shows the part, then waits for you"), home(), ptp(to("SHOW")), say("Look at the part, then press Continue"), halt(), home(),
    ])])
}

pub fn three_bases(r: &RobotCfg) -> Made {
    let mut p = project(r, "Three bases", &[("CORNER", [215.0, -25.0, 80.0], 140.0)], vec![
        ("Main", vec![
            note("One square, drawn at three places"), home(), call("Square"),
            base("LEFT"), call("Square"), base("RIGHT"), call("Square"), base(""), home(),
        ]),
        ("Square", vec![
            ptp(to("CORNER")), lin(off("CORNER", "50", "0", "0"), 60.0), lin(off("CORNER", "50", "50", "0"), 60.0),
            lin(off("CORNER", "0", "50", "0"), 60.0), lin(to("CORNER"), 60.0),
        ]),
    ])?;
    p.frames = [("LEFT", 50.0), ("RIGHT", -50.0)].map(|(n, rot)| Frame { name: n.into(), pos: [0.0, 0.0, 20.0], rot }).to_vec();
    Ok(p)
}

pub fn draw_a_house(r: &RobotCfg) -> Made {
    let line = |x: &str, y: &str| lin(off("PAPER", x, y, "0"), 40.0);
    let mut p = project(r, "Draw a house", &[("PAPER", [235.0, -25.0, 67.0], 142.0)], vec![("Main", vec![
        note("Draws a house in one line with a 60 mm pen"), home(), tool("PEN"), ptp(off("PAPER", "0", "0", "20")), line("0", "0"),
        line("35", "0"), line("35", "50"), line("0", "50"), line("0", "0"), line("35", "50"), line("55", "25"), line("35", "0"), line("0", "50"),
        lin(off("PAPER", "0", "50", "20"), 60.0), tool(""), home(),
    ])])?;
    p.tools.push(Tool { name: "PEN".into(), length: 60.0 });
    Ok(p)
}

pub fn over_the_wall(r: &RobotCfg) -> Made {
    let mut p = project(r, "Over the wall", &[("A", [280.0, -80.0, 50.0], 135.0), ("B", [280.0, 80.0, 50.0], 135.0)], vec![("Main", vec![
        note("Lifts the gripper over an obstacle"), home(), ptp(off("A", "0", "0", "70")), lin(to("A"), 60.0),
        lin_blend(off("A", "0", "0", "70"), 80.0, 60.0), lin_blend(off("B", "0", "0", "70"), 80.0, 60.0), lin(to("B"), 60.0),
        lin(off("B", "0", "0", "70"), 80.0), home(),
    ])])?;
    p.items.push(Item { name: "Wall".into(), pos: [280.0, 0.0, 35.0], size: [100.0, 10.0, 70.0], part: false });
    Ok(p)
}

pub fn wave_hello(r: &RobotCfg) -> Made {
    let mut p = project(r, "Wave hello", &[], vec![("Main", vec![
        note("Waves with the wrist"), home(), ptp(to("RAISED")),
        repeat("3", vec![node(Cmd::Ptp { to: to("WAVE_A"), speed: 100.0, blend: 50.0 }), node(Cmd::Ptp { to: to("WAVE_B"), speed: 100.0, blend: 50.0 })]),
        home(), say("Hello!"),
    ])])?;
    let poses: [(&str, Joints); 3] = [("RAISED", [90.0, 100.0, 110.0, 90.0, 90.0, 45.0]), ("WAVE_A", [90.0, 100.0, 110.0, 120.0, 60.0, 45.0]), ("WAVE_B", [90.0, 100.0, 110.0, 60.0, 120.0, 45.0])];
    for (n, q) in poses {
        if r.limit_violation(&q).is_some() { return Err(format!("{n} is not reachable with the current robot settings")); }
        p.points.push(Point { name: n.into(), q });
    }
    Ok(p)
}
