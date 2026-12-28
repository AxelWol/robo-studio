use robot_core::exec::{Controller, Jog, State, dry_run};
use robot_core::expr::{Vars, eval};
use robot_core::kin::*;
use robot_core::plan;
use robot_core::program::*;
use robot_core::world::Item;

fn run(c: &mut Controller, secs: f64) { for _ in 0..(secs / 0.02) as usize { c.tick(0.02, None); if c.state != State::Running { break; } } }
fn project(cmds: Vec<Cmd>) -> Project { let mut p = Project::empty(); p.programs[0].body = cmds.into_iter().map(|c| p.node(c)).collect(); p }
fn set(v: &str, e: &str) -> Cmd { Cmd::Set { var: v.into(), expr: e.into() } }
fn point(p: &mut Project, n: &str, x: f64, y: f64, z: f64) {
    let q = p.robot.ik(&Pose { x, y, z, pitch: 150.0, roll: 0.0 }, 0.0, &[90.0, 60.0, 150.0, 150.0, 90.0, 45.0]).unwrap();
    p.points.push(Point { name: n.into(), q });
}

#[test]
fn upright_height_is_sum_of_links() {
    let p = RobotCfg::default().fk(&HOME, 0.0);
    assert!((p.z - 513.5).abs() < 1e-6 && p.x.abs() < 1e-6 && p.y.abs() < 1e-6);
}

#[test]
fn ik_inverts_fk_over_the_workspace() {
    let c = RobotCfg::default();
    let mut n = 0;
    for b in (5..180).step_by(25) { for s in (20..165).step_by(20) { for e in (5..180).step_by(25) { for w in (5..180).step_by(25) {
        let q = [b as f64, s as f64, e as f64, w as f64, 70.0, 30.0];
        let p = c.fk(&q, 10.0);
        if p.x.hypot(p.y) < 1.0 { continue; }
        let r = c.ik(&p, 10.0, &q).expect("solvable");
        let p2 = c.fk(&r, 10.0);
        assert!((p.x - p2.x).abs() + (p.y - p2.y).abs() + (p.z - p2.z).abs() < 1e-6, "{q:?} {r:?}");
        assert!(wrap(p.pitch - p2.pitch).abs() < 1e-6);
        n += 1;
    }}}}
    assert!(n > 2000);
}

#[test]
fn servo_calibration_round_trips() {
    let mut c = RobotCfg::default();
    c.servo_offset = [3.0, -2.0, 1.0, 0.0, 5.0, 1.0];
    c.servo_reversed = [true, false, true, false, false, true];
    let q = [80.0, 70.0, 100.0, 60.0, 90.0, 40.0];
    for (a, b) in c.from_servo(&c.to_servo(&q)).iter().zip(q) { assert!((a - b).abs() < 1e-9); }
}

#[test]
fn expressions() {
    let v: Vars = [("n".to_string(), 3.0)].into();
    for (s, r) in [("1+2*3", 7.0), ("(1+2)*3", 9.0), ("-n + 5", 2.0), ("n >= 3 and not (n == 4)", 1.0), ("n = 3 or 0", 1.0), ("7 % 4", 3.0), ("10-3-2", 5.0)] {
        assert_eq!(eval(s, &v), Ok(r), "{s}");
    }
    for s in ["", "1+", "foo", "1/0", "2 3", "(1", "1 $ 2"] { assert!(eval(s, &v).is_err(), "{s}"); }
    assert!(eval(&"(".repeat(5000), &v).is_err());
}

#[test]
fn motions_respect_speed_and_end_exactly() {
    let mut p = Project::empty();
    point(&mut p, "A", 240.0, -50.0, 60.0);
    point(&mut p, "B", 190.0, 150.0, 65.0);
    let c = &p.robot;
    let (a, b) = (p.points[1].q, p.points[2].q);
    let via = Pose { x: 250.0, y: 30.0, z: 70.0, pitch: 150.0, roll: 0.0 };
    for t in [plan::ptp(c, &a, &b, 100.0).unwrap(), plan::lin(c, &a, &c.fk(&b, 0.0), 0.0, 250.0).unwrap(), plan::circ(c, &a, &via, &c.fk(&b, 0.0), 0.0, 80.0).unwrap()] {
        let (e, g) = (c.fk(&t.end(), 0.0), c.fk(&b, 0.0));
        assert!((e.x - g.x).abs() + (e.y - g.y).abs() + (e.z - g.z).abs() < 1e-3);
        for w in t.pts.windows(2) { for j in 0..6 { assert!((w[1][j] - w[0][j]).abs() / t.dt <= c.vmax[j] * 1.001); } }
    }
}

#[test]
fn lin_is_straight_and_circ_passes_via() {
    let mut p = Project::empty();
    point(&mut p, "A", 240.0, -50.0, 60.0);
    let c = &p.robot;
    let a = p.points[1].q;
    let t = plan::lin(c, &a, &Pose { x: 240.0, y: 50.0, z: 60.0, pitch: 150.0, roll: 0.0 }, 0.0, 50.0).unwrap();
    for q in &t.pts { let s = c.fk(q, 0.0); assert!((s.x - 240.0).abs() < 1e-6 && (s.z - 60.0).abs() < 1e-6); }
    let via = Pose { x: 252.0, y: 0.0, z: 68.0, pitch: 150.0, roll: 0.0 };
    let t = plan::circ(c, &a, &via, &Pose { x: 240.0, y: 50.0, z: 60.0, pitch: 150.0, roll: 0.0 }, 0.0, 50.0).unwrap();
    let near = t.pts.iter().map(|q| { let s = c.fk(q, 0.0); ((s.x - via.x).powi(2) + (s.y - via.y).powi(2) + (s.z - via.z).powi(2)).sqrt() }).fold(1e9, f64::min);
    assert!(near < 1.0, "{near}");
}

#[test]
fn unreachable_and_degenerate_paths_are_errors() {
    let c = RobotCfg::default();
    let mut p = Project::empty();
    point(&mut p, "A", 240.0, -50.0, 60.0);
    let a = p.points[1].q;
    let far = Pose { x: 600.0, y: 0.0, z: 60.0, pitch: 90.0, roll: 0.0 };
    assert!(plan::lin(&c, &a, &far, 0.0, 50.0).is_err());
    let s = c.fk(&a, 0.0);
    assert!(plan::circ(&c, &a, &s, &s, 0.0, 50.0).is_err());
}

#[test]
fn logic_loops_and_calls() {
    let mut p = project(vec![]);
    p.vars.insert("n".into(), 0.0);
    p.vars.insert("m".into(), 0.0);
    let inc = p.node(set("n", "n + 1"));
    let inner = p.node(Cmd::Repeat { count: "4".into(), body: vec![inc] });
    let outer = p.node(Cmd::Repeat { count: "3".into(), body: vec![inner] });
    let (yes, no) = (p.node(Cmd::Call { program: "Sub".into() }), p.node(set("m", "99")));
    let cond = p.node(Cmd::If { cond: "n == 12".into(), then: vec![yes], other: vec![no] });
    let w = p.node(set("n", "n - 1"));
    let wh = p.node(Cmd::While { cond: "n > 5".into(), body: vec![w] });
    p.programs[0].body = vec![outer, cond, wh];
    let s = p.node(set("m", "7"));
    p.programs.push(Program { name: "Sub".into(), body: vec![s] });
    let mut c = Controller::new(&p);
    c.start("Main", false);
    run(&mut c, 2.0);
    assert_eq!((c.state, c.vars["n"], c.vars["m"]), (State::Idle, 5.0, 7.0));
}

#[test]
fn endless_loop_and_recursion_do_not_hang() {
    let mut p = project(vec![]);
    let w = p.node(Cmd::While { cond: "1".into(), body: vec![] });
    p.programs[0].body = vec![w];
    let mut c = Controller::new(&p);
    c.start("Main", false);
    run(&mut c, 1.0);
    assert_eq!(c.state, State::Running);
    let p = project(vec![Cmd::Call { program: "Main".into() }]);
    let mut c = Controller::new(&p);
    c.start("Main", false);
    run(&mut c, 1.0);
    assert_eq!(c.state, State::Fault);
}

fn demo_at(factor: f64) -> f64 {
    let mut p = Project::demo();
    p.robot.set_speed_factor(factor);
    let mut c = Controller::new(&p);
    let d = dry_run(&c, "Main");
    assert!(d.problem.is_none(), "{:?}", d.problem);
    c.start("Main", false);
    let (mut last, dt) = (c.q, p.robot.step());
    for _ in 0..40_000 {
        c.tick(dt, None);
        // Blended moves overlap, so allow a small margin over one move's limit.
        for i in 0..6 { assert!((c.q[i] - last[i]).abs() / dt < BASE_VMAX * factor * 1.08, "joint {i} too fast"); }
        last = c.q;
        if c.state != State::Running { break; }
    }
    assert_eq!(c.state, State::Idle, "{:?}", c.log);
    for k in 0..2 {
        assert!((c.items[k].pos[1] - 250.0).abs() < 3.0, "{:?}", c.items[k]);
        assert!((c.items[k].pos[2] - 25.0).abs() < 1e-6, "{:?}", c.items[k]);
    }
    assert!((c.last_cycle.unwrap() - d.seconds).abs() < 0.1);
    d.seconds
}

#[test]
fn demo_moves_both_cubes_to_the_tray_at_every_speed() {
    let t: Vec<_> = [1.0, 2.0, 3.0, 5.0, MAX_FACTOR].into_iter().map(demo_at).collect();
    assert!(t.is_sorted_by(|a, b| a > b), "{t:?}");
}

#[test]
fn fast_jog_brakes_before_the_joint_limit() {
    let mut p = Project::empty();
    p.robot.set_speed_factor(MAX_FACTOR);
    let mut c = Controller::new(&p);
    let (mut last, mut v, mut top) = (c.q[4], 0.0, 0.0f64);
    for _ in 0..200 {
        c.tick(0.01, Some(Jog::Joint([0.0, 0.0, 0.0, 0.0, 500.0, 0.0])));
        let now = (c.q[4] - last) / 0.01;
        assert!(v - now < 25.0, "stopped dead from {v:.0} deg/s");
        (last, v, top) = (c.q[4], now, top.max(now));
    }
    assert!(top > 140.0 && c.q[4] > 179.0, "{top} {}", c.q[4]);
}

#[test]
fn speed_factor_respects_each_joints_tested_limit() {
    let mut r = RobotCfg::default();
    r.set_speed_factor(3.0);
    assert_eq!(r.vmax, [54.0; 6]);
    r.set_speed_factor(MAX_FACTOR);
    assert_eq!((r.vmax, r.acc, r.speed_factor()), (TOP_VMAX, TOP_ACC, MAX_FACTOR));
    assert!(TOP_VMAX.iter().all(|v| *v <= FIRMWARE_VMAX));
}

#[test]
fn blending_is_faster_and_reaches_the_same_end() {
    let go = |blend: f64| {
        let mut p = Project::empty();
        point(&mut p, "A", 240.0, -60.0, 60.0);
        point(&mut p, "B", 240.0, 60.0, 60.0);
        point(&mut p, "C", 150.0, 200.0, 70.0);
        p.programs[0].body = ["A", "B", "C"].map(|n| p.node(Cmd::Ptp { to: Target::new(n), speed: 100.0, blend })).to_vec();
        let mut c = Controller::new(&p);
        c.start("Main", false);
        run(&mut c, 120.0);
        assert_eq!(c.state, State::Idle, "{:?}", c.log);
        for i in 0..5 { assert!((c.q[i] - p.points[3].q[i]).abs() < 1e-6); }
        c.last_cycle.unwrap()
    };
    assert!(go(100.0) < go(0.0) - 0.2);
}

#[test]
fn obstacle_stops_program_before_contact() {
    let mut p = Project::empty();
    point(&mut p, "A", 240.0, -80.0, 60.0);
    point(&mut p, "B", 240.0, 80.0, 60.0);
    p.items.push(Item { name: "Post".into(), pos: [240.0, 0.0, 100.0], size: [20.0, 20.0, 200.0], part: false });
    p.programs[0].body = vec![p.node(Cmd::Ptp { to: Target::new("A"), speed: 100.0, blend: 0.0 }), p.node(Cmd::Lin { to: Target::new("B"), speed: 50.0, blend: 0.0 })];
    let mut c = Controller::new(&p);
    assert!(dry_run(&c, "Main").problem.unwrap().1.contains("Post"));
    c.start("Main", false);
    run(&mut c, 120.0);
    assert_eq!(c.state, State::Fault);
    let y = c.pose().y;
    assert!(y < -15.0);
    c.tick(0.02, None);
    assert_eq!(c.pose().y, y);
}

#[test]
fn pause_breakpoint_step_and_abort() {
    let mut p = project(vec![set("a", "1"), set("a", "2"), set("a", "3")]);
    p.programs[0].body[1].breakpoint = true;
    let mut c = Controller::new(&p);
    c.start("Main", false);
    run(&mut c, 1.0);
    assert_eq!((c.state, c.vars["a"]), (State::Paused, 1.0));
    c.start("Main", true);
    run(&mut c, 1.0);
    assert_eq!((c.state, c.vars["a"]), (State::Paused, 2.0));
    c.resume(false);
    run(&mut c, 1.0);
    assert_eq!((c.state, c.vars["a"]), (State::Idle, 3.0));

    let p = Project::demo();
    let mut c = Controller::new(&p);
    c.start("Main", false);
    for _ in 0..250 { c.tick(0.02, None); }
    c.pause();
    for _ in 0..50 { c.tick(0.02, None); }
    let q = c.q;
    for _ in 0..50 { c.tick(0.02, None); }
    assert!(c.q == q && !c.moving());
    c.resume(false);
    for _ in 0..50 { c.tick(0.02, None); }
    assert!(c.q != q);
    c.abort();
    let q = c.q;
    c.tick(0.02, None);
    assert!(c.q == q && c.state == State::Idle);
}

#[test]
fn jog_stops_at_limits_and_table() {
    let p = Project::empty();
    let mut c = Controller::new(&p);
    for _ in 0..1000 { c.tick(0.02, Some(Jog::Joint([18.0, 0.0, 0.0, 0.0, 0.0, 0.0]))); }
    assert!(c.q[0] > 179.0 && c.q[0] <= 180.00001);
    let mut p = Project::empty();
    point(&mut p, "A", 245.0, 0.0, 70.0);
    let mut c = Controller::new(&p);
    c.q = p.points[1].q;
    for _ in 0..500 { c.tick(0.02, Some(Jog::Cart([0.0, 0.0, -30.0, 0.0, 0.0, 0.0]))); }
    let z = c.pose().z;
    assert!((15.0..17.0).contains(&z), "{z}");
    for _ in 0..50 { c.tick(0.02, Some(Jog::Cart([0.0, 0.0, 30.0, 0.0, 0.0, 0.0]))); }
    assert!(c.pose().z > z + 10.0);
}

#[test]
fn project_round_trips_and_rejects_garbage() {
    let p = Project::demo();
    assert_eq!(Project::load(&p.save()).unwrap(), p);
    assert!(Project::load("{}").is_err());
    let mut fast = p.clone();
    fast.robot.vmax = [500.0; 6];
    assert!(Project::load(&fast.save()).unwrap().robot.vmax[0] <= FIRMWARE_VMAX);
    assert!(listing(&p).contains("DEF Main()"));
}
