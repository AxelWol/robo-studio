use robot_core::calib::*;
use robot_core::demo::DEMOS;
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
fn random_points_demo_visits_20_reachable_points() {
    let mut slow = 0.0f64;
    for seed in 0..60 {
        let p = DEMOS[2].open(&RobotCfg::default(), seed).unwrap();
        assert_eq!(p.points.len(), 21);
        let d = dry_run(&Controller::new(&p), "Main");
        assert!(d.problem.is_none(), "seed {seed}: {:?}", d.problem);
        slow = slow.max(d.seconds);
        let tips: Vec<_> = p.points[1..].iter().map(|t| p.robot.fk(&t.q, 0.0)).collect();
        for (i, a) in tips.iter().enumerate() {
            assert!(a.z >= 40.0 - 1e-6);
            for b in &tips[..i] { assert!((a.x - b.x).hypot(a.y - b.y).hypot(a.z - b.z) >= 40.0 - 1e-6); }
        }
    }
    println!("longest at 1x: {slow:.0} s");
    let points = |seed| DEMOS[2].open(&RobotCfg::default(), seed).unwrap().points;
    assert!(points(1) == points(1) && points(1) != points(2));

    // Run one for real and check that the arm stops at every point in turn.
    let p = DEMOS[2].open(&RobotCfg::default(), 7).unwrap();
    let mut c = Controller::new(&p);
    c.start("Main", false);
    let mut next = 1;
    for _ in 0..40_000 {
        c.tick(0.02, None);
        if next <= 20 && (0..6).all(|i| (c.q[i] - p.points[next].q[i]).abs() < 0.2) { next += 1; }
        if c.state != State::Running { break; }
    }
    assert_eq!((c.state, next), (State::Idle, 21), "{:?}", c.log);
}

#[test]
fn stacking_demo_builds_a_straight_tower_without_touching_anything() {
    let p0 = DEMOS[1].open(&RobotCfg::default(), 0).unwrap();
    for factor in [1.0, 3.0, 5.0, MAX_FACTOR] {
        let mut p = p0.clone();
        p.robot.set_speed_factor(factor);
        let mut c = Controller::new(&p);
        let d = dry_run(&c, "Main");
        assert!(d.problem.is_none(), "{factor}x: {:?}", d.problem);
        println!("stack at {factor}x: {:.0} s", d.seconds);
        c.start("Main", false);
        let mut picked = vec![];
        for _ in 0..100_000 {
            c.tick(p.robot.step(), None);
            let tip = c.pose();
            for (i, a) in c.items.iter().enumerate() {
                // The carried box must not run into another one.
                if let Some((k, _)) = c.held && k != i {
                    let b = &c.items[k];
                    assert!((0..3).any(|j| (a.pos[j] - b.pos[j]).abs() > (a.size[j] + b.size[j]) / 2.0 - 0.01), "{factor}x: {} hits {}", b.name, a.name);
                }
                // Fingertips may be inside a box's outline only when picking or placing it, so straight above or below the lift height.
                let over = (tip.x - a.pos[0]).hypot(tip.y - a.pos[1]);
                let inside = robot_core::world::box_distance([tip.x, tip.y, tip.z], a) < 8.0;
                assert!(!inside || over < 3.0, "{factor}x: gripper brushes {}", a.name);
            }
            if let Some((k, _)) = c.held && picked.last() != Some(&k) { picked.push(k); }
            if c.state != State::Running { break; }
        }
        assert_eq!((c.state, picked), (State::Idle, vec![0, 1, 2, 3]), "{:?}", c.log);
        let mut top = 0.0;
        for b in &c.items {
            assert!((b.pos[2] - b.size[2] / 2.0 - top).abs() < 1e-6, "{b:?}");
            assert!((b.pos[0] - c.items[0].pos[0]).hypot(b.pos[1] - c.items[0].pos[1]) < 2.0, "{b:?}");
            top += b.size[2];
        }
    }
    for i in 0..4 { let t = |n: String| p0.robot.fk(&p0.points.iter().find(|p| p.name == n).unwrap().q, 0.0).pitch; println!("box {} at {:.0} mm, tilt {:.0}", i + 1, p0.items[i].pos[0].hypot(p0.items[i].pos[1]), t(format!("BOX{}", i + 1))); }
}

#[test]
fn demos_keep_the_robot_settings_and_report_impossible_ones() {
    let mut r = RobotCfg { servo_offset: [2.0, -5.0, 0.0, 0.0, 0.0, 0.0], ..Default::default() };
    r.set_speed_factor(5.0);
    for d in &DEMOS {
        let p = d.open(&r, 3).unwrap();
        assert_eq!(p.robot, r, "{}", d.name);
        assert!(dry_run(&Controller::new(&p), "Main").problem.is_none(), "{}", d.name);
        assert!(d.open(&RobotCfg { hi: [91.0; 6], lo: [89.0; 6], ..r.clone() }, 3).is_err(), "{}", d.name);
    }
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

/// Runs a demo to its end. `inputs` may switch signals; it gets the running controller at every step.
fn finish(name: &str, mut inputs: impl FnMut(&mut Controller)) -> Controller {
    let p = DEMOS.iter().find(|d| d.name == name).unwrap().open(&RobotCfg::default(), 0).unwrap();
    let mut c = Controller::new(&p);
    c.start("Main", false);
    for _ in 0..20_000 { c.tick(0.02, None); inputs(&mut c); if matches!(c.state, State::Idle | State::Fault) { break; } }
    assert_eq!(c.state, State::Idle, "{name}: {:?}", c.log);
    c
}

#[test]
fn every_demo_passes_the_check_at_every_speed() {
    let mut bad = vec![];
    for d in &DEMOS {
        for factor in [1.0, 3.0, 5.0, MAX_FACTOR] {
            let mut r = RobotCfg::default();
            r.set_speed_factor(factor);
            let p = match d.open(&r, 5) { Ok(p) => p, Err(e) => { bad.push(format!("{}: {e}", d.name)); break; } };
            let run = dry_run(&Controller::new(&p), "Main");
            if let Some((_, e)) = run.problem { bad.push(format!("{} at {factor}x: {e}", d.name)); break; }
            if factor == 1.0 { println!("{}: {:.0} s", d.name, run.seconds); }
            assert_eq!(Project::load(&p.save()).unwrap().programs, p.programs);
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

#[test]
fn sorting_example_puts_two_cubes_on_each_side() {
    let c = finish("Left or right", |_| {});
    for (i, it) in c.items.iter().enumerate() {
        let want = [30.0 + 50.0 * (i / 2) as f64, if i % 2 == 0 { 245.0 } else { -245.0 }, 15.0];
        assert!((0..3).all(|k| (it.pos[k] - want[k]).abs() < 12.0), "{it:?}");
    }
}

#[test]
fn tray_example_fills_the_tray_in_rows() {
    let c = finish("Fill a tray", |_| {});
    for (i, it) in c.items[..4].iter().enumerate() {
        let want = [-25.0 + 50.0 * (i / 2) as f64, 250.0 + 50.0 * (i % 2) as f64, 25.0];
        assert!((0..3).all(|k| (it.pos[k] - want[k]).abs() < 12.0), "{it:?}");
    }
}

#[test]
fn signal_example_follows_the_inputs() {
    // Nobody has touched an input yet, so the program must wait instead of failing.
    // Each round: in1 on for 10 s, then off for 10 s. in2 is on only in the first round.
    let (mut t, mut side) = (0, vec![]);
    finish("Signals", |c| {
        t += 1;
        if t < 500 { assert_eq!(c.state, State::Running, "{:?}", c.log); assert!(c.pose().y.abs() < 1.0); return; }
        let (round, phase) = ((t - 500) / 1000, (t - 500) % 1000);
        c.vars.insert("in1".into(), (phase < 500) as u8 as f64);
        c.vars.insert("in2".into(), (round == 0) as u8 as f64);
        if phase == 499 { side.push(c.pose().y.round()); }
    });
    assert_eq!(side, [100.0, -100.0, -100.0]);
}

#[test]
fn a_variable_starting_with_in_is_not_an_input() {
    let mut p = project(vec![set("index", "index + 1")]);
    p.vars.insert("index".into(), 0.0);
    let mut c = Controller::new(&p);
    for _ in 0..2 { c.start("Main", false); run(&mut c, 1.0); assert_eq!(c.vars["index"], 1.0); }
}

#[test]
fn wall_example_needs_its_detour() {
    let mut p = DEMOS.iter().find(|d| d.name == "Over the wall").unwrap().open(&RobotCfg::default(), 0).unwrap();
    for n in &mut p.programs[0].body { if matches!(n.cmd, Cmd::Lin { blend, .. } if blend > 0.0) { n.enabled = false; } }
    let d = dry_run(&Controller::new(&p), "Main");
    assert!(d.problem.as_ref().is_some_and(|p| p.1.contains("Wall")), "{:?}", d.problem);
}

/// MANUAL.md shows every example with its points and its listing, exactly as the app has them.
#[test]
fn manual_matches_the_examples() {
    let manual = include_str!("../../../MANUAL.md").replace('\r', "");
    let mut missing = String::new();
    for d in DEMOS.iter().filter(|d| d.group.starts_with("Examples")) {
        let p = d.open(&RobotCfg::default(), 0).unwrap();
        let points: Vec<_> = p.points[1..].iter().map(|t| { let e = p.robot.fk(&t.q, 0.0); format!("`{}` X {:.0}, Y {:.0}, Z {:.0}, tilt {:.0}°", t.name, e.x, e.y + 0.0, e.z, e.pitch).replace("-0,", "0,") }).collect();
        let list = listing(&p);
        let want = format!("Points: {}\n\n```text\n{}```\n", points.join("; "), &list[list.find("DEF ").unwrap()..]);
        if !manual.contains(&want) { missing += &format!("@@{}@@\n{want}", d.name); }
    }
    assert!(missing.is_empty(), "MANUAL.md differs from the app:\n{missing}@@end@@");
}

#[test]
fn examples_open_with_a_narrower_gripper_range() {
    let mut r = RobotCfg::default();
    r.lo[5] = 30.0;
    let p = DEMOS.iter().find(|d| d.name == "First moves").unwrap().open(&r, 0).unwrap();
    assert!(dry_run(&Controller::new(&p), "Main").problem.is_none());
}

/// A demo either says which gripper range it needs, or it runs. Nothing may open and then stop at a gripper limit.
#[test]
fn demos_name_the_gripper_range_they_need() {
    let with = |lo: f64, hi: f64, offset: f64| {
        let mut r = RobotCfg::default();
        (r.lo[5], r.hi[5], r.servo_offset[5]) = (lo, hi, offset);
        r
    };
    for (lo, hi, offset) in [(10.0, 73.0, 0.0), (15.0, 65.0, 0.0), (16.0, 73.0, 0.0), (30.0, 73.0, 0.0), (10.0, 60.0, 0.0), (10.0, 73.0, 8.0), (10.0, 73.0, 9.0), (10.0, 73.0, 30.0), (10.0, 73.0, -30.0), (50.0, 73.0, 0.0), (10.0, 40.0, 0.0)] {
        let r = with(lo, hi, offset);
        let mut opened = 0;
        for d in &DEMOS {
            match d.open(&r, 3) {
                Ok(p) => {
                    opened += 1;
                    assert_eq!(p.robot, r);
                    let run = dry_run(&Controller::new(&p), "Main");
                    assert!(run.problem.is_none(), "{} with {lo} to {hi}, offset {offset}: {:?}", d.name, run.problem);
                }
                Err(e) => assert!(e.starts_with("it needs the gripper "), "{}: {e}", d.name),
            }
        }
        println!("{lo} to {hi}, offset {offset}: {opened} open");
        let all = lo <= 15.0 && hi >= 65.0 && (0.0..=8.0).contains(&offset);
        assert_eq!(opened == DEMOS.len(), all);
        assert_eq!(opened == 0, lo > 45.0 || hi < 45.0 || offset > 28.0);
    }
    let error = |name: &str, r: RobotCfg| DEMOS.iter().find(|d| d.name == name).unwrap().open(&r, 0).unwrap_err();
    assert_eq!(error("Gripper and wait", with(30.0, 73.0, 0.0)), "it needs the gripper from 15° to 65°, but Setup allows 30° to 73°");
    assert_eq!(error("First moves", with(10.0, 73.0, 30.0)), "it needs the gripper at 45°, but Setup allows 10° to 43°");
    assert_eq!(error("First moves", with(50.0, 73.0, 30.0)), "it needs the gripper at 45°, but the gripper limits and offset in Setup leave no usable angle");
}

/// The steps under "Draw a house" in MANUAL.md: clearance 5 mm, PAPER 10 mm lower.
#[test]
fn house_can_be_drawn_on_a_10_mm_board() {
    let mut p = DEMOS.iter().find(|d| d.name == "Draw a house").unwrap().open(&RobotCfg::default(), 0).unwrap();
    let q = p.points[1].q;
    let mut pose = p.robot.fk(&q, 0.0);
    pose.z -= 10.0;
    p.points[1].q = p.robot.ik(&pose, 0.0, &q).unwrap();
    assert!((p.robot.fk(&p.points[1].q, 60.0).z - 10.0).abs() < 1.0);
    assert!(dry_run(&Controller::new(&p), "Main").problem.is_some());
    p.robot.table_clearance = 5.0;
    assert!(dry_run(&Controller::new(&p), "Main").problem.is_none());
}

/// Holds one joint's jog button until the joint stops.
fn hold(c: &mut Controller, i: usize, v: f64) {
    let mut want = [0.0; 6];
    want[i] = v;
    for _ in 0..3000 { c.tick(0.02, Some(Jog::Joint(want))); }
    for _ in 0..50 { c.tick(0.02, None); }
}

#[test]
fn calibration_can_reach_every_angle_the_firmware_allows() {
    for (offset, reversed) in [(0.0, false), (5.0, false), (-5.0, true)] {
        let mut p = Project::empty();
        p.robot = RobotCfg { servo_offset: [offset; 6], servo_reversed: [reversed; 6], lo: [60.0, 60.0, 60.0, 60.0, 60.0, 40.0], hi: [120.0, 120.0, 120.0, 120.0, 120.0, 50.0], ..Default::default() };
        p.robot = search_range(&p.robot);
        for i in 0..6 {
            let mut ends = [-8.0, 8.0].map(|v| {
                let mut c = Controller::new(&p);
                hold(&mut c, i, v);
                assert!(!c.log.iter().any(|l| l.1.contains("blocked")), "{}: {:?}", NAMES[i], c.log);
                p.robot.to_servo(&c.q)[i]
            });
            ends.sort_by(f64::total_cmp);
            assert!((ends[0] - SERVO_LO[i]).abs() < AT_END / 2.0 && (ends[1] - SERVO_HI[i]).abs() < AT_END / 2.0, "{} {ends:?}", NAMES[i]);
        }
    }
}

#[test]
fn calibration_turns_marks_into_offsets_and_limits() {
    let mut m = Marks::default();
    let old = RobotCfg::default();
    assert!(m.is_empty() && m.result(&old).unwrap() == old);
    m.straight[1] = Some(95.04);
    m.low[1] = Some(20.0);
    m.high[1] = Some(165.0); // the firmware's end: no margin
    m.low[5] = Some(14.0);
    m.high[5] = Some(68.0);
    let r = m.result(&old).unwrap();
    assert_eq!((r.servo_offset[1], r.lo[1], r.hi[1]), (5.0, 17.0, 160.0));
    assert_eq!((r.servo_offset[5], r.lo[5], r.hi[5]), (0.0, 16.0, 66.0));
    assert_eq!((r.lo[2], r.hi[2], r.links, r.vmax), (0.0, 180.0, old.links, old.vmax));
    // The marked places themselves are now out of bounds, on the real servo, by the margin.
    let s = (r.to_servo(&r.lo), r.to_servo(&r.hi));
    assert!(s.0[1] >= 22.0 && s.0[5] >= 16.0 && s.1[5] <= 66.0);

    // Calibrating only the offset again leaves the ends where they really are.
    let again = Marks { straight: [None, Some(92.0), None, None, None, None], ..Default::default() }.result(&r).unwrap();
    assert!((again.to_servo(&again.lo)[1] - r.to_servo(&r.lo)[1]).abs() < 1e-9);
    assert!((again.to_servo(&again.hi)[1] - r.to_servo(&r.hi)[1]).abs() < 1e-9);

    // A reversed servo: the joint's low end is the servo's high end.
    let rev = RobotCfg { servo_reversed: [true; 6], ..Default::default() };
    let r = Marks { straight: [Some(87.0), None, None, None, None, None], low: [Some(170.0), None, None, None, None, None], high: [Some(10.0), None, None, None, None, None] }.result(&rev).unwrap();
    assert_eq!((r.servo_offset[0], r.lo[0], r.hi[0]), (-3.0, 9.0, 165.0));

    let fails = |m: Marks, part: &str| { let e = m.result(&old).unwrap_err(); assert!(e.contains(part), "{e}"); };
    fails(Marks { straight: [Some(125.0), None, None, None, None, None], ..Default::default() }, "at most 30°");
    fails(Marks { low: [None, None, Some(100.0), None, None, None], ..Default::default() }, "must contain 90°");
    fails(Marks { high: [None, None, None, None, None, Some(40.0)], ..Default::default() }, "must contain 45°");
}

#[test]
fn calibration_files_round_trip_and_reject_nonsense() {
    let mut m = Marks::default();
    m.straight[1] = Some(95.0);
    m.low[1] = Some(30.0);
    let r = m.result(&RobotCfg::default()).unwrap();
    let c = Calibration::of(&r);
    let text = c.save();
    assert!(Calibration::is_file(&text) && !Calibration::is_file(&Project::demo().save()) && !Calibration::is_file("no"));
    assert_eq!(Calibration::load(&text).unwrap(), c);
    assert!(Project::load(&text).is_err());
    for (from, to) in [("braccio-calibration", "other"), ("\"version\": 1", "\"version\": 2"), ("5.0", "50.0"), ("5.0", "null"), ("180.0", "999.0")] {
        assert!(text.contains(from));
        assert!(Calibration::load(&text.replace(from, to)).is_err(), "{from} -> {to}");
    }

    // The arm's calibration follows into other projects, but an uncalibrated app keeps the project's own.
    let mut p = Project::empty();
    assert!(c.carry_over(&mut p.robot) && Calibration::of(&p.robot) == c && !c.carry_over(&mut p.robot));
    assert!(!Calibration::default().carry_over(&mut p.robot) && p.robot.servo_offset == c.servo_offset && p.robot.borrowed);
    assert_eq!(Project::load(&p.save()).unwrap().robot, p.robot);
}

#[test]
fn a_joint_outside_its_range_can_only_move_back_in() {
    let mut p = Project::empty();
    p.robot.lo[4] = 60.0;
    let mut c = Controller::new(&p);
    c.q[4] = 50.0;
    hold(&mut c, 4, -8.0);
    assert_eq!(c.q[4], 50.0);
    hold(&mut c, 4, 8.0);
    assert!(c.q[4] > 100.0);
    hold(&mut c, 4, -8.0);
    assert!((c.q[4] - 60.0).abs() < 0.3, "{}", c.q[4]);
}

/// Goes through every step like a person would, on an arm whose servos are all fitted 4° off.
#[test]
fn calibration_steps_cover_all_six_joints() {
    for reversed in [false, true] {
        let mut p = Project::empty();
        p.robot.servo_reversed = [reversed, reversed, reversed, reversed, reversed, false];
        p.robot = search_range(&p.robot);
        let mut m = Marks::default();
        let mut c = Controller::new(&p);
        for step in STEPS {
            c.go_to(&m.upright(&p.robot), 80.0);
            for _ in 0..3000 { c.tick(0.02, None); if c.state == State::Idle { break; } }
            assert_eq!(c.state, State::Idle, "{step:?} {:?}", c.log);
            match step.1 {
                Kind::Straight => c.q[step.0] += 4.0,
                Kind::Lowest => { assert!(m.mark(step, &p.robot, &c.q).unwrap_err().contains("Hold −")); hold(&mut c, step.0, -8.0); }
                Kind::Highest => { assert!(m.mark(step, &p.robot, &c.q).unwrap_err().contains("Hold +")); hold(&mut c, step.0, 8.0); }
            }
            assert_eq!(m.get(step), None);
            m.mark(step, &p.robot, &c.q).unwrap();
            assert!(m.get(step).is_some());
        }
        let mut old = RobotCfg { servo_reversed: p.robot.servo_reversed, ..Default::default() };
        let r = m.result(&old).unwrap();
        for i in 0..6 {
            let want = if i == 5 { 0.0 } else if reversed { -4.0 } else { 4.0 };
            assert!((r.servo_offset[i] - want).abs() < 0.11 && r.excess(&HOME, i) < -20.0, "{} {r:?}", NAMES[i]);
        }
        // Upright is the same place for the servos before and after saving.
        let (a, b) = (old.to_servo(&m.upright(&old)), r.to_servo(&HOME));
        assert!((0..6).all(|i| (a[i] - b[i]).abs() < 0.11));
        old.servo_offset[0] = 3.0;
        assert_eq!(Marks::default().upright(&old), HOME);
    }
    let r = RobotCfg::default();
    assert!(Marks::default().mark((0, Kind::Straight), &r, &[125.0, 90.0, 90.0, 90.0, 90.0, 45.0]).unwrap_err().contains("at most 30°"));
}

#[test]
fn saving_at_a_marked_end_still_allows_moving_upright() {
    for i in 0..6 {
        for side in [-1.0, 1.0] {
            let mut p = Project::empty();
            let mut c = Controller::new(&p);
            let mut m = Marks::default();
            c.q[i] += side * 20.0;
            m.mark((i, if side < 0.0 { Kind::Lowest } else { Kind::Highest }), &p.robot, &c.q).unwrap();
            p.robot = m.result(&p.robot).unwrap();
            assert!(p.robot.excess(&c.q, i) > 1.0);
            c.sync(&p);
            c.go_to(&HOME, 80.0);
            for _ in 0..3000 { c.tick(0.02, None); if c.state == State::Idle { break; } }
            assert!((c.q[i] - HOME[i]).abs() < 0.01, "{} {side} {:?}", NAMES[i], c.log);
        }
    }
}

/// Moving upright promises 15°/s at most, also for joints with very different accelerations.
#[test]
fn ptp_speed_holds_for_every_joint() {
    let mut r = RobotCfg { vmax: [144.0; 6], ..Default::default() };
    r.acc[3] = 5.0;
    r.acc[4] = 480.0;
    let t = robot_core::plan::ptp(&r, &[90.0, 90.0, 90.0, 20.0, 0.0, 45.0], &HOME, 1500.0 / 144.0).unwrap();
    let top = t.pts.windows(2).flat_map(|w| (0..6).map(move |i| (w[1][i] - w[0][i]).abs())).fold(0.0, f64::max) / t.dt;
    assert!(top < 15.01 && top > 14.0, "{top}");
}

/// Without the new straight positions, the model would put the fingertips below the table here.
#[test]
fn calibration_checks_collisions_with_the_marked_straight_positions() {
    let r = RobotCfg::default();
    let m = Marks { straight: [None, Some(120.0), Some(120.0), Some(120.0), None, None], ..Default::default() };
    let servo = [90.0, 120.0, 120.0, 120.0, 90.0, 45.0];
    let reach = |r: &RobotCfg| {
        let mut p = Project::empty();
        p.robot = search_range(r);
        let mut c = Controller::new(&p);
        c.q = r.from_servo(&servo);
        hold(&mut c, 1, 8.0);
        r.to_servo(&c.q)[1]
    };
    assert!(reach(&r) < 160.0);
    assert!((reach(&m.frame(&r)) - 165.0).abs() < AT_END);
    // The frame already has the offsets that saving gives.
    assert_eq!(m.frame(&r).servo_offset, m.result(&r).unwrap().servo_offset);
}

#[test]
fn a_calibration_equal_to_the_standard_values_still_counts() {
    let mut m = Marks::default();
    m.straight[0] = Some(90.0);
    let r = m.result(&RobotCfg::default()).unwrap();
    assert_eq!(RobotCfg { calibrated: false, ..r.clone() }, RobotCfg::default());
    let mut other = RobotCfg { servo_offset: [5.0; 6], ..Default::default() };
    for c in [Calibration::of(&r), Calibration::load(&Calibration::of(&r).save()).unwrap()] {
        let mut o = other.clone();
        assert!(c.carry_over(&mut o));
        assert_eq!(o, r);
    }
    assert!(!Calibration::default().carry_over(&mut other) && other.servo_offset == [5.0; 6]);
    // It survives the project file. Files from before this setting still open.
    let mut p = Project::empty();
    p.robot = r;
    let text = p.save();
    assert!(Project::load(&text).unwrap().robot.calibrated);
    let mut v: serde_json::Value = serde_json::from_str(&text).unwrap();
    v["robot"].as_object_mut().unwrap().remove("calibrated").unwrap();
    assert!(!Project::load(&v.to_string()).unwrap().robot.calibrated);
}

#[test]
fn only_the_very_end_of_the_firmware_range_needs_no_margin() {
    let r = RobotCfg::default();
    let lo = |s: f64| Marks { low: [None, Some(s), None, None, None, None], ..Default::default() }.result(&r).unwrap().lo[1];
    assert_eq!((lo(15.0), lo(15.4)), (15.0, 18.0));
}

/// Marking only Straight must not cost any range, and the shifted limits must survive every file.
#[test]
fn skipped_ends_stay_where_they_really_are() {
    for (reversed, straight) in [(false, 95.0), (false, 85.0), (true, 95.0), (true, 85.0)] {
        let old = RobotCfg { servo_reversed: [reversed; 6], ..Default::default() };
        let r = Marks { straight: [None, Some(straight), None, None, None, None], ..Default::default() }.result(&old).unwrap();
        let ends = |r: &RobotCfg| { let mut e = [r.to_servo(&r.lo)[1], r.to_servo(&r.hi)[1]]; e.sort_by(f64::total_cmp); e };
        assert!((ends(&r)[0] - 15.0).abs() < 1e-9 && (ends(&r)[1] - 165.0).abs() < 1e-9, "{reversed} {straight} {r:?}");
        let mut p = Project::empty();
        p.robot = r.clone();
        assert_eq!(Project::load(&p.save()).unwrap().robot, r);
        assert_eq!(Calibration::load(&Calibration::of(&r).save()).unwrap(), Calibration::of(&r));
    }
}

/// With a shifted gripper the firmware's range may end less than 10° from the start.
#[test]
fn an_end_of_the_firmware_range_close_to_the_start_can_be_marked() {
    for (offset, step, end) in [(20.0, (5, Kind::Highest), 53.0), (-30.0, (5, Kind::Lowest), 40.0)] {
        let r = RobotCfg { servo_offset: [0.0, 0.0, 0.0, 0.0, 0.0, offset], ..Default::default() };
        let mut q = HOME;
        q[5] = (HOME[5] + end) / 2.0;
        assert!(Marks::default().mark(step, &r, &q).is_err());
        q[5] = end;
        let mut m = Marks::default();
        m.mark(step, &r, &q).unwrap();
        m.result(&r).unwrap();
    }
}

/// An arm that already touches an obstacle may leave it, but not move further into it or into another one.
#[test]
fn a_touching_arm_can_only_move_out() {
    let start = [90.0, 150.0, 90.0, 90.0, 90.0, 45.0];
    let mut p = Project::empty();
    let tip = p.robot.fk(&start, 0.0);
    let wall = |name: &str, y: f64| Item { name: name.into(), pos: [tip.x, tip.y + y, tip.z], size: [60.0; 3], part: false };
    let turn = |p: &Project, v: f64| { let mut c = Controller::new(p); c.q = start; hold(&mut c, 0, v); (c.q[0] - 90.0, c.log.iter().map(|l| l.1.clone()).collect::<String>()) };
    p.items = vec![wall("Left", 35.0)];
    assert!(robot_core::world::collision(&p.robot, &start, 0.0, &p.items).is_some());
    let (out, back) = (turn(&p, -8.0), turn(&p, 8.0));
    let (away, into) = if out.0.abs() > back.0.abs() { (out, back) } else { (back, out) };
    assert!(away.0.abs() > 45.0 && into.0.abs() < 0.01 && into.1.contains("Left"), "{away:?} {into:?}");
    // The other side is blocked too, although the arm still touches the first obstacle there.
    p.items.push(wall("Right", -45.0));
    for v in [-8.0, 8.0] { let r = turn(&p, v); assert!(r.0.abs() < 3.0 && r.1.contains("Jog blocked"), "{r:?}"); }
}

#[test]
fn projects_with_absurd_servo_offsets_are_refused() {
    for (offset, ok) in [(30.0, true), (-30.0, true), (31.0, false), (1e9, false)] {
        let mut p = Project::empty();
        p.robot.servo_offset[2] = offset;
        assert_eq!(Project::load(&p.save()).is_ok(), ok, "{offset}");
    }
}

/// The deepest contact stays the same here, while the fingertips turn into the obstacle.
#[test]
fn a_new_contact_elsewhere_on_a_touching_part_counts() {
    let mut p = Project::empty();
    p.items = vec![Item { name: "Post".into(), pos: [50.0, 0.0, 450.0], size: [60.0, 60.0, 300.0], part: false }];
    let ends = [-8.0, 8.0].map(|v| { let mut c = Controller::new(&p); hold(&mut c, 3, v); c.q[3] - 90.0 });
    let toward = if p.robot.fk(&[90.0, 90.0, 90.0, 100.0, 90.0, 45.0], 0.0).x > 0.0 { ends[1] } else { ends[0] };
    assert!(toward.abs() < 3.0, "{ends:?}");
    assert!(ends.iter().any(|e| e.abs() > 45.0), "{ends:?}");
}

#[test]
fn the_log_names_the_obstacle_that_blocks_now() {
    let mut p = Project::empty();
    let start = [90.0, 150.0, 90.0, 90.0, 90.0, 45.0];
    let tip = p.robot.fk(&start, 0.0);
    p.items = [("Left", 35.0), ("Right", -45.0)].map(|(n, y)| Item { name: n.into(), pos: [tip.x, tip.y + y, tip.z], size: [60.0; 3], part: false }).to_vec();
    let mut c = Controller::new(&p);
    c.q = start;
    for (v, name) in [(8.0, "Left"), (-8.0, "Right")] {
        c.log.clear();
        hold(&mut c, 0, v);
        assert!(c.log.iter().any(|l| l.1.contains(name)), "{name} {:?} {:?}", c.q, c.log);
    }
}

#[test]
fn moving_back_into_one_limit_does_not_cross_another() {
    let mut p = Project::empty();
    p.robot.servo_offset[4] = 30.0;
    (p.robot.lo[4], p.robot.hi[4]) = (160.0, 180.0);
    let mut c = Controller::new(&p);
    c.q[4] = 140.0;
    hold(&mut c, 4, 8.0);
    let servo = p.robot.to_servo(&c.q)[4];
    assert!(servo > 179.0 && servo <= 180.001, "{servo}");
}

/// A calibration that came with a project is not this arm's, also after a restart.
#[test]
fn a_projects_calibration_is_not_taken_for_this_arms() {
    use robot_core::calib::Calibration;
    let with = |o: f64| { let mut p = Project::empty(); p.robot.servo_offset[1] = o; p };
    let open = |now: &Project, mut p: Project| { let changed = Calibration::of(&now.robot).carry_over(&mut p.robot); (Project::load(&p.save()).unwrap(), changed) };
    let (a, changed) = open(&Project::empty(), with(7.0));
    assert!(!changed && a.robot.servo_offset[1] == 7.0 && a.robot.borrowed);
    let (b, changed) = open(&a, with(3.0));
    assert!(!changed && b.robot.servo_offset[1] == 3.0);
    let (none, _) = open(&a, Project::empty());
    assert!(none.robot.servo_offset[1] == 0.0 && !none.robot.borrowed);
    // This arm's own calibration still goes along, even into a project that was borrowed elsewhere.
    let (own, changed) = open(&with(5.0), a);
    assert!(changed && own.robot.servo_offset[1] == 5.0 && !own.robot.borrowed);
}