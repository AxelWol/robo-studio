//! The arm link against a stand-in that behaves like the firmware.
use robot_core::kin::Joints;
use robot_core::link::*;
use std::collections::VecDeque;
use std::sync::mpsc::{Sender, channel};
use std::sync::{Arc, Mutex};
use std::time::Duration;

#[derive(Default)]
struct Fake { power: u8, target: Vec<u8>, seen: Vec<u8>, garble: u32, unplugged: bool, out: VecDeque<u8> }
struct Port(Arc<Mutex<Fake>>);

impl Wire for Port {
    fn send(&mut self, b: &[u8]) -> Result<(), String> {
        let mut f = self.0.lock().unwrap();
        if f.unplugged { return Err("device gone".into()); }
        if b[0] != 0xA5 { return Ok(()); }
        assert_eq!(b.iter().fold(0, |a, x| a ^ x), 0);
        f.seen.push(b[1]);
        if b[1] <= FULL && !(b[1] == FULL && f.power == OFF) { f.power = b[1]; f.target = b[2..14].to_vec(); }
        let mut r = vec![0x5A, f.power | 0x10];
        r.extend(f.target.clone());
        r.push(r.iter().fold(0, |a, x| a ^ x));
        if f.garble > 0 { f.garble -= 1; r[5] ^= 0x40; }
        f.out.extend(r);
        Ok(())
    }
    fn receive(&mut self, b: &mut [u8]) -> Result<(), String> {
        let mut f = self.0.lock().unwrap();
        if f.unplugged || f.out.len() < b.len() { return Err("timeout".into()); }
        for x in b { *x = f.out.pop_front().unwrap(); }
        Ok(())
    }
    fn clear(&mut self) { self.0.lock().unwrap().out.clear(); }
}

const POSE: Joints = [90.0, 80.0, 90.0, 90.0, 90.0, 45.0];

fn rig() -> (Arc<Mutex<Fake>>, Sender<Msg>, Arc<Mutex<Status>>) {
    let fake = Arc::new(Mutex::new(Fake { target: packet(0, &POSE)[2..14].to_vec(), ..Default::default() }));
    let status = Arc::new(Mutex::new(Status::default()));
    let (tx, rx) = channel();
    let (f, s) = (fake.clone(), status.clone());
    std::thread::spawn(move || worker(rx, &s, |n| if n == "COM11" { Ok(Box::new(Port(f.clone()))) } else { Err(format!("no {n}")) }));
    tx.send(Msg::Open("COM11".into())).unwrap();
    pause(60);
    assert!(status.lock().unwrap().connected);
    (fake, tx, status)
}
fn pause(ms: u64) { std::thread::sleep(Duration::from_millis(ms)); }

#[test]
fn packets_match_the_firmware() {
    let b = packet(2, &[0.0, 90.0, 180.0, 90.0, 90.0, 45.0]);
    assert_eq!(b[..8], [0xA5, 2, 0x40, 0x04, 0x80, 0x0B, 0xC0, 0x12]);
    let mut r = b;
    r[0] = 0x5A;
    r[1] = 0x12;
    r[14] = r[..14].iter().fold(0, |a, x| a ^ x);
    let p = parse(&r).unwrap();
    assert!(p.fast && p.power == 2 && (p.deg[1] - 90.0).abs() < 0.03);
    r[4] ^= 1;
    assert_eq!(parse(&r), None);
}

#[test]
fn power_on_tells_the_pose_first_and_full_power_needs_a_soft_start() {
    let (f, tx, s) = rig();
    tx.send(Msg::Set(FULL, POSE)).unwrap();
    pause(40);
    assert_eq!(f.lock().unwrap().seen, [FREEZE], "nothing may reach the arm");
    assert!(s.lock().unwrap().error.contains("power is off"));
    tx.send(Msg::Set(SOFT, POSE)).unwrap();
    tx.send(Msg::Set(FULL, POSE)).unwrap();
    pause(150);
    assert_eq!(f.lock().unwrap().seen, [FREEZE, OFF, SOFT, FULL]);
    assert_eq!(s.lock().unwrap().arm.power, FULL);
}

#[test]
fn quiet_app_freezes_the_arm_once() {
    let (f, tx, _s) = rig();
    tx.send(Msg::Set(SOFT, POSE)).unwrap();
    tx.send(Msg::Set(FULL, POSE)).unwrap();
    pause(500);
    assert_eq!(f.lock().unwrap().seen.last(), Some(&FULL));
    pause(700);
    assert_eq!(f.lock().unwrap().seen, [FREEZE, OFF, SOFT, FULL, FREEZE]);
}

#[test]
fn closing_the_app_freezes_a_moving_arm() {
    let (f, tx, _s) = rig();
    tx.send(Msg::Set(SOFT, POSE)).unwrap();
    tx.send(Msg::Set(FULL, POSE)).unwrap();
    drop(tx);
    pause(250);
    assert_eq!(f.lock().unwrap().seen.last(), Some(&FREEZE));
}

#[test]
fn impossible_targets_never_reach_the_arm() {
    let (f, tx, s) = rig();
    for bad in [[90.0, 5.0, 90.0, 90.0, 90.0, 45.0], [f64::NAN; 6], [90.0, 90.0, 200.0, 90.0, 90.0, 45.0]] { tx.send(Msg::Set(SOFT, bad)).unwrap(); }
    pause(80);
    assert_eq!(f.lock().unwrap().seen, [FREEZE]);
    let s = s.lock().unwrap();
    assert!(s.connected && s.error.contains("limits"), "a refused target is not a lost connection");
}

#[test]
fn retries_garbled_replies_and_notices_an_unplugged_cable() {
    let (f, tx, s) = rig();
    f.lock().unwrap().garble = 2;
    tx.send(Msg::Stop).unwrap();
    pause(250);
    assert_eq!(s.lock().unwrap().failures, 0);
    f.lock().unwrap().unplugged = true;
    for _ in 0..3 { tx.send(Msg::Stop).unwrap(); }
    pause(800);
    assert!(!s.lock().unwrap().connected);
    f.lock().unwrap().unplugged = false;
    tx.send(Msg::Open("COM11".into())).unwrap();
    pause(60);
    assert!(s.lock().unwrap().connected, "reconnects");
}

#[test]
fn controller_layout() {
    let g = robot_core::pad::from_xinput(0x1000 | 0x0100 | 0x0008, [255, 0], [32767, 32767, -32768, 0]);
    assert_eq!((g[0], g[1], g[2], g[5], g[16]), (1.0, 1.0, 0.0, 1.0, 1.0));
    assert_eq!((g[7], g[8]), (1.0, 0.0));
    assert_eq!(g[18..20], [1.0, -1.0]);
    assert_eq!(g[20], -1.0);
}
