//! Link to the arm's firmware: packets, retries, and the thread that owns the port.
//! The thread freezes the arm if the app goes quiet, even when the window has stopped responding.
use crate::kin::{Joints, MAX_FACTOR, SERVO_HI, SERVO_LO};
use std::sync::Mutex;
use std::sync::mpsc::{Receiver, RecvTimeoutError};
use std::time::{Duration, Instant};

pub const OFF: u8 = 0;
pub const SOFT: u8 = 1;
pub const FULL: u8 = 2;
/// Freeze and hold; also returns the state.
pub const FREEZE: u8 = 3;
/// The arm is frozen after this long without a new target.
pub const QUIET: Duration = Duration::from_millis(700);
const IDLE: Joints = [90.0, 90.0, 90.0, 90.0, 90.0, 45.0];
/// Baud rates to try: the current firmware's, then that of older versions.
pub const BAUDS: [u32; 2] = [38400, 9600];
/// This many commands in a row without an answer count as a lost connection.
const LOST: u32 = 3;

/// A serial port, or a stand-in for one. `receive` fills the whole buffer or fails after a timeout.
pub trait Wire {
    fn send(&mut self, b: &[u8]) -> Result<(), String>;
    fn receive(&mut self, b: &mut [u8]) -> Result<(), String>;
    fn clear(&mut self);
}

pub enum Msg { Open(String), Close, Set(u8, Joints), Stop }

/// `top`: highest speed factor the firmware allows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reply { pub power: u8, pub top: f64, pub deg: Joints }

pub struct Status {
    pub connected: bool,
    pub busy: bool,
    pub replies: u32,
    pub failures: u32,
    pub last: Instant,
    pub latency_ms: f64,
    pub arm: Reply,
    pub error: String,
}

impl Default for Status {
    fn default() -> Self {
        Self { connected: false, busy: false, replies: 0, failures: 0, last: Instant::now(), latency_ms: 0.0, arm: Reply { power: OFF, top: 1.0, deg: IDLE }, error: String::new() }
    }
}

pub fn packet(power: u8, deg: &Joints) -> [u8; 15] {
    let mut b = [0u8; 15];
    b[0] = 0xA5;
    b[1] = power;
    for i in 0..6 { b[2 + 2 * i..4 + 2 * i].copy_from_slice(&((1088.0 + deg[i] * 3712.0 / 180.0).round() as u16).to_le_bytes()); }
    b[14] = b[..14].iter().fold(0, |a, x| a ^ x);
    b
}

pub fn parse(r: &[u8; 15]) -> Option<Reply> {
    if r[0] != 0x5A || r.iter().fold(0, |a, x| a ^ x) != 0 || r[1] & 15 > FULL { return None; }
    let deg = std::array::from_fn(|i| (u16::from_le_bytes([r[2 + 2 * i], r[3 + 2 * i]]) as f64 - 1088.0) * 180.0 / 3712.0);
    Some(Reply { power: r[1] & 15, top: if r[1] & 0x20 != 0 { MAX_FACTOR } else if r[1] & 0x10 != 0 { 3.0 } else { 1.0 }, deg })
}

pub fn exchange(w: &mut dyn Wire, power: u8, deg: &Joints) -> Result<Reply, String> {
    let mut why = String::new();
    for _ in 0..3 {
        let mut r = [0u8; 15];
        w.clear();
        match w.send(&packet(power, deg)).and_then(|_| w.receive(&mut r)) {
            Ok(()) => match parse(&r) { Some(a) => return Ok(a), None => why = "garbled reply".into() },
            Err(e) => why = e,
        }
        // Zeros flush a half-received packet out of the firmware.
        let _ = w.send(&[0; 15]);
        std::thread::sleep(Duration::from_millis(60));
    }
    Err(format!("No valid reply from the arm ({why})"))
}

fn set(w: &mut dyn Wire, before: u8, power: u8, deg: &Joints) -> Result<Reply, String> {
    if power > FULL || (0..6).any(|i| !(deg[i] >= SERVO_LO[i] - 0.5 && deg[i] <= SERVO_HI[i] + 0.5)) { return Err("A joint is outside its limits".into()); }
    if power == FULL && before == OFF { return Err("Servo power is off".into()); }
    if power == SOFT && before == OFF {
        // Tell the firmware where the arm stands first. Otherwise the servos would start at its last pose and swing over.
        exchange(w, OFF, deg)?;
        std::thread::sleep(Duration::from_millis(60));
    }
    exchange(w, power, deg)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum OffStep { Wait(f64), Send, Done, Failed }

/// Switching servo power off: seconds since the user asked for it, and the power the arm last reported.
/// The wait leaves time to take the arm in both hands.
pub fn power_off_step(elapsed: f64, power: u8) -> OffStep {
    const WAIT: f64 = 3.0;
    if power == OFF { OffStep::Done } else if elapsed < WAIT { OffStep::Wait(WAIT - elapsed) } else if elapsed < WAIT + 3.0 { OffStep::Send } else { OffStep::Failed }
}

/// Runs until the sender is dropped. `open` opens the named port without resetting the board.
pub fn worker(rx: Receiver<Msg>, status: &Mutex<Status>, open: impl Fn(&str, u32) -> Result<Box<dyn Wire>, String>) {
    let lock = || status.lock().unwrap_or_else(|e| e.into_inner());
    let mut port: Option<Box<dyn Wire>> = None;
    let (mut moving, mut last_set, mut power, mut silent) = (false, Instant::now(), OFF, 0);
    loop {
        let msg = match rx.recv_timeout(Duration::from_millis(50)) {
            Ok(m) => Some(m),
            Err(RecvTimeoutError::Timeout) => None,
            Err(RecvTimeoutError::Disconnected) => { if let Some(p) = &mut port && moving { let _ = exchange(p.as_mut(), FREEZE, &IDLE); } return; }
        };
        if moving && last_set.elapsed() > QUIET {
            moving = false;
            if let Some(p) = &mut port { let _ = exchange(p.as_mut(), FREEZE, &IDLE); }
        }
        let Some(msg) = msg else { continue };
        let t = Instant::now();
        let is_set = matches!(msg, Msg::Set(..));
        let mut refused = false;
        let none = || "The arm is not connected".to_string();
        let result = match msg {
            Msg::Open(name) => {
                port = None;
                (moving, power, silent) = (false, OFF, 0);
                let mut out = Err(String::new());
                for baud in BAUDS {
                    let mut p = match open(&name, baud) { Ok(p) => p, Err(e) => { out = Err(e); break; } };
                    match exchange(p.as_mut(), FREEZE, &IDLE) { Ok(r) => { port = Some(p); out = Ok(Some(r)); break; } Err(e) => out = Err(e) }
                }
                out
            }
            Msg::Close => {
                if let Some(mut p) = port.take() { let _ = exchange(p.as_mut(), FREEZE, &IDLE); }
                (moving, power) = (false, OFF);
                Ok(None)
            }
            Msg::Stop => { moving = false; port.as_mut().ok_or_else(none).and_then(|p| exchange(p.as_mut(), FREEZE, &IDLE)).map(Some) }
            Msg::Set(pw, deg) => port.as_mut().ok_or_else(none).and_then(|p| set(p.as_mut(), power, pw, &deg)).map(|r| { moving = pw == FULL; last_set = Instant::now(); Some(r) })
                .inspect_err(|e| refused = !e.starts_with("No valid")),
        };
        match &result {
            Ok(Some(r)) => { power = r.power; silent = 0; }
            Err(_) if !refused => silent += 1,
            _ => {}
        }
        if silent >= LOST && port.take().is_some() { (moving, power) = (false, OFF); }
        let mut s = lock();
        if is_set { s.busy = false; }
        s.connected = port.is_some();
        match result {
            Ok(r) => {
                s.failures = 0;
                s.last = Instant::now();
                s.latency_ms = t.elapsed().as_secs_f64() * 1000.0;
                if let Some(r) = r { s.replies += 1; s.arm = r; }
            }
            Err(e) => { s.failures += 1; s.error = e; }
        }
    }
}
