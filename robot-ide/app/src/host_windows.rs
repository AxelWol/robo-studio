//! Windows version of the host functions: USB link to the arm, Xbox controller, files.
//! The link runs in its own thread, so it can freeze the arm even if the window stops responding.
use robot_core::kin::{SERVO_HI, SERVO_LO};
use serialport::SerialPort;
use std::path::PathBuf;
use std::sync::mpsc::{Receiver, RecvTimeoutError, Sender, channel};
use std::sync::{LazyLock, Mutex, MutexGuard};
use std::time::{Duration, Instant};

enum Msg { Open(String), Close, Set(u8, [f64; 6]), Stop }

struct Shared {
    tx: Sender<Msg>, connected: bool, busy: bool, replies: u32, failures: u32, last: Instant, latency: f64, power: u8, deg: [f64; 6],
    error: String, file: Option<String>,
}

static SHARED: LazyLock<Mutex<Shared>> = LazyLock::new(|| {
    let (tx, rx) = channel();
    std::thread::spawn(move || worker(rx));
    Mutex::new(Shared {
        tx, connected: false, busy: false, replies: 0, failures: 0, last: Instant::now(), latency: 0.0, power: 0, deg: [0.0; 6], error: String::new(), file: None,
    })
});

fn shared() -> MutexGuard<'static, Shared> { SHARED.lock().unwrap_or_else(|e| e.into_inner()) }

const IDLE: [f64; 6] = [90.0, 90.0, 90.0, 90.0, 90.0, 45.0];
/// Freeze and hold; also returns the state.
const FREEZE: u8 = 3;

fn packet(power: u8, deg: &[f64; 6]) -> [u8; 15] {
    let mut b = [0u8; 15];
    b[0] = 0xA5;
    b[1] = power;
    for i in 0..6 {
        let t = (1088.0 + deg[i] * 3712.0 / 180.0).round() as u16;
        b[2 + 2 * i..4 + 2 * i].copy_from_slice(&t.to_le_bytes());
    }
    b[14] = b[..14].iter().fold(0, |a, x| a ^ x);
    b
}

fn exchange(p: &mut dyn SerialPort, power: u8, deg: &[f64; 6]) -> Result<(u8, [f64; 6]), String> {
    let mut why = String::new();
    for _ in 0..3 {
        let mut r = [0u8; 15];
        let _ = p.clear(serialport::ClearBuffer::Input);
        match p.write_all(&packet(power, deg)).and_then(|_| p.read_exact(&mut r)) {
            Ok(()) if r[0] == 0x5A && r.iter().fold(0, |a, x| a ^ x) == 0 => {
                let d = std::array::from_fn(|i| (u16::from_le_bytes([r[2 + 2 * i], r[3 + 2 * i]]) as f64 - 1088.0) * 180.0 / 3712.0);
                return Ok((r[1], d));
            }
            Ok(()) => why = "garbled reply".into(),
            Err(e) => why = e.to_string(),
        }
        // Zeros flush a half-received packet out of the firmware.
        let _ = p.write_all(&[0; 15]);
        std::thread::sleep(Duration::from_millis(60));
    }
    Err(format!("No valid reply from the arm ({why})"))
}

fn open(name: &str) -> Result<Box<dyn SerialPort>, String> {
    // Windows may give the Arduino another port number, so look for the board itself if the named port is gone.
    let ports = serialport::available_ports().unwrap_or_default();
    let found = if ports.iter().any(|p| p.port_name.eq_ignore_ascii_case(name)) { name.to_string() } else {
        ports.iter().find(|p| matches!(&p.port_type, serialport::SerialPortType::UsbPort(u) if u.vid == 0x2341 && u.pid == 0x0042))
            .map(|p| p.port_name.clone()).ok_or("The arm's Arduino is not on USB. Plug in its USB cable, then press Connect.")?
    };
    let name = found.as_str();
    // DTR stays off: raising it would reset the Mega and drop the arm.
    let mut p = serialport::new(name, 9600).timeout(Duration::from_millis(300)).dtr_on_open(false).open().map_err(|e| match e.kind() {
        serialport::ErrorKind::NoDevice => format!("{name} is in use by another program. Close it, then press Connect."),
        serialport::ErrorKind::Io(std::io::ErrorKind::PermissionDenied) => format!("{name} is in use by another program. Close it, then press Connect."),
        _ => format!("Cannot open {name}: {e}"),
    })?;
    let _ = p.write_request_to_send(false);
    Ok(p)
}

fn worker(rx: Receiver<Msg>) {
    let mut port: Option<Box<dyn SerialPort>> = None;
    let (mut moving, mut last_set, mut power) = (false, Instant::now(), 0u8);
    loop {
        let msg = match rx.recv_timeout(Duration::from_millis(100)) {
            Ok(m) => Some(m),
            Err(RecvTimeoutError::Timeout) => None,
            Err(RecvTimeoutError::Disconnected) => return,
        };
        // Watchdog: if the app goes quiet, the arm freezes where it is.
        if moving && last_set.elapsed() > Duration::from_millis(700) {
            moving = false;
            if let Some(p) = &mut port { let _ = exchange(p.as_mut(), FREEZE, &IDLE); }
        }
        let Some(msg) = msg else { continue };
        let t = Instant::now();
        let set = matches!(msg, Msg::Set(..));
        let result = match msg {
            Msg::Open(name) => {
                port = None;
                moving = false;
                open(&name).and_then(|mut p| { let r = exchange(p.as_mut(), FREEZE, &IDLE)?; port = Some(p); Ok(Some(r)) })
            }
            Msg::Close => { if let Some(mut p) = port.take() { let _ = exchange(p.as_mut(), FREEZE, &IDLE); } moving = false; Ok(None) }
            Msg::Stop => { moving = false; port.as_mut().ok_or("The arm is not connected".to_string()).and_then(|p| exchange(p.as_mut(), FREEZE, &IDLE)).map(Some) }
            Msg::Set(pw, deg) => {
                if pw == 2 && power == 0 { Err("Servo power is off".to_string()) }
                else if pw > 2 || (0..6).any(|i| !(deg[i] >= SERVO_LO[i] - 0.5 && deg[i] <= SERVO_HI[i] + 0.5)) { Err("A joint is outside its limits".to_string()) }
                else {
                    port.as_mut().ok_or("The arm is not connected".to_string()).and_then(|p| exchange(p.as_mut(), pw, &deg)).map(|r| { moving = pw == 2; last_set = Instant::now(); Some(r) })
                }
            }
        };
        let mut s = shared();
        if set { s.busy = false; }
        s.connected = port.is_some();
        match result {
            Ok(r) => {
                s.failures = 0;
                s.last = Instant::now();
                s.latency = t.elapsed().as_secs_f64() * 1000.0;
                power = 0;
                if let Some((p, d)) = r { s.replies += 1; s.power = p; s.deg = d; power = p; }
            }
            Err(e) => { s.failures += 1; s.error = e; }
        }
    }
}

fn post(m: Msg) { let _ = shared().tx.send(m); }

pub fn connect(port: &str) { shared().error.clear(); post(Msg::Open(port.to_uppercase())); }
pub fn disconnect() { shared().connected = false; post(Msg::Close); }
pub fn send(power: u32, deg: &[f64]) {
    let Ok(d) = <[f64; 6]>::try_from(deg) else { return };
    let mut s = shared();
    if s.busy { return; }
    s.busy = true;
    let _ = s.tx.send(Msg::Set(power as u8, d));
}
pub fn stop() { post(Msg::Stop); }
pub fn state() { post(Msg::Stop); }
pub fn link() -> Vec<f64> {
    let s = shared();
    let mut v = vec![s.connected as u8 as f64, s.busy as u8 as f64, s.replies as f64, s.failures as f64, s.last.elapsed().as_secs_f64() * 1000.0, s.latency, s.power as f64];
    v.extend(s.deg);
    v
}
pub fn link_error() -> String { shared().error.clone() }

/// Same layout as the browser's standard gamepad: connected, 17 buttons, 4 axes (down is positive).
pub fn pad() -> Vec<f64> {
    use windows_sys::Win32::UI::Input::XboxController::{XINPUT_STATE, XInputGetState};
    let mut out = vec![0.0; 22];
    for i in 0..4 {
        // SAFETY: XInputGetState fills the zeroed plain-data struct it is given.
        let (r, s) = unsafe { let mut s: XINPUT_STATE = std::mem::zeroed(); (XInputGetState(i, &mut s), s) };
        if r != 0 { continue; }
        let g = s.Gamepad;
        out[0] = 1.0;
        const BITS: [(usize, u16); 14] = [
            (0, 0x1000), (1, 0x2000), (2, 0x4000), (3, 0x8000), (4, 0x0100), (5, 0x0200), (8, 0x0020), (9, 0x0010),
            (10, 0x0040), (11, 0x0080), (12, 0x0001), (13, 0x0002), (14, 0x0004), (15, 0x0008),
        ];
        for (b, m) in BITS { out[1 + b] = (g.wButtons & m != 0) as u8 as f64; }
        out[7] = g.bLeftTrigger as f64 / 255.0;
        out[8] = g.bRightTrigger as f64 / 255.0;
        for (k, v) in [g.sThumbLX as f64, -(g.sThumbLY as f64), g.sThumbRX as f64, -(g.sThumbRY as f64)].into_iter().enumerate() { out[18 + k] = (v / 32767.0).clamp(-1.0, 1.0); }
        break;
    }
    out
}
pub fn pad_hint() -> String { "Switch the controller on and press a button".into() }

pub fn download(name: &str, text: &str) {
    let (name, text) = (name.to_string(), text.to_string());
    std::thread::spawn(move || {
        if let Some(p) = rfd::FileDialog::new().set_file_name(name).save_file() && let Err(e) = std::fs::write(&p, text) {
            rfd::MessageDialog::new().set_title("Braccio Studio").set_description(format!("Could not save: {e}")).show();
        }
    });
}
pub fn open_file() {
    std::thread::spawn(|| {
        // An unreadable file is passed on too, so that the app reports it.
        if let Some(p) = rfd::FileDialog::new().add_filter("Project", &["json"]).pick_file() { shared().file = Some(std::fs::read_to_string(p).unwrap_or_default()); }
    });
}
pub fn take_file() -> Option<String> { shared().file.take() }
fn autosave() -> Option<PathBuf> { Some(PathBuf::from(std::env::var_os("LOCALAPPDATA")?).join("BraccioStudio").join("autosave.json")) }
pub fn store(text: &str) { if let Some(p) = autosave() { let _ = std::fs::create_dir_all(p.parent().expect("has a folder")).and_then(|_| std::fs::write(p, text)); } }
pub fn restore() -> Option<String> { std::fs::read_to_string(autosave()?).ok() }
