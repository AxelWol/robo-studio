//! Windows version of the host functions: USB link to the arm, Xbox controller, files.
use robot_core::link::{Msg, Status, Wire, worker};
use serialport::SerialPort;
use std::path::PathBuf;
use std::sync::mpsc::{Sender, channel};
use std::sync::{LazyLock, Mutex, MutexGuard};
use std::time::{Duration, Instant};

static STATUS: LazyLock<Mutex<Status>> = LazyLock::new(Default::default);
static FILE: Mutex<Option<String>> = Mutex::new(None);
static LINK: LazyLock<Mutex<Sender<Msg>>> = LazyLock::new(|| {
    let (tx, rx) = channel();
    std::thread::spawn(move || worker(rx, &STATUS, |name, baud| Ok(Box::new(Port(open(name, baud)?)))));
    Mutex::new(tx)
});

fn lock<T>(m: &'static Mutex<T>) -> MutexGuard<'static, T> { m.lock().unwrap_or_else(|e| e.into_inner()) }
fn post(m: Msg) { let _ = lock(&LINK).send(m); }

struct Port(Box<dyn SerialPort>);
impl Wire for Port {
    fn send(&mut self, b: &[u8]) -> Result<(), String> { self.0.write_all(b).map_err(|e| e.to_string()) }
    fn receive(&mut self, b: &mut [u8]) -> Result<(), String> { self.0.read_exact(b).map_err(|e| e.to_string()) }
    fn clear(&mut self) { let _ = self.0.clear(serialport::ClearBuffer::Input); }
}

fn open(name: &str, baud: u32) -> Result<Box<dyn SerialPort>, String> {
    // Windows may give the Arduino another port number, so look for the board itself if the named port is gone.
    let ports = serialport::available_ports().unwrap_or_default();
    let found = if ports.iter().any(|p| p.port_name.eq_ignore_ascii_case(name)) { name.to_string() } else {
        // The original Mega 2560 (R1/R2, R3) and Arduino's newer vendor id.
        ports.iter().find(|p| matches!(&p.port_type, serialport::SerialPortType::UsbPort(u) if matches!((u.vid, u.pid), (0x2341 | 0x2A03, 0x0010 | 0x0042))))
            .map(|p| p.port_name.clone()).ok_or("The arm's Arduino is not on USB. Plug in its USB cable, then press Connect.")?
    };
    let name = found.as_str();
    // DTR stays off: raising it would reset the Mega and drop the arm.
    let mut p = serialport::new(name, baud).timeout(Duration::from_millis(300)).dtr_on_open(false).open().map_err(|e| match e.kind() {
        serialport::ErrorKind::NoDevice | serialport::ErrorKind::Io(std::io::ErrorKind::PermissionDenied) => format!("{name} is in use by another program. Close it, then press Connect."),
        _ => format!("Cannot open {name}: {e}"),
    })?;
    let _ = p.write_request_to_send(false);
    Ok(p)
}

pub fn connect(port: &str) { lock(&STATUS).error.clear(); post(Msg::Open(port.to_uppercase())); }
pub fn disconnect() { lock(&STATUS).error.clear(); post(Msg::Close); }
pub fn send(power: u32, deg: &[f64]) {
    let Ok(d) = <[f64; 6]>::try_from(deg) else { return };
    if std::mem::replace(&mut lock(&STATUS).busy, true) { return; }
    post(Msg::Set(power as u8, d));
}
pub fn stop() { post(Msg::Stop); }
pub fn state() { post(Msg::Stop); }
/// Connected, busy, replies, failures, ms since the last reply, latency in ms, power, 6 angles, highest speed factor.
pub fn link() -> Vec<f64> {
    let s = lock(&STATUS);
    let mut v = vec![s.connected as u8 as f64, s.busy as u8 as f64, s.replies as f64, s.failures as f64, s.last.elapsed().as_secs_f64() * 1000.0, s.latency_ms, s.arm.power as f64];
    v.extend(s.arm.deg);
    v.push(s.arm.top);
    v
}
pub fn link_error() -> String { lock(&STATUS).error.clone() }

/// The slot in use, and when to look for a controller again: asking about empty slots is slow.
static PAD: Mutex<(Option<u32>, Option<Instant>)> = Mutex::new((None, None));

/// Same layout as the browser's standard gamepad.
pub fn pad() -> Vec<f64> {
    use windows_sys::Win32::UI::Input::XboxController::{XINPUT_STATE, XInputGetState};
    let read = |i: u32| {
        // SAFETY: XInputGetState fills the zeroed plain-data struct it is given.
        let (r, g) = unsafe { let mut s: XINPUT_STATE = std::mem::zeroed(); (XInputGetState(i, &mut s), s.Gamepad) };
        (r == 0).then(|| robot_core::pad::from_xinput(g.wButtons, [g.bLeftTrigger, g.bRightTrigger], [g.sThumbLX, g.sThumbLY, g.sThumbRX, g.sThumbRY]).to_vec())
    };
    let mut p = lock(&PAD);
    if let Some(v) = p.0.and_then(read) { return v; }
    p.0 = None;
    if p.1.is_none_or(|t| t.elapsed() > Duration::from_secs(1)) {
        p.1 = Some(Instant::now());
        for i in 0..4 { if let Some(v) = read(i) { p.0 = Some(i); return v; } }
    }
    vec![0.0; 22]
}

/// Whether Windows lists an Xbox controller, usable or not.
fn pad_listed() -> bool {
    use windows_sys::Win32::Devices::DeviceAndDriverInstallation::{CM_GETIDLIST_FILTER_PRESENT, CM_Get_Device_ID_ListW, CM_Get_Device_ID_List_SizeW};
    let mut n = 0u32;
    // SAFETY: the list call gets a buffer of exactly the size it is told.
    let buf = unsafe {
        if CM_Get_Device_ID_List_SizeW(&mut n, std::ptr::null(), CM_GETIDLIST_FILTER_PRESENT) != 0 { return false; }
        let mut b = vec![0u16; n as usize];
        if CM_Get_Device_ID_ListW(std::ptr::null(), b.as_mut_ptr(), n, CM_GETIDLIST_FILTER_PRESENT) != 0 { return false; }
        b
    };
    String::from_utf16_lossy(&buf).to_uppercase().split('\0')
        .any(|id| id.contains("045E") && (id.contains("IG_") || ["02FD", "02E0", "0B13", "0B20", "0B22", "0B12", "02EA", "02D1", "02DD"].iter().any(|p| id.contains(&format!("PID&{p}")) || id.contains(&format!("PID_{p}")))))
}

pub fn pad_hint() -> String {
    static LAST: Mutex<Option<(Instant, bool)>> = Mutex::new(None);
    let mut l = lock(&LAST);
    let listed = match *l { Some((t, v)) if t.elapsed() < Duration::from_secs(3) => v, _ => { let v = pad_listed(); *l = Some((Instant::now(), v)); v } };
    if listed { "Windows knows the controller, but it sends no input. Switch it on. If its light is already steady, restart Windows." }
    else { "No controller found. Pair it in the Windows Bluetooth settings or plug it in." }.into()
}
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
        if let Some(p) = rfd::FileDialog::new().add_filter("Project or calibration", &["json"]).pick_file() { *lock(&FILE) = Some(std::fs::read_to_string(p).unwrap_or_default()); }
    });
}
/// Gives the window its icons from the program file, in the exact sizes for the screen it is on.
pub fn window_icon(w: &impl raw_window_handle::HasWindowHandle) {
    use windows_sys::Win32::System::LibraryLoader::GetModuleHandleW;
    use windows_sys::Win32::UI::HiDpi::{GetDpiForWindow, GetSystemMetricsForDpi};
    use windows_sys::Win32::UI::WindowsAndMessaging::{DestroyIcon, ICON_BIG, ICON_SMALL, IMAGE_ICON, LR_DEFAULTCOLOR, LoadImageW, SM_CXICON, SM_CXSMICON, SendMessageW, WM_SETICON};
    static DPI: Mutex<u32> = Mutex::new(0);
    let Ok(raw_window_handle::RawWindowHandle::Win32(h)) = w.window_handle().map(|h| h.as_raw()) else { return };
    let hwnd = h.hwnd.get() as *mut std::ffi::c_void;
    // SAFETY: the window is alive during the call and belongs to this thread; resource 1 is the icon from build.rs.
    unsafe {
        let dpi = GetDpiForWindow(hwnd);
        if dpi == 0 || std::mem::replace(&mut *lock(&DPI), dpi) == dpi { return; }
        for (kind, metric) in [(ICON_BIG, SM_CXICON), (ICON_SMALL, SM_CXSMICON)] {
            let n = GetSystemMetricsForDpi(metric, dpi);
            let icon = LoadImageW(GetModuleHandleW(std::ptr::null()), 1 as *const u16, IMAGE_ICON, n, n, LR_DEFAULTCOLOR);
            if icon.is_null() { continue; }
            let old = SendMessageW(hwnd, WM_SETICON, kind as usize, icon as isize);
            if old != 0 { DestroyIcon(old as *mut std::ffi::c_void); }
        }
    }
}
pub fn take_file() -> Option<String> { lock(&FILE).take() }
fn autosave() -> Option<PathBuf> { Some(PathBuf::from(std::env::var_os("LOCALAPPDATA")?).join("BraccioStudio").join("autosave.json")) }
pub fn store(text: &str) { if let Some(p) = autosave() { let _ = std::fs::create_dir_all(p.parent().expect("has a folder")).and_then(|_| std::fs::write(p, text)); } }
pub fn restore() -> Option<String> { std::fs::read_to_string(autosave()?).ok() }
