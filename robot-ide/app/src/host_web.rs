//! Functions provided by web/host.js: arm bridge, gamepad, files.
use wasm_bindgen::prelude::*;

#[wasm_bindgen(js_namespace = ["window", "host"])]
unsafe extern "C" {
    pub fn connect(port: &str);
    pub fn disconnect();
    /// Sends a pose in servo degrees. Skipped while the previous request is in flight.
    pub fn send(power: u32, deg: &[f64]);
    /// Freezes the arm at once and reads its state.
    pub fn stop();
    pub fn state();
    /// [connected, busy, replies, failures, ms since last reply, latency ms, power, 6 angles]
    pub fn link() -> Vec<f64>;
    #[wasm_bindgen(js_name = linkError)]
    pub fn link_error() -> String;
    /// [connected, 17 buttons, 4 axes]
    pub fn pad() -> Vec<f64>;
    /// What to do, or what is wrong, while no usable controller is found.
    #[wasm_bindgen(js_name = padHint)]
    pub fn pad_hint() -> String;
    pub fn download(name: &str, text: &str);
    #[wasm_bindgen(js_name = openFile)]
    pub fn open_file();
    #[wasm_bindgen(js_name = takeFile)]
    pub fn take_file() -> Option<String>;
    pub fn store(text: &str);
    pub fn restore() -> Option<String>;
}
