//! Xbox controller input in the browser's standard layout: connected, 17 buttons, 4 axes (right and down positive).

/// Converts one XInput state. `sticks` is left x, left y, right x, right y with up positive, as XInput reports it.
pub fn from_xinput(buttons: u16, triggers: [u8; 2], sticks: [i16; 4]) -> [f64; 22] {
    const BITS: [(usize, u16); 14] = [
        (0, 0x1000), (1, 0x2000), (2, 0x4000), (3, 0x8000), (4, 0x0100), (5, 0x0200), (8, 0x0020), (9, 0x0010),
        (10, 0x0040), (11, 0x0080), (12, 0x0001), (13, 0x0002), (14, 0x0004), (15, 0x0008),
    ];
    let mut out = [0.0; 22];
    out[0] = 1.0;
    for (b, m) in BITS { out[1 + b] = (buttons & m != 0) as u8 as f64; }
    for k in 0..2 { out[7 + k] = triggers[k] as f64 / 255.0; }
    for k in 0..4 { out[18 + k] = (sticks[k] as f64 / 32767.0).clamp(-1.0, 1.0) * if k % 2 == 1 { -1.0 } else { 1.0 }; }
    out
}
