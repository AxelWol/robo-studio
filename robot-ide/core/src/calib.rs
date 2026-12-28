//! Servo calibration. The servos report neither position nor load, so a person moves each joint slowly
//! and marks where it stands straight and where its range ends. This turns the marks into robot settings.
use crate::kin::{Joints, NAMES, RobotCfg, SERVO_HI, SERVO_LO};
use crate::program::HOME;
use serde::{Deserialize, Serialize};

/// Kept free at each marked end, in degrees.
pub const MARGIN: f64 = 2.0;
pub const MAX_OFFSET: f64 = 30.0;
const KIND: &str = "braccio-calibration";

/// The part of the robot settings that belongs to one particular arm. Also the export file.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Calibration {
    kind: String,
    version: u32,
    pub servo_offset: Joints,
    pub servo_reversed: [bool; 6],
    pub lo: Joints,
    pub hi: Joints,
    /// See `RobotCfg::calibrated`. A calibration file always counts as one.
    #[serde(skip)]
    calibrated: bool,
    /// See `RobotCfg::borrowed`.
    #[serde(skip)]
    borrowed: bool,
}

impl Default for Calibration {
    fn default() -> Self { Self::of(&RobotCfg::default()) }
}

impl Calibration {
    pub fn of(r: &RobotCfg) -> Self {
        Self { kind: KIND.into(), version: 1, servo_offset: r.servo_offset, servo_reversed: r.servo_reversed, lo: r.lo, hi: r.hi, calibrated: r.calibrated, borrowed: r.borrowed }
    }

    pub fn apply(&self, r: &mut RobotCfg) {
        (r.servo_offset, r.servo_reversed, r.lo, r.hi, r.calibrated, r.borrowed) = (self.servo_offset, self.servo_reversed, self.lo, self.hi, self.calibrated, self.borrowed);
    }

    /// Puts this arm's calibration into a project from elsewhere, unless this arm was never calibrated.
    /// Returns whether that changed the project.
    pub fn carry_over(&self, r: &mut RobotCfg) -> bool {
        if self.borrowed || *self == Self::default() {
            r.borrowed = false;
            r.borrowed = Self::of(r) != Self::default();
            return false;
        }
        let same = Self { calibrated: self.calibrated, borrowed: false, ..Self::of(r) } == *self;
        self.apply(r);
        !same
    }

    pub fn save(&self) -> String { serde_json::to_string_pretty(self).expect("calibration serialises") }

    pub fn is_file(s: &str) -> bool {
        serde_json::from_str::<serde_json::Value>(s).is_ok_and(|v| v["kind"] == KIND)
    }

    pub fn load(s: &str) -> Result<Self, String> {
        let mut c: Self = serde_json::from_str(s).map_err(|e| format!("not a valid calibration file: {e}"))?;
        if c.kind != KIND { return Err("not a calibration file".into()); }
        if c.version != 1 { return Err(format!("calibration version {} is not supported", c.version)); }
        let mut r = RobotCfg::default();
        c.apply(&mut r);
        check(&r)?;
        c.calibrated = true;
        Ok(c)
    }
}

/// The upright pose must stay possible: the app and most programs start and end there.
fn check(r: &RobotCfg) -> Result<(), String> {
    let (lo, hi) = r.widest();
    for i in 0..6 {
        let n = NAMES[i];
        // Written so that anything that is not a number fails too.
        if !(r.servo_offset[i].abs() <= MAX_OFFSET) { return Err(format!("{n}: the offset is {:.0}°, but at most {MAX_OFFSET:.0}° is possible. Refit the servo horn one tooth further", r.servo_offset[i])); }
        if !(r.lo[i] >= lo[i] - 1e-6 && r.hi[i] <= hi[i] + 1e-6 && r.lo[i] < r.hi[i]) { return Err(format!("{n}: the range from {:.0}° to {:.0}° is not possible", r.lo[i], r.hi[i])); }
        if r.excess(&HOME, i) > 1e-6 { return Err(format!("{n}: the range from {:.0}° to {:.0}° must contain {:.0}°, the HOME position", r.lo[i], r.hi[i], HOME[i])); }
    }
    Ok(())
}

/// Settings for searching the ends: every angle the firmware allows.
pub fn search_range(r: &RobotCfg) -> RobotCfg {
    let (a, b) = (r.from_servo(&SERVO_LO), r.from_servo(&SERVO_HI));
    RobotCfg { lo: std::array::from_fn(|i| a[i].min(b[i])), hi: std::array::from_fn(|i| a[i].max(b[i])), ..r.clone() }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Kind { Straight, Lowest, Highest }

/// Everything to mark, in order: joint and kind. The gripper has no straight position.
pub const STEPS: [(usize, Kind); 17] = {
    use Kind::*;
    [
        (0, Straight), (0, Lowest), (0, Highest), (1, Straight), (1, Lowest), (1, Highest), (2, Straight), (2, Lowest), (2, Highest),
        (3, Straight), (3, Lowest), (3, Highest), (4, Straight), (4, Lowest), (4, Highest), (5, Lowest), (5, Highest),
    ]
};
/// An end this close to the upright pose is surely a mistake, unless the firmware's range ends there.
const LEAST: f64 = 10.0;
/// A joint this close to the end of the firmware's range has reached it.
pub const AT_END: f64 = 0.1;

/// Marks in servo degrees, so that they stay valid whatever the offsets are.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Marks {
    pub straight: [Option<f64>; 6],
    pub low: [Option<f64>; 6],
    pub high: [Option<f64>; 6],
}

impl Marks {
    pub fn is_empty(&self) -> bool { *self == Self::default() }

    pub fn get(&self, (i, kind): (usize, Kind)) -> Option<f64> {
        match kind { Kind::Straight => self.straight[i], Kind::Lowest => self.low[i], Kind::Highest => self.high[i] }
    }

    /// The settings with the straight positions marked so far, so that the model shows the arm as it really stands.
    pub fn frame(&self, r: &RobotCfg) -> RobotCfg {
        let mut r = r.clone();
        for i in 0..5 {
            // 90° is the middle in both directions, so this also holds for a reversed servo.
            if let Some(s) = self.straight[i] { r.servo_offset[i] = ((s - 90.0) * 10.0).round() / 10.0; }
        }
        r
    }

    /// The upright pose as far as it is known: at the straight marks, otherwise HOME.
    pub fn upright(&self, r: &RobotCfg) -> Joints {
        let home = r.to_servo(&HOME);
        r.from_servo(&std::array::from_fn(|i| self.straight[i].unwrap_or(home[i])))
    }

    /// Marks where a joint stands now. Refuses places that cannot be meant.
    pub fn mark(&mut self, (i, kind): (usize, Kind), r: &RobotCfg, q: &Joints) -> Result<(), String> {
        let s = r.to_servo(q)[i];
        let up = self.upright(r)[i];
        let wide = search_range(r);
        match kind {
            Kind::Straight if (s - 90.0).abs() > MAX_OFFSET => Err(format!("This is {:.0}° away from the middle of the servo, but at most {MAX_OFFSET:.0}° is possible. If the joint really is straight here, refit the servo horn", (s - 90.0).abs())),
            Kind::Lowest if q[i] > up - LEAST && q[i] > wide.lo[i] + AT_END => Err("Not marked: the joint is still near the start. Hold − and move it to its end first".into()),
            Kind::Highest if q[i] < up + LEAST && q[i] < wide.hi[i] - AT_END => Err("Not marked: the joint is still near the start. Hold + and move it to its end first".into()),
            _ => {
                *match kind { Kind::Straight => &mut self.straight[i], Kind::Lowest => &mut self.low[i], Kind::Highest => &mut self.high[i] } = Some(s);
                Ok(())
            }
        }
    }

    /// The settings that follow from the marks. What was not marked keeps its real position.
    pub fn result(&self, old: &RobotCfg) -> Result<RobotCfg, String> {
        let mut r = self.frame(old);
        r.calibrated |= !self.is_empty();
        r.borrowed &= self.is_empty();
        let (was_lo, was_hi) = (old.to_servo(&old.lo), old.to_servo(&old.hi));
        let lo = r.from_servo(&std::array::from_fn(|i| self.low[i].unwrap_or(was_lo[i])));
        let hi = r.from_servo(&std::array::from_fn(|i| self.high[i].unwrap_or(was_hi[i])));
        let wide = search_range(&r);
        for i in 0..6 {
            // Where the firmware ended the search, nothing was touched and no margin is needed.
            let margin = |s: f64| if s < SERVO_LO[i] + AT_END || s > SERVO_HI[i] - AT_END { 0.0 } else { MARGIN };
            r.lo[i] = self.low[i].map_or(lo[i], |s| (lo[i] + margin(s) - 1e-6).ceil()).max(wide.lo[i]);
            r.hi[i] = self.high[i].map_or(hi[i], |s| (hi[i] - margin(s) + 1e-6).floor()).min(wide.hi[i]);
        }
        check(&r)?;
        Ok(r)
    }
}
