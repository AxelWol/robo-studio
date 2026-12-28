//! Kinematics of the 5-axis arm plus gripper. Units: mm and degrees. 90 on joints 0-4 is straight up.
use serde::{Deserialize, Serialize};

pub type Joints = [f64; 6];
pub const NAMES: [&str; 6] = ["Base", "Shoulder", "Elbow", "Wrist pitch", "Wrist roll", "Gripper"];
/// Pulse limits enforced by the firmware, in servo degrees.
pub const SERVO_LO: Joints = [0.0, 15.0, 0.0, 0.0, 0.0, 10.0];
pub const SERVO_HI: Joints = [180.0, 165.0, 180.0, 180.0, 180.0, 73.0];
/// The firmware moves at most 64 ticks per 20 ms, about 155 deg/s.
pub const FIRMWARE_VMAX: f64 = 150.0;
/// Highest speed and acceleration per joint that ran cleanly on the real arm. Beyond this, shoulder and elbow
/// make the arm swing and the table shake. The base was only tested with the arm upright, so it gets the shoulder's limit.
pub const TOP_VMAX: Joints = [90.0, 90.0, 108.0, 144.0, 144.0, 144.0];
pub const TOP_ACC: Joints = [150.0, 150.0, 200.0, 480.0, 480.0, 480.0];
/// Joint speed and acceleration at speed factor 1. The first firmware allows no more than this.
pub const BASE_VMAX: f64 = 18.0;
pub const BASE_ACC: f64 = 60.0;
pub const MAX_FACTOR: f64 = 8.0;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RobotCfg {
    /// Base height, upper arm, forearm, wrist to fingertips.
    pub links: [f64; 4],
    pub lo: Joints,
    pub hi: Joints,
    pub vmax: Joints,
    pub acc: Joints,
    pub servo_offset: Joints,
    pub servo_reversed: [bool; 6],
    pub table_clearance: f64,
    /// Whether a calibration was saved or imported. Its values may well equal the standard ones.
    #[serde(default)]
    pub calibrated: bool,
    /// Whether the calibration came with an opened project, so it need not fit this arm.
    #[serde(default)]
    pub borrowed: bool,
}

impl Default for RobotCfg {
    fn default() -> Self {
        Self {
            links: [71.5, 125.0, 125.0, 192.0],
            lo: SERVO_LO,
            hi: SERVO_HI,
            vmax: [BASE_VMAX; 6],
            acc: [BASE_ACC; 6],
            servo_offset: [0.0; 6],
            servo_reversed: [false; 6],
            table_clearance: 15.0,
            calibrated: false,
            borrowed: false,
        }
    }
}

impl RobotCfg {
    /// How many times the base speed the fastest joint may do.
    pub fn speed_factor(&self) -> f64 { self.vmax.iter().fold(0.0, |a: f64, v| a.max(*v)) / BASE_VMAX }
    pub fn set_speed_factor(&mut self, f: f64) {
        let f = f.clamp(0.1, MAX_FACTOR);
        self.vmax = TOP_VMAX.map(|top| top.min(BASE_VMAX * f));
        self.acc = TOP_ACC.map(|top| top.min(BASE_ACC * f));
    }
    /// Longest simulation step that still checks collisions about once per degree of the fastest joint.
    pub fn step(&self) -> f64 { 0.02 * (54.0 / self.vmax.iter().fold(0.0, |a: f64, v| a.max(*v))).min(1.0) }
}

/// Tool position and orientation. `pitch`: 0 up, 90 level and outward, 180 straight down.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Pose {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub pitch: f64,
    pub roll: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum IkError {
    OutOfReach,
    JointLimit,
}

pub fn wrap(a: f64) -> f64 {
    let r = (a + 180.0).rem_euclid(360.0) - 180.0;
    if r == -180.0 { 180.0 } else { r }
}

impl RobotCfg {
    /// Points along the arm: shoulder, elbow, wrist, fingertips.
    pub fn chain(&self, q: &Joints, tool: f64) -> [[f64; 3]; 4] {
        let b = (q[0] - 90.0).to_radians();
        let (mut r, mut z, mut a) = (0.0, self.links[0], 0.0);
        let mut out = [[0.0, 0.0, z]; 4];
        let len = [self.links[1], self.links[2], self.links[3] + tool];
        for i in 0..3 {
            a += (q[i + 1] - 90.0).to_radians();
            r += len[i] * a.sin();
            z += len[i] * a.cos();
            out[i + 1] = [r * b.cos(), r * b.sin(), z];
        }
        out
    }

    pub fn fk(&self, q: &Joints, tool: f64) -> Pose {
        let tip = self.chain(q, tool)[3];
        let b = (q[0] - 90.0).to_radians();
        let r = tip[0] * b.cos() + tip[1] * b.sin();
        let p = q[1] + q[2] + q[3] - 270.0;
        Pose { x: tip[0], y: tip[1], z: tip[2], pitch: wrap(if r >= 0.0 { p } else { -p }), roll: q[4] - 90.0 }
    }

    pub fn limit_violation(&self, q: &Joints) -> Option<usize> {
        (0..6).find(|&i| self.excess(q, i) > 1e-6)
    }

    /// The widest limits a joint can be given: the firmware's range, both as it is and as this calibration shifts it.
    /// `excess` still stops each servo at the firmware's range.
    pub fn widest(&self) -> (Joints, Joints) {
        let (a, b) = (self.from_servo(&SERVO_LO), self.from_servo(&SERVO_HI));
        (std::array::from_fn(|i| a[i].min(b[i]).min(SERVO_LO[i])), std::array::from_fn(|i| a[i].max(b[i]).max(SERVO_HI[i])))
    }

    /// How far a joint is outside its own or its servo's range; negative inside.
    pub fn excess(&self, q: &Joints, i: usize) -> f64 {
        self.excesses(q, i).into_iter().fold(f64::MIN, f64::max)
    }

    /// The same for each limit on its own: lowest and highest angle of the joint, then of its servo.
    pub fn excesses(&self, q: &Joints, i: usize) -> [f64; 4] {
        let s = self.to_servo(q)[i];
        [self.lo[i] - q[i], q[i] - self.hi[i], SERVO_LO[i] - s, s - SERVO_HI[i]]
    }

    /// Closed-form inverse kinematics; returns the solution nearest to `seed`.
    pub fn ik(&self, p: &Pose, tool: f64, seed: &Joints) -> Result<Joints, IkError> {
        let (l1, l2, l3) = (self.links[1], self.links[2], self.links[3] + tool);
        let reach = p.x.hypot(p.y);
        let mut best: Option<(f64, Joints)> = None;
        let mut reachable = false;
        for side in [1.0, -1.0] {
            // On the vertical axis any heading works, so keep the current one.
            let base = if reach < 1e-6 { seed[0] } else {
                wrap(p.y.atan2(p.x).to_degrees() + if side < 0.0 { 180.0 } else { 0.0 }) + 90.0
            };
            let pitch = (side * p.pitch).to_radians();
            let wr = side * reach - l3 * pitch.sin();
            let wz = p.z - self.links[0] - l3 * pitch.cos();
            let c = (wr * wr + wz * wz - l1 * l1 - l2 * l2) / (2.0 * l1 * l2);
            if c.abs() > 1.0 + 1e-9 { continue; }
            reachable = true;
            for e in [1.0, -1.0] {
                let elbow = e * c.clamp(-1.0, 1.0).acos();
                let shoulder = wr.atan2(wz) - (l2 * elbow.sin()).atan2(l1 + l2 * elbow.cos());
                let wrist = pitch - shoulder - elbow;
                let q = [
                    base,
                    90.0 + wrap(shoulder.to_degrees()),
                    90.0 + elbow.to_degrees(),
                    90.0 + wrap(wrist.to_degrees()),
                    90.0 + p.roll,
                    seed[5],
                ];
                if self.limit_violation(&q).is_some() { continue; }
                let d: f64 = (0..5).map(|i| (q[i] - seed[i]).powi(2)).sum();
                if best.is_none_or(|(b, _)| d < b) { best = Some((d, q)); }
            }
        }
        best.map(|b| b.1).ok_or(if reachable { IkError::JointLimit } else { IkError::OutOfReach })
    }

    pub fn to_servo(&self, q: &Joints) -> Joints {
        std::array::from_fn(|i| {
            let v = if self.servo_reversed[i] && i < 5 { 180.0 - q[i] } else { q[i] };
            v + self.servo_offset[i]
        })
    }

    pub fn from_servo(&self, s: &Joints) -> Joints {
        std::array::from_fn(|i| {
            let v = s[i] - self.servo_offset[i];
            if self.servo_reversed[i] && i < 5 { 180.0 - v } else { v }
        })
    }
}
