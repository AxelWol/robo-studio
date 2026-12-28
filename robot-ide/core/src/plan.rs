//! Trajectory planning: PTP, LIN and CIRC, sampled in joint space.
use crate::kin::{IkError, Joints, Pose, RobotCfg, wrap};

const DT: f64 = 0.02;

#[derive(Clone, Debug)]
pub struct Traj {
    pub pts: Vec<Joints>,
    pub dt: f64,
    /// Share of the duration spent accelerating (and, equally, braking).
    pub ramp: f64,
}

impl Traj {
    pub fn duration(&self) -> f64 { (self.pts.len() - 1) as f64 * self.dt }
    pub fn ramp_time(&self) -> f64 { self.duration() * self.ramp }
    pub fn end(&self) -> Joints { *self.pts.last().unwrap() }
    pub fn sample(&self, t: f64) -> Joints {
        let f = (t / self.dt).clamp(0.0, (self.pts.len() - 1) as f64);
        let i = (f as usize).min(self.pts.len().saturating_sub(2));
        let (a, b) = (&self.pts[i], &self.pts[(i + 1).min(self.pts.len() - 1)]);
        std::array::from_fn(|k| a[k] + (b[k] - a[k]) * (f - i as f64))
    }
    /// Slows the whole motion down until no joint exceeds this share of its speed limit.
    fn limit_speed(mut self, cfg: &RobotCfg, share: f64) -> Self {
        let mut k: f64 = 1.0;
        for w in self.pts.windows(2) {
            for j in 0..6 { k = k.max((w[1][j] - w[0][j]).abs() / self.dt / (cfg.vmax[j] * share)); }
        }
        self.dt *= k;
        self
    }
}

/// Trapezoidal profile over `d`: (duration, acceleration time).
fn profile(d: f64, v: f64, a: f64) -> (f64, f64) {
    if d <= v * v / a { let t = (d / a).sqrt(); (2.0 * t, t) } else { (d / v + v / a, v / a) }
}

/// Normalised progress 0..1 at time t.
fn progress(t: f64, total: f64, ta: f64) -> f64 {
    if total <= 0.0 { return 1.0; }
    let v = 1.0 / (total - ta);
    if t < ta { 0.5 * v / ta * t * t }
    else if t > total - ta { 1.0 - 0.5 * v / ta * (total - t).powi(2) }
    else { v * (t - ta / 2.0) }
}

pub fn ptp(cfg: &RobotCfg, from: &Joints, to: &Joints, percent: f64) -> Result<Traj, String> {
    if let Some(i) = cfg.limit_violation(to) {
        return Err(format!("{} would exceed its limit ({:.1}°)", crate::kin::NAMES[i], to[i]));
    }
    let k = percent.clamp(1.0, 100.0) / 100.0;
    let (total, ta) = (0..6).map(|i| profile((to[i] - from[i]).abs(), cfg.vmax[i] * k, cfg.acc[i]))
        .fold((0.0, 0.0), |a, b| if b.0 > a.0 { b } else { a });
    let n = ((total / DT).ceil() as usize).max(1);
    let pts = (0..=n).map(|s| {
        let u = progress(total * s as f64 / n as f64, total, ta);
        std::array::from_fn(|i| from[i] + (to[i] - from[i]) * u)
    }).collect();
    let ramp = if total > 0.0 { ta / total } else { 0.0 };
    // The profile of the slowest joint can be too fast for one with another acceleration.
    Ok(Traj { pts, dt: (total / n as f64).max(1e-3), ramp }.limit_speed(cfg, k))
}

fn describe(e: IkError) -> &'static str {
    match e { IkError::OutOfReach => "out of reach", IkError::JointLimit => "outside the joint limits" }
}

/// Follows a Cartesian path given as a function of 0..1.
fn cartesian(cfg: &RobotCfg, from: &Joints, tool: f64, len: f64, speed: f64, path: impl Fn(f64) -> Pose) -> Result<Traj, String> {
    let v = speed.clamp(1.0, 300.0);
    let (total, ta) = profile(len, v, 150.0);
    let n = ((total / DT).ceil() as usize).clamp(1, 20_000);
    let mut pts = vec![*from];
    let mut q = *from;
    for s in 1..=n {
        let u = progress(total * s as f64 / n as f64, total, ta);
        let next = cfg.ik(&path(u), tool, &q).map_err(|e| format!("path is {} at {:.0} %", describe(e), u * 100.0))?;
        // Neighbouring samples are at most 6 mm apart, so a big joint step means the arm would have to flip.
        if (0..5).any(|i| (next[i] - q[i]).abs() > 8.0) {
            return Err(format!("path crosses a singularity at {:.0} %; use PTP or another tool pitch", u * 100.0));
        }
        q = next;
        pts.push(q);
    }
    let ramp = if total > 0.0 { ta / total } else { 0.0 };
    Ok(Traj { pts, dt: (total / n as f64).max(1e-3), ramp }.limit_speed(cfg, 1.0))
}

pub fn lin(cfg: &RobotCfg, from: &Joints, to: &Pose, tool: f64, speed: f64) -> Result<Traj, String> {
    let a = cfg.fk(from, tool);
    let (dp, dr) = (wrap(to.pitch - a.pitch), to.roll - a.roll);
    let d = ((to.x - a.x).powi(2) + (to.y - a.y).powi(2) + (to.z - a.z).powi(2)).sqrt();
    // Pure rotations have no path length, so count one degree as one millimetre.
    cartesian(cfg, from, tool, d.max(dp.abs()).max(dr.abs()), speed, |u| Pose {
        x: a.x + (to.x - a.x) * u, y: a.y + (to.y - a.y) * u, z: a.z + (to.z - a.z) * u,
        pitch: a.pitch + dp * u, roll: a.roll + dr * u,
    })
}

pub fn circ(cfg: &RobotCfg, from: &Joints, via: &Pose, to: &Pose, tool: f64, speed: f64) -> Result<Traj, String> {
    let s = cfg.fk(from, tool);
    let v = |p: &Pose| [p.x - s.x, p.y - s.y, p.z - s.z];
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let cross = |a: [f64; 3], b: [f64; 3]| [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    let (a, b) = (v(via), v(to));
    let n = cross(a, b);
    let n2 = dot(n, n);
    if n2 < 1.0 { return Err("the three CIRC points lie on a line".into()); }
    // Circumcentre relative to the start point.
    let (aa, bb) = (dot(a, a), dot(b, b));
    let c = { let (p, q) = (cross(b, n), cross(n, a)); std::array::from_fn::<f64, 3, _>(|i| (aa * p[i] + bb * q[i]) / (2.0 * n2)) };
    let r = dot(c, c).sqrt();
    if r > 2000.0 { return Err("the three CIRC points are almost on a line".into()); }
    let e1 = c.map(|x| -x / r);
    let e2 = cross(n.map(|x| x / n2.sqrt()), e1);
    let end = [b[0] - c[0], b[1] - c[1], b[2] - c[2]];
    let ang = dot(end, e2).atan2(dot(end, e1)).rem_euclid(std::f64::consts::TAU);
    let (dp, dr) = (wrap(to.pitch - s.pitch), to.roll - s.roll);
    cartesian(cfg, from, tool, (r * ang).max(dp.abs()).max(dr.abs()), speed, |u| {
        let (sn, cs) = (ang * u).sin_cos();
        let p: [f64; 3] = std::array::from_fn(|i| c[i] + r * (cs * e1[i] + sn * e2[i]));
        Pose { x: s.x + p[0], y: s.y + p[1], z: s.z + p[2], pitch: s.pitch + dp * u, roll: s.roll + dr * u }
    })
}
