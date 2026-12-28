//! Objects around the robot, collision checks and simulated gripping.
use crate::kin::{Joints, RobotCfg};
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Item {
    pub name: String,
    /// Centre and full size in mm.
    pub pos: [f64; 3],
    pub size: [f64; 3],
    /// Parts can be gripped and do not count as obstacles.
    pub part: bool,
}

const ARM_RADIUS: f64 = 28.0;
const HAND_RADIUS: f64 = 22.0;
const BASE_RADIUS: f64 = 62.0;

fn lerp(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    std::array::from_fn(|i| a[i] + (b[i] - a[i]) * t)
}

fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt()
}

pub fn box_distance(p: [f64; 3], it: &Item) -> f64 {
    (0..3).map(|i| ((p[i] - it.pos[i]).abs() - it.size[i] / 2.0).max(0.0).powi(2)).sum::<f64>().sqrt()
}

/// First predicted collision in this pose, described for the operator.
pub fn collision(cfg: &RobotCfg, q: &Joints, tool: f64, items: &[Item]) -> Option<String> {
    let c = cfg.chain(q, tool);
    if c[3][2] < cfg.table_clearance { return Some("fingertips too close to the table".into()); }
    if c[1][2] < ARM_RADIUS || c[2][2] < ARM_RADIUS { return Some("arm too close to the table".into()); }
    let parts = [("upper arm", c[0], c[1], ARM_RADIUS), ("forearm", c[1], c[2], ARM_RADIUS), ("gripper", c[2], c[3], HAND_RADIUS)];
    for (k, (name, a, b, rad)) in parts.into_iter().enumerate() {
        let n = (dist(a, b) / 8.0).ceil() as usize;
        for i in 0..=n {
            let p = lerp(a, b, i as f64 / n as f64);
            // The gripper narrows towards the fingertips.
            let rad = if k == 2 { rad - 12.0 * i as f64 / n as f64 } else { rad };
            for it in items.iter().filter(|it| !it.part) {
                if box_distance(p, it) < rad { return Some(format!("{name} would hit {}", it.name)); }
            }
            if k > 0 && p[2] < cfg.links[0] + 10.0 && p[0].hypot(p[1]) < BASE_RADIUS + rad {
                return Some(format!("{name} would hit the robot base"));
            }
            if k == 2 && i * 3 > n {
                for j in 0..=8 {
                    if dist(p, lerp(c[0], c[1], j as f64 / 8.0)) < rad + ARM_RADIUS {
                        return Some("gripper would hit the upper arm".into());
                    }
                }
            }
        }
    }
    None
}

/// Rests an item on the table or on whatever is directly below it.
pub fn drop_item(items: &mut [Item], k: usize) {
    let it = items[k].clone();
    let mut top: f64 = 0.0;
    for (i, o) in items.iter().enumerate() {
        let over = (0..2).all(|a| (o.pos[a] - it.pos[a]).abs() < (o.size[a] + it.size[a]) / 2.0);
        let t = o.pos[2] + o.size[2] / 2.0;
        if i != k && over && t <= it.pos[2] { top = top.max(t); }
    }
    items[k].pos[2] = top + it.size[2] / 2.0;
}
