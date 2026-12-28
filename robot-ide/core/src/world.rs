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

/// How far a point is inside a box; negative outside.
fn box_depth(p: [f64; 3], it: &Item) -> f64 {
    let d = box_distance(p, it);
    if d > 0.0 { -d } else { (0..3).map(|i| it.size[i] / 2.0 - (p[i] - it.pos[i]).abs()).fold(f64::MAX, f64::min) }
}

const PARTS: [&str; 3] = ["upper arm", "forearm", "gripper"];

#[derive(Clone, Copy, PartialEq)]
enum Contact { TipTable, ArmTable, Item(usize, usize), Base(usize), UpperArm }

impl Contact {
    fn describe(self, items: &[Item]) -> String {
        match self {
            Self::TipTable => "fingertips too close to the table".into(),
            Self::ArmTable => "arm too close to the table".into(),
            Self::Item(k, i) => format!("{} would hit {}", PARTS[k], items[i].name),
            Self::Base(k) => format!("{} would hit the robot base", PARTS[k]),
            Self::UpperArm => "gripper would hit the upper arm".into(),
        }
    }
}

/// Reports every contact in this pose with its depth in mm, until `hit` returns true.
fn scan(cfg: &RobotCfg, q: &Joints, tool: f64, items: &[Item], mut hit: impl FnMut(Contact, f64) -> bool) {
    let c = cfg.chain(q, tool);
    let mut touch = |what, depth: f64| depth > 0.0 && hit(what, depth);
    if touch(Contact::TipTable, cfg.table_clearance - c[3][2]) { return; }
    if touch(Contact::ArmTable, ARM_RADIUS - c[1][2].min(c[2][2])) { return; }
    for (k, (a, b, rad)) in [(c[0], c[1], ARM_RADIUS), (c[1], c[2], ARM_RADIUS), (c[2], c[3], HAND_RADIUS)].into_iter().enumerate() {
        let n = (dist(a, b) / 8.0).ceil() as usize;
        for i in 0..=n {
            let p = lerp(a, b, i as f64 / n as f64);
            // The gripper narrows towards the fingertips.
            let rad = if k == 2 { rad - 12.0 * i as f64 / n as f64 } else { rad };
            for (m, it) in items.iter().enumerate().filter(|(_, it)| !it.part) {
                if touch(Contact::Item(k, m), rad + box_depth(p, it)) { return; }
            }
            if k > 0 && touch(Contact::Base(k), (cfg.links[0] + 10.0 - p[2]).min(BASE_RADIUS + rad - p[0].hypot(p[1]))) { return; }
            if k == 2 && i * 3 > n {
                for j in 0..=8 {
                    if touch(Contact::UpperArm, rad + ARM_RADIUS - dist(p, lerp(c[0], c[1], j as f64 / 8.0))) { return; }
                }
            }
        }
    }
}

/// First predicted collision in this pose, described for the operator.
pub fn collision(cfg: &RobotCfg, q: &Joints, tool: f64, items: &[Item]) -> Option<String> {
    let mut first = None;
    scan(cfg, q, tool, items, |c, _| { first = Some(c); true });
    first.map(|c| c.describe(items))
}

/// A contact that is new or deeper after this step. Moving out of a contact is fine.
pub fn deeper(cfg: &RobotCfg, from: &Joints, to: &Joints, tool: f64, items: &[Item]) -> Option<String> {
    let contacts = |q| {
        let mut all: Vec<(Contact, f64)> = vec![];
        scan(cfg, q, tool, items, |c, d| {
            match all.iter_mut().find(|a| a.0 == c) { Some(a) => a.1 = a.1.max(d), None => all.push((c, d)) }
            false
        });
        all
    };
    let before = contacts(from);
    contacts(to).into_iter().find(|(c, d)| *d > before.iter().find(|b| b.0 == *c).map_or(0.0, |b| b.1) + 1e-9).map(|(c, _)| c.describe(items))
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
