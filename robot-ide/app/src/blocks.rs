//! Block editor: nested, colour-coded program blocks with drag and drop.
use eframe::egui::{self, Align2, Color32, FontId, Sense, Stroke, StrokeKind, Ui, vec2};
use robot_core::program::*;

#[derive(Clone)]
pub enum Drag { New(Cmd), Move(u64) }

/// A gap in the program: index `at` in child list `child` of block `parent` (or the program itself).
#[derive(Clone, Copy, PartialEq)]
pub struct Loc { pub parent: Option<u64>, pub child: usize, pub at: usize }

pub enum Edit { Insert(Loc, Drag), Select(u64), Breakpoint(u64) }

pub fn colour(c: &Cmd) -> Color32 {
    match c {
        Cmd::Ptp { .. } | Cmd::Lin { .. } | Cmd::Circ { .. } => Color32::from_rgb(38, 104, 178),
        Cmd::Gripper { .. } => Color32::from_rgb(32, 128, 84),
        Cmd::If { .. } | Cmd::Repeat { .. } | Cmd::While { .. } | Cmd::Call { .. } => Color32::from_rgb(176, 98, 22),
        Cmd::Wait { .. } | Cmd::WaitFor { .. } | Cmd::Halt => Color32::from_rgb(140, 58, 92),
        Cmd::Set { .. } | Cmd::Frame { .. } | Cmd::Tool { .. } => Color32::from_rgb(98, 76, 164),
        Cmd::Message { .. } | Cmd::Comment { .. } => Color32::from_rgb(74, 82, 94),
    }
}

pub fn palette(point: &str) -> Vec<(&'static str, Vec<(&'static str, Cmd)>)> {
    let t = || Target::new(point);
    vec![
        ("Motion", vec![
            ("PTP", Cmd::Ptp { to: t(), speed: 50.0, blend: 0.0 }), ("LIN", Cmd::Lin { to: t(), speed: 40.0, blend: 0.0 }),
            ("CIRC", Cmd::Circ { via: t(), to: t(), speed: 40.0, blend: 0.0 }),
            ("Open", Cmd::Gripper { angle: 15.0 }), ("Close", Cmd::Gripper { angle: 65.0 }),
        ]),
        ("Logic", vec![
            ("If", Cmd::If { cond: "1 == 1".into(), then: vec![], other: vec![] }), ("Repeat", Cmd::Repeat { count: "3".into(), body: vec![] }),
            ("While", Cmd::While { cond: "in1 == 0".into(), body: vec![] }), ("Call", Cmd::Call { program: "Main".into() }), ("Set", Cmd::Set { var: "n".into(), expr: "0".into() }),
        ]),
        ("Flow", vec![
            ("Wait", Cmd::Wait { seconds: "1".into() }), ("Wait for", Cmd::WaitFor { cond: "in1 == 1".into() }), ("Halt", Cmd::Halt),
        ]),
        ("Setup", vec![
            ("Base", Cmd::Frame { name: String::new() }), ("Tool", Cmd::Tool { name: String::new() }),
            ("Message", Cmd::Message { text: "Hello".into() }), ("Comment", Cmd::Comment { text: "Note".into() }),
        ]),
    ]
}

pub fn find<'a>(b: &'a mut Vec<Node>, id: u64) -> Option<&'a mut Node> {
    for n in b {
        if n.id == id { return Some(n); }
        for c in children_mut(&mut n.cmd) { if let Some(x) = find(c, id) { return Some(x); } }
    }
    None
}

pub fn remove(b: &mut Vec<Node>, id: u64) -> Option<Node> {
    if let Some(i) = b.iter().position(|n| n.id == id) { return Some(b.remove(i)); }
    b.iter_mut().find_map(|n| children_mut(&mut n.cmd).into_iter().find_map(|c| remove(c, id)))
}

/// Where a block sits, as the gap directly before it.
pub fn locate(b: &[Node], id: u64, parent: Option<u64>, child: usize) -> Option<Loc> {
    b.iter().enumerate().find_map(|(at, n)| {
        if n.id == id { return Some(Loc { parent, child, at }); }
        children(&n.cmd).into_iter().enumerate().find_map(|(k, c)| locate(c, id, Some(n.id), k))
    })
}

fn list<'a>(body: &'a mut Vec<Node>, l: Loc) -> Option<&'a mut Vec<Node>> {
    match l.parent {
        None => Some(body),
        Some(p) => children_mut(&mut find(body, p)?.cmd).into_iter().nth(l.child),
    }
}

/// Gives a copied block and everything inside it new ids.
pub fn renumber(n: &mut Node, next: &mut u64) {
    *next += 1;
    n.id = *next;
    for c in children_mut(&mut n.cmd) { for x in c { renumber(x, next); } }
}

/// Inserts or moves a block. Dropping a block inside itself changes nothing. Returns the block's id.
pub fn insert(p: &mut Project, prog: usize, mut l: Loc, d: Drag) -> Option<u64> {
    let mut body = p.programs[prog].body.clone();
    let n = match d {
        Drag::New(cmd) => p.node(cmd),
        Drag::Move(id) => {
            let from = locate(&body, id, None, 0)?;
            if (from.parent, from.child) == (l.parent, l.child) && from.at < l.at { l.at -= 1; }
            remove(&mut body, id)?
        }
    };
    let id = n.id;
    let dst = list(&mut body, l)?;
    dst.insert(l.at.min(dst.len()), n);
    p.programs[prog].body = body;
    Some(id)
}

pub struct View<'a> { pub selected: Option<u64>, pub running: Option<u64>, pub bad: Option<u64>, pub edits: &'a mut Vec<Edit>, pub locked: bool }

fn gap(ui: &mut Ui, v: &mut View, l: Loc, empty: bool) {
    let h = if empty { 24.0 } else { 2.0 };
    let (r, resp) = ui.allocate_exact_size(vec2(ui.available_width(), h), Sense::hover());
    if empty { ui.painter().text(r.left_center() + vec2(8.0, 0.0), Align2::LEFT_CENTER, "drop blocks here", FontId::proportional(12.0), Color32::from_gray(125)); }
    if v.locked { return; }
    if resp.dnd_hover_payload::<Drag>().is_some() { ui.painter().rect_filled(r, 3.0, Color32::from_rgb(255, 205, 80)); }
    if let Some(d) = resp.dnd_release_payload::<Drag>() { v.edits.push(Edit::Insert(l, (*d).clone())); }
}

pub fn blocks(ui: &mut Ui, v: &mut View, b: &[Node], parent: Option<u64>, child: usize) {
    if b.is_empty() { return gap(ui, v, Loc { parent, child, at: 0 }, true); }
    for (at, n) in b.iter().enumerate() {
        gap(ui, v, Loc { parent, child, at }, false);
        let (r, _) = ui.allocate_exact_size(vec2(ui.available_width(), 26.0), Sense::hover());
        let resp = ui.interact(r, ui.scope_id().with(("block", n.id)), Sense::click_and_drag());
        let base = colour(&n.cmd);
        let fill = if !n.enabled { Color32::from_gray(52) } else if resp.hovered() { base.gamma_multiply(1.2) } else { base };
        let p = ui.painter();
        p.rect_filled(r, 5.0, fill);
        let edge = if v.running == Some(n.id) { Some(Color32::from_rgb(110, 240, 130)) } else if v.bad == Some(n.id) { Some(Color32::from_rgb(255, 90, 80)) }
            else if v.selected == Some(n.id) { Some(Color32::WHITE) } else { None };
        if let Some(c) = edge { p.rect_stroke(r, 5.0, Stroke::new(2.0, c), StrokeKind::Inside); }
        let dot = r.left_center() + vec2(11.0, 0.0);
        if n.breakpoint { p.circle_filled(dot, 5.0, Color32::from_rgb(255, 70, 70)); } else { p.circle_stroke(dot, 4.0, Stroke::new(1.0, Color32::from_white_alpha(60))); }
        let clip = p.with_clip_rect(r.shrink(3.0));
        clip.text(r.left_center() + vec2(23.0, 0.0), Align2::LEFT_CENTER, describe(&n.cmd), FontId::proportional(13.5), if n.enabled { Color32::WHITE } else { Color32::from_gray(150) });
        if resp.clicked() {
            let on_dot = resp.interact_pointer_pos().is_some_and(|q| q.x < r.left() + 20.0);
            v.edits.push(if on_dot { Edit::Breakpoint(n.id) } else { Edit::Select(n.id) });
        }
        if !v.locked {
            resp.dnd_set_drag_payload(Drag::Move(n.id));
            // Upper half: before this block. Lower half: after it, or first inside a container.
            let low = ui.ctx().pointer_latest_pos().is_some_and(|q| q.y > r.center().y);
            let inside = low && !children(&n.cmd).is_empty();
            let l = if inside { Loc { parent: Some(n.id), child: 0, at: 0 } } else { Loc { parent, child, at: at + low as usize } };
            if resp.dnd_hover_payload::<Drag>().is_some() {
                let y = if low { r.bottom() + 3.0 } else { r.top() - 3.0 };
                ui.painter().hline(r.left() + if inside { 16.0 } else { 0.0 }..=r.right(), y, Stroke::new(3.0, Color32::from_rgb(255, 205, 80)));
            }
            if let Some(d) = resp.dnd_release_payload::<Drag>() { v.edits.push(Edit::Insert(l, (*d).clone())); }
        }
        let kids = children(&n.cmd);
        for (k, c) in kids.iter().enumerate() {
            if k == 1 { ui.label(egui::RichText::new("ELSE").small().color(Color32::from_rgb(230, 160, 90))); }
            let top = ui.cursor().top();
            ui.indent((n.id, k), |ui| blocks(ui, v, c, Some(n.id), k));
            let x = r.left() + 4.0;
            ui.painter().line_segment([egui::pos2(x, top), egui::pos2(x, ui.min_rect().bottom())], Stroke::new(3.0, base));
        }
    }
    gap(ui, v, Loc { parent, child, at: b.len() }, false);
}
