//! The controller picture with a binding menu next to every input.
use crate::gamepad::{Does, Drives, Family, Input, Layer, PadConfig, PadState};
use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Sense, Shape, Stroke, TextureHandle, Ui, pos2, vec2};

/// Everything below is placed on a canvas of this size.
const CANVAS: egui::Vec2 = vec2(1258.0, 768.0);

const BOX: Color32 = Color32::from_rgb(0x22, 0x26, 0x2f);
const BADGE: Color32 = Color32::from_rgb(0x3a, 0x40, 0x4c);
const LEADER: Color32 = Color32::from_rgb(0x6d, 0x77, 0x87);
const TEXT: Color32 = Color32::from_rgb(0xe8, 0xe9, 0xed);
const MUTED: Color32 = Color32::from_rgb(0x9a, 0xa2, 0xaf);
const LIVE: Color32 = Color32::from_rgb(0xf2, 0xc2, 0x30);
const BUTTON: Color32 = Color32::from_rgb(0xb4, 0x92, 0xf5);
const TRIGGER: Color32 = Color32::from_rgb(0x4f, 0xbf, 0x7a);
const SIDEWAYS: Color32 = Color32::from_rgb(0xf0, 0x9a, 0x38);
const UPDOWN: Color32 = Color32::from_rgb(0x5a, 0xa5, 0xff);

#[derive(Clone, Copy, PartialEq)]
enum Key {
    Button(Input),
    /// Left ↔, left ↕, right ↔, right ↕
    Stick(usize),
}

/// One binding menu.
struct Slot {
    key: Key,
    /// Left, top, width.
    at: [f32; 3],
    /// Shown in front of the function when the badge does not say it.
    name: &'static str,
    badge: Option<(&'static str, [f32; 2])>,
    /// Line from the badge to the input: corners, then the end point.
    line: Vec<[f32; 2]>,
    /// The line ends this far from the input's centre, so that it does not cover the symbol.
    gap: f32,
}

/// Where things are on a picture that is 1000 units wide.
struct Art {
    png: &'static [u8],
    left: f32,
    top: f32,
    width: f32,
    /// Centre and radius of the stick caps.
    sticks: [[f32; 2]; 2],
    cap: f32,
    /// Left trigger: centre x and bottom edge, hidden behind the picture. The right one is mirrored.
    trigger: [f32; 2],
}

impl Art {
    fn new(f: Family) -> Self {
        let (png, left, top, width, sticks, cap, trigger): (&[u8], _, _, _, _, _, _) = match f {
            Family::DualSense => (
                include_bytes!("../../assets/controllers/dualsense.png"),
                229.0,
                140.0,
                800.0,
                [[337.0, 410.0], [663.0, 410.0]],
                50.0,
                [180.0, 80.0],
            ),
            Family::DualShock4 => (
                include_bytes!("../../assets/controllers/dualshock4.png"),
                229.0,
                140.0,
                800.0,
                [[346.0, 389.0], [654.0, 389.0]],
                52.0,
                [200.0, 42.0],
            ),
            Family::Xbox => (
                include_bytes!("../../assets/controllers/xbox.png"),
                249.0,
                125.0,
                760.0,
                [[231.0, 273.0], [636.0, 421.0]],
                54.0,
                [235.0, 24.0],
            ),
            Family::SwitchPro => (
                include_bytes!("../../assets/controllers/switch_pro.png"),
                309.0,
                135.0,
                640.0,
                [[225.0, 231.0], [630.0, 371.0]],
                54.0,
                [240.0, 30.0],
            ),
        };
        Self { png, left, top, width, sticks, cap, trigger }
    }
    fn at(&self, [x, y]: [f32; 2]) -> [f32; 2] {
        let k = self.width / 1000.0;
        [self.left + x * k, self.top + y * k]
    }
}

/// Straight out from the badge at the side, then diagonally to the input.
fn from_side(b: [f32; 2], to: [f32; 2]) -> Vec<[f32; 2]> {
    let bend = (to[1] - b[1]).abs().min((to[0] - b[0]).abs());
    vec![[to[0] + bend * (b[0] - to[0]).signum(), b[1]], to]
}

/// Diagonally from the badge above or below, then straight to the input.
fn from_end(b: [f32; 2], to: [f32; 2]) -> Vec<[f32; 2]> {
    let bend = (to[0] - b[0]).abs().min((to[1] - b[1]).abs());
    vec![[to[0], b[1] + bend * (to[1] - b[1]).signum()], to]
}

fn slots(f: Family, art: &Art) -> Vec<Slot> {
    use Input::*;
    let ps = matches!(f, Family::DualSense | Family::DualShock4);
    let switch = f == Family::SwitchPro;
    let mut v = Vec::new();
    let scale = art.width / 1000.0;
    let mut add = |key, at, name, badge, line| {
        let gap = scale
            * match key {
                Key::Button(North | East | South | West) => 34.0,
                Key::Button(L3 | R3) => art.cap,
                Key::Button(Select | Start | Guide | Misc) if !ps => 24.0,
                Key::Button(Select | Start | Guide) => 18.0,
                _ => 0.0,
            };
        v.push(Slot { key, at, name, badge, line, gap });
    };
    let b = Key::Button;

    // Triggers and shoulders.
    let [tx, ty] = art.trigger;
    let trigger = [art.at([tx, ty]), art.at([1000.0 - tx, ty])].map(|[x, y]| [x, y - 26.0]);
    let shoulder = match f {
        Family::DualSense => [178.0, 105.0],
        Family::DualShock4 => [200.0, 85.0],
        Family::Xbox => [205.0, 85.0],
        Family::SwitchPro => [215.0, 55.0],
    };
    let shoulder = [art.at(shoulder), art.at([1000.0 - shoulder[0], shoulder[1]])];
    let names = match f {
        Family::DualSense | Family::DualShock4 => ["L2", "R2", "L1", "R1"],
        Family::Xbox => ["LT", "RT", "LB", "RB"],
        Family::SwitchPro => ["ZL", "ZR", "L", "R"],
    };
    let (l2, r2, l1, r1) = ([195.0, 120.0], [1049.0, 120.0], [195.0, 209.0], [1049.0, 211.0]);
    if ps {
        add(b(L2), [54.0, 105.0, 109.0], "Full", Some((names[0], l2)), from_side(l2, trigger[0]));
        add(b(R2), [1078.0, 105.0, 109.0], "Full", Some((names[1], r2)), from_side(r2, trigger[1]));
        add(b(L2Pull), [137.0, 58.0, 116.0], "Pull", None, vec![]);
        add(b(R2Pull), [992.0, 58.0, 116.0], "Pull", None, vec![]);
    } else {
        add(b(L2Pull), [137.0, 58.0, 116.0], "", Some((names[0], l2)), from_side(l2, trigger[0]));
        add(b(R2Pull), [992.0, 58.0, 116.0], "", Some((names[1], r2)), from_side(r2, trigger[1]));
    }
    add(b(L1), [54.0, 194.0, 109.0], "", Some((names[2], l1)), from_side(l1, shoulder[0]));
    add(b(R1), [1078.0, 196.0, 109.0], "", Some((names[3], r1)), from_side(r1, shoulder[1]));

    // Face buttons: top, right, then left and bottom in the order that keeps the lines apart.
    let face = match f {
        Family::DualSense => [[824.0, 230.0], [898.0, 291.0], [746.0, 294.0], [820.0, 354.0]],
        Family::DualShock4 => [[801.0, 210.0], [873.0, 273.0], [730.0, 272.0], [801.0, 334.0]],
        Family::Xbox => [[770.0, 203.0], [838.0, 266.0], [697.0, 273.0], [768.0, 335.0]],
        Family::SwitchPro => [[762.0, 163.0], [841.0, 232.0], [685.0, 232.0], [764.0, 301.0]],
    }
    .map(|p| art.at(p));
    let west = face[2];
    let mut add_face = |i: Input, y: f32, name, line: Option<Vec<[f32; 2]>>, to| {
        let p = [1082.0, y];
        add(b(i), [1108.0, y - 15.0, 109.0], "", Some((name, p)), line.unwrap_or_else(|| from_side(p, to)));
    };
    if ps {
        add_face(North, 311.0, "△", None, face[0]);
        add_face(East, 368.0, "○", None, face[1]);
        // Between the circle and the cross.
        let mid = [(face[1][0] + face[3][0]) / 2.0, (face[1][1] + face[3][1]) / 2.0];
        let line = vec![[mid[0] + 429.0 - mid[1], 429.0], [mid[0] + west[1] - mid[1], west[1]], west];
        add_face(West, 429.0, "□", Some(line), west);
        add_face(South, 485.0, "×", None, face[3]);
    } else {
        let n = if switch { ["X", "A", "B", "Y"] } else { ["Y", "B", "A", "X"] };
        add_face(North, 255.0, n[0], None, face[0]);
        add_face(East, 300.0, n[1], None, face[1]);
        add_face(South, 387.0, n[2], None, face[3]);
        // Down between the bottom button and the right stick.
        let start = west[1] + if switch { 35.0 } else { 68.0 };
        add_face(West, 469.0, n[3], Some(vec![[west[0] + 469.0 - start, 469.0], [west[0], start], west]), west);
    }

    // Middle buttons.
    let end = |p, to| from_end(p, art.at(to));
    match f {
        Family::DualSense | Family::DualShock4 => {
            let ds4 = f == Family::DualShock4;
            let (create, options) =
                if ds4 { ([302.0, 184.0], [698.0, 184.0]) } else { ([257.0, 196.0], [744.0, 196.0]) };
            let (c, t, o) = ([447.0, 85.0], [545.0, 85.0], [723.0, 85.0]);
            let name = if ds4 { "SHARE" } else { "CREATE" };
            add(b(Select), [395.0, 12.0, 98.0], "", Some((name, c)), end(c, create));
            add(b(Touchpad), [500.0, 12.0, 98.0], "", Some(("TOUCH", t)), end(t, [395.0, 150.0]));
            add(b(Start), [674.0, 12.0, 98.0], "", Some(("OPTIONS", o)), end(o, options));
            let p = [629.0, 603.0];
            let home = if ds4 { [500.0, 374.0] } else { [502.0, 390.0] };
            add(b(Guide), [582.0, 676.0, 94.0], "", Some(("PS", p)), end(p, home));
            if !ds4 {
                add(b(Misc), [582.0, 713.0, 94.0], "Mute", None, vec![]);
            }
        }
        Family::Xbox | Family::SwitchPro => {
            let (names, spots) = if switch {
                (["−", "HOME", "+", "CAPT"], [[378.0, 157.0], [570.0, 232.0], [622.0, 157.0], [430.0, 232.0]])
            } else {
                (["VIEW", "XBOX", "MENU", "SHARE"], [[423.0, 274.0], [499.0, 173.0], [576.0, 274.0], [499.0, 329.0]])
            };
            let x = [543.0, 629.0, 715.0];
            for (i, input) in [Select, Guide, Start].into_iter().enumerate() {
                let left = [486.0, 582.0, 678.0][i];
                add(b(input), [left, 12.0, 92.0], "", Some((names[i], [x[i], 82.0])), end([x[i], 82.0], spots[i]));
            }
            let p = [629.0, 603.0];
            add(b(Misc), [582.0, 676.0, 94.0], "", Some((names[3], p)), end(p, spots[3]));
        }
    }

    // Sticks and D-pad.
    let (lx, rx, l, r) = if ps { (416.0, 683.0, 489.0, 762.0) } else { (347.0, 683.0, 419.0, 740.0) };
    for (side, left, badge) in [(0, lx, l), (1, rx, r)] {
        let n = [["LX", "LY", "L3"], ["RX", "RY", "R3"]][side];
        add(Key::Stick(side * 2), [left, 637.0, 98.0], n[0], None, vec![]);
        add(Key::Stick(side * 2 + 1), [left + 104.0, 637.0, 98.0], n[1], None, vec![]);
        let p = [badge, 603.0];
        let line = end(p, art.sticks[side]);
        add(b([L3, R3][side]), [left + 52.0, 676.0, 98.0], n[2], Some((["L", "R"][side], p)), line);
    }
    let pad = match f {
        Family::DualSense => [125.0, 296.0],
        Family::DualShock4 => [150.0, 273.0],
        Family::Xbox => [363.0, 466.0],
        Family::SwitchPro => [347.0, 421.0],
    };
    let order = if ps {
        [(Up, "↑"), (Left, "←"), (Right, "→"), (Down, "↓")]
    } else {
        [(Left, "←"), (Up, "↑"), (Down, "↓"), (Right, "→")]
    };
    for (i, (input, name)) in order.into_iter().enumerate() {
        let n = i as f32;
        let at = if ps { [16.0, 268.0 + 34.0 * n, 110.0] } else { [347.0 + 97.0 * n, 713.0, 92.0] };
        let p = if ps { [154.0, 332.0] } else { [539.0, 603.0] };
        let line = if ps { from_side(p, art.at(pad)) } else { end(p, pad) };
        let first = i == 0;
        add(b(input), at, name, first.then_some(("✚", p)), if first { line } else { vec![] });
    }
    v
}

/// End the line where it first comes within `gap` of its end point.
fn stop_short(points: &mut Vec<Pos2>, gap: f32) {
    let centre = points[points.len() - 1];
    for i in 1..points.len() {
        let (a, d) = (points[i - 1], points[i] - points[i - 1]);
        let (len, to) = (d.length(), centre - a);
        if len < 1e-3 {
            continue;
        }
        let along = to.dot(d) / len;
        let off2 = to.length_sq() - along * along;
        let t = along - (gap * gap - off2).max(0.0).sqrt();
        if off2 <= gap * gap + 1e-3 && (0.0..=len + 1e-3).contains(&t) {
            points[i] = a + d * (t / len);
            points.truncate(i + 1);
            return;
        }
    }
}

/// Symbols that the font does not have or that look better drawn.
fn is_drawn(s: &str) -> bool {
    ["△", "○", "□", "×", "↑", "↓", "←", "→", "✚"].contains(&s)
}

fn draw_symbol(p: &egui::Painter, s: &str, c: Pos2, r: f32, color: Color32) {
    let line = Stroke::new((r * 0.25).max(1.2), color);
    let triangle = |d: egui::Vec2| {
        let side = d.rot90();
        vec![c + d * r, c - d * r * 0.7 + side * r, c - d * r * 0.7 - side * r]
    };
    let arrow = |d| p.add(Shape::convex_polygon(triangle(d), color, Stroke::NONE));
    match s {
        "△" => _ = p.add(Shape::closed_line(triangle(vec2(0.0, -1.0)), line)),
        "○" => _ = p.circle_stroke(c, r, line),
        "□" => _ = p.rect_stroke(Rect::from_center_size(c, vec2(1.8, 1.8) * r), 0.0, line, egui::StrokeKind::Middle),
        "×" => {
            for d in [vec2(0.8, 0.8), vec2(0.8, -0.8)] {
                p.line_segment([c - d * r, c + d * r], line);
            }
        }
        "✚" => {
            for size in [vec2(2.0, 0.7), vec2(0.7, 2.0)] {
                p.rect_filled(Rect::from_center_size(c, size * r), 1.0, color);
            }
        }
        "↑" => _ = arrow(vec2(0.0, -1.0)),
        "↓" => _ = arrow(vec2(0.0, 1.0)),
        "←" => _ = arrow(vec2(-1.0, 0.0)),
        _ => _ = arrow(vec2(1.0, 0.0)),
    }
}

#[derive(Default)]
pub struct PadView {
    texture: Option<(Family, TextureHandle)>,
    /// Which functions of the sticks are shown.
    pub layer: Layer,
}

impl PadView {
    fn texture(&mut self, ui: &Ui, f: Family, art: &Art) -> Option<TextureHandle> {
        if self.texture.as_ref().is_none_or(|(g, _)| *g != f) {
            let img = image::load_from_memory(art.png).ok()?.to_rgba8();
            let size = [img.width() as usize, img.height() as usize];
            let img = egui::ColorImage::from_rgba_unmultiplied(size, &img);
            let options = egui::TextureOptions::LINEAR.with_mipmap_mode(Some(egui::TextureFilter::Linear));
            self.texture = Some((f, ui.ctx().load_texture("controller", img, options)));
        }
        self.texture.as_ref().map(|(_, t)| t.clone())
    }

    /// `layer`: whose stick functions to show and edit.
    pub fn show(&mut self, ui: &mut Ui, cfg: &mut PadConfig, state: Option<&PadState>, layer: Layer) {
        let family = state.map(|s| s.family).unwrap_or_default();
        let nothing = PadState::default();
        let s = state.unwrap_or(&nothing);
        let art = Art::new(family);
        let area = ui.available_rect_before_wrap().shrink(6.0);
        let k = (area.width() / CANVAS.x).min(area.height() / CANVAS.y);
        let canvas = Align2::CENTER_CENTER.align_size_within_rect(CANVAS * k, area);
        let at = |[x, y]: [f32; 2]| -> Pos2 { canvas.min + vec2(x, y) * k };
        let font = |size: f32| FontId::proportional((size * k).max(9.5));
        let p = ui.painter().clone();

        // Triggers fill up as they are pulled.
        for (side, pull) in s.triggers.iter().enumerate() {
            let [x, y] = art.trigger;
            let bottom = at(art.at([if side == 0 { x } else { 1000.0 - x }, y]));
            let r = Rect::from_min_max(bottom - vec2(44.0, 52.0) * k, bottom + vec2(44.0, 12.0) * k);
            let round = egui::CornerRadius { nw: (26.0 * k) as u8, ne: (26.0 * k) as u8, sw: 0, se: 0 };
            p.rect(r, round, BADGE, Stroke::new(1.5, LEADER), egui::StrokeKind::Inside);
            let level = r.bottom() - r.height() * *pull as f32;
            let full = Rect::from_min_max(pos2(r.left(), level), r.max);
            p.with_clip_rect(full.intersect(p.clip_rect())).rect_filled(r, round, TRIGGER);
        }
        if let Some(t) = self.texture(ui, family, &art) {
            let size = t.resolution_vec2();
            let r = Rect::from_min_size(at([art.left, art.top]), vec2(1.0, size.y / size.x) * art.width * k);
            p.image(t.id(), r, Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)), Color32::WHITE);
        }
        for side in 0..2 {
            let v = vec2(s.sticks[side * 2] as f32, -s.sticks[side * 2 + 1] as f32);
            let radius = art.cap * art.width / 1000.0 * k;
            let c = at(art.at(art.sticks[side])) + v * radius * 0.35;
            let pressed = s.down.contains(&[Input::L3, Input::R3][side]);
            p.circle(
                c,
                radius,
                Color32::from_rgb(0x3b, 0x3d, 0x42),
                Stroke::new(1.5, if pressed { LIVE } else { LEADER }),
            );
            p.circle_stroke(c, radius * 0.72, Stroke::new(1.0, LEADER));
            for (dir, color) in [(vec2(1.0, 0.0), SIDEWAYS), (vec2(0.0, 1.0), UPDOWN)] {
                for d in [dir, -dir] {
                    let (tip, side) = (c + d * radius * 0.6, d.rot90() * radius * 0.14);
                    p.line_segment([c, tip], Stroke::new(2.5 * k, color));
                    let base = tip - d * radius * 0.2;
                    p.add(Shape::convex_polygon(vec![tip, base + side, base - side], color, Stroke::NONE));
                }
            }
        }

        let slots = slots(family, &art);
        let live = |slot: &Slot| match slot.key {
            Key::Button(Input::L2Pull) => s.triggers[0] > 0.15,
            Key::Button(Input::R2Pull) => s.triggers[1] > 0.15,
            Key::Button(i) => s.pressed(i),
            Key::Stick(i) => s.sticks[i].abs() > 0.15,
        };
        // All lines first, so that no line covers a badge.
        for slot in slots.iter().filter(|s| !s.line.is_empty()) {
            let Some((_, from)) = slot.badge else { continue };
            let color = if live(slot) { LIVE } else { LEADER };
            let mut points: Vec<Pos2> = std::iter::once(from).chain(slot.line.iter().copied()).map(at).collect();
            stop_short(&mut points, slot.gap * k);
            let end = points[points.len() - 1];
            // Readable on the white and on the black controllers.
            p.add(Shape::line(points.clone(), Stroke::new(4.0 * k, Color32::from_black_alpha(150))));
            p.add(Shape::line(points, Stroke::new(2.0 * k, color)));
            p.circle(end, 4.5 * k, Color32::WHITE, Stroke::new(2.0 * k, color));
        }
        for slot in &slots {
            if let Some((text, c)) = slot.badge {
                let drawn = is_drawn(text);
                let galley = p.layout_no_wrap(if drawn { "" } else { text }.into(), font(14.0), TEXT);
                let size = vec2((galley.size().x + 14.0 * k).max(30.0 * k), 30.0 * k);
                let r = Rect::from_center_size(at(c), size);
                let stroke = Stroke::new(1.0, if live(slot) { LIVE } else { LEADER });
                p.rect(r, 8.0 * k, BADGE, stroke, egui::StrokeKind::Inside);
                if drawn {
                    draw_symbol(&p, text, r.center(), 8.0 * k, TEXT);
                } else {
                    p.galley(r.center() - galley.size() / 2.0, galley, TEXT);
                }
            }
            self.menu(ui, cfg, slot, layer, live(slot), at([slot.at[0], slot.at[1]]), k);
        }
    }

    fn menu(&self, ui: &mut Ui, cfg: &mut PadConfig, slot: &Slot, layer: Layer, live: bool, min: Pos2, k: f32) {
        let (color, label) = match slot.key {
            Key::Button(i) => {
                let color = if matches!(i, Input::L2Pull | Input::R2Pull) { TRIGGER } else { BUTTON };
                (color, cfg.button(i).label())
            }
            Key::Stick(i) => {
                let st = cfg.sticks[layer as usize][i];
                let color = if i % 2 == 0 { SIDEWAYS } else { UPDOWN };
                (color, format!("{}{}", if st.invert { "−" } else { "" }, st.to.label()))
            }
        };
        let rect = Rect::from_min_size(min, vec2(slot.at[2], 30.0) * k);
        let id = ui.scope_id().with(("slot", slot.at[0] as i32, slot.at[1] as i32));
        let resp = ui.interact(rect, id, Sense::click()).on_hover_cursor(egui::CursorIcon::PointingHand);
        let p = ui.painter();
        let edge = if live { LIVE } else { color };
        let fill = if resp.hovered() { BADGE } else { BOX };
        p.rect(rect, 6.0 * k, fill, Stroke::new(if live { 2.5 } else { 1.5 }, edge), egui::StrokeKind::Inside);
        let font = FontId::proportional((13.0 * k).max(9.5));
        let mut x = rect.left() + 8.0 * k;
        if is_drawn(slot.name) {
            draw_symbol(p, slot.name, pos2(x + 5.0 * k, rect.center().y), 5.0 * k, MUTED);
            x += 18.0 * k;
        } else if !slot.name.is_empty() {
            x = p.text(pos2(x, rect.center().y), Align2::LEFT_CENTER, slot.name, font.clone(), MUTED).right() + 6.0 * k;
        }
        p.text(pos2(x, rect.center().y), Align2::LEFT_CENTER, &label, font, if label == "–" { MUTED } else { color });
        let (c, d) = (pos2(rect.right() - 10.0 * k, rect.center().y), 3.5 * k);
        p.add(Shape::convex_polygon(
            vec![c + vec2(-d, -d * 0.6), c + vec2(d, -d * 0.6), c + vec2(0.0, d * 0.8)],
            edge,
            Stroke::NONE,
        ));

        egui::Popup::menu(&resp).show(|ui| {
            ui.set_min_width(110.0);
            match slot.key {
                Key::Button(i) => {
                    // Two columns, so that the list fits next to every box.
                    egui::Grid::new("functions").show(ui, |ui| {
                        for (n, d) in Does::all().into_iter().enumerate() {
                            let text = if d == Does::Nothing { "Nothing".into() } else { d.label() };
                            if ui.selectable_label(cfg.button(i) == d, text).clicked() {
                                cfg.buttons.insert(i, d);
                            }
                            // "Nothing" has a row of its own, then + and − sit side by side.
                            if n % 2 == 0 {
                                ui.end_row();
                            }
                        }
                    });
                }
                Key::Stick(i) => {
                    let st = &mut cfg.sticks[layer as usize][i];
                    for to in Drives::all(layer) {
                        let text = if to == Drives::Nothing { "Nothing" } else { to.label() };
                        ui.selectable_value(&mut st.to, to, text);
                    }
                    ui.separator();
                    ui.checkbox(&mut st.invert, "Invert");
                }
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_input_has_exactly_one_menu_and_none_overlap() {
        use Input::*;
        for f in [Family::DualSense, Family::DualShock4, Family::Xbox, Family::SwitchPro] {
            let s = slots(f, &Art::new(f));
            for i in [
                South, East, West, North, L1, R1, L2Pull, R2Pull, L2, R2, Select, Start, Guide, L3, R3, Up, Down, Left,
                Right, Touchpad, Misc,
            ] {
                let n = s.iter().filter(|s| s.key == Key::Button(i)).count();
                assert_eq!(n, f.has(i) as usize, "{f:?} {i:?}");
            }
            for i in 0..4 {
                assert_eq!(s.iter().filter(|s| s.key == Key::Stick(i)).count(), 1);
            }
            let rects: Vec<Rect> =
                s.iter().map(|s| Rect::from_min_size(pos2(s.at[0], s.at[1]), vec2(s.at[2], 30.0))).collect();
            for (i, a) in rects.iter().enumerate() {
                assert!(Rect::from_min_size(Pos2::ZERO, CANVAS).contains_rect(*a), "{f:?} {a:?}");
                assert!(rects[i + 1..].iter().all(|b| !a.intersects(*b)), "{f:?} {a:?}");
            }
        }
    }

    /// Feeds one frame and returns where each text was drawn.
    fn frame(
        ctx: &egui::Context,
        v: &mut PadView,
        c: &mut PadConfig,
        s: &PadState,
        events: Vec<egui::Event>,
    ) -> Vec<(String, Pos2)> {
        let screen = Rect::from_min_size(Pos2::ZERO, CANVAS + vec2(60.0, 60.0));
        let input = egui::RawInput { screen_rect: Some(screen), events, ..Default::default() };
        let mut out = ctx.run_ui(input, |ui| v.show(ui, c, Some(s), Layer::Position));
        out.textures_delta.clear();
        let mut texts = vec![];
        for shape in out.shapes {
            if let Shape::Text(t) = shape.shape {
                texts.push((t.galley.text().to_owned(), t.pos + t.galley.size() / 2.0));
            }
        }
        texts
    }

    #[test]
    fn a_menu_changes_the_binding() {
        let (ctx, mut v, mut c) = (egui::Context::default(), PadView::default(), PadConfig::default());
        let s = PadState { family: Family::DualSense, ..Default::default() };
        let mut run = |c: &mut PadConfig, e| frame(&ctx, &mut v, c, &s, e);
        let mut click = |c: &mut PadConfig, text: &str| {
            run(c, vec![]);
            let texts = run(c, vec![]);
            let pos = texts.iter().rfind(|(t, _)| t == text).unwrap_or_else(|| panic!("no {text} in {texts:?}")).1;
            for pressed in [true, false] {
                let button = egui::PointerButton::Primary;
                let press = egui::Event::PointerButton { pos, button, pressed, modifiers: Default::default() };
                run(c, vec![egui::Event::PointerMoved(pos), press]);
            }
        };
        click(&mut c, "Angle hold");
        click(&mut c, "Za−");
        assert_eq!(c.button(Input::R1), Does::Jog(5, false));
        click(&mut c, "LX");
        click(&mut c, "Invert");
        assert!(c.sticks[0][0].invert);
    }
}
