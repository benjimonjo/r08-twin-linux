//! The app's own window bar and edges, for windows without the desktop's title bar.
use eframe::egui::{self, Color32, CursorIcon, Rect, ResizeDirection, Sense, Stroke, Ui, ViewportCommand, pos2, vec2};

/// How close to the edge the pointer must be to resize the window.
const EDGE: f32 = 6.0;
const BUTTON: egui::Vec2 = vec2(34.0, 26.0);

#[derive(Clone, Copy, PartialEq)]
enum Icon {
    Minimise,
    Maximise,
    Restore,
    Close,
}

/// A window button with a drawn symbol, so that it does not depend on the font.
fn button(ui: &mut Ui, icon: Icon, tip: &str) -> bool {
    let (rect, resp) = ui.allocate_exact_size(BUTTON, Sense::click());
    let hot = resp.hovered();
    if hot {
        let fill =
            if icon == Icon::Close { Color32::from_rgb(0xc4, 0x2b, 0x1c) } else { Color32::from_white_alpha(24) };
        ui.painter().rect_filled(rect, 4.0, fill);
    }
    let color = if hot { Color32::WHITE } else { Color32::from_gray(200) };
    let (c, r, stroke) = (rect.center(), 5.0, Stroke::new(1.4, color));
    let p = ui.painter();
    match icon {
        Icon::Minimise => _ = p.line_segment([pos2(c.x - r, c.y + 3.0), pos2(c.x + r, c.y + 3.0)], stroke),
        Icon::Maximise => {
            _ = p.rect_stroke(Rect::from_center_size(c, vec2(2.0 * r, 2.0 * r)), 1.0, stroke, egui::StrokeKind::Middle)
        }
        Icon::Restore => {
            p.rect_stroke(
                Rect::from_center_size(c + vec2(-1.5, 1.5), vec2(8.0, 8.0)),
                1.0,
                stroke,
                egui::StrokeKind::Middle,
            );
            p.line_segment([pos2(c.x - 2.5, c.y - 5.5), pos2(c.x + 5.5, c.y - 5.5)], stroke);
            p.line_segment([pos2(c.x + 5.5, c.y - 5.5), pos2(c.x + 5.5, c.y + 2.5)], stroke);
        }
        Icon::Close => {
            p.line_segment([c + vec2(-r, -r), c + vec2(r, r)], stroke);
            p.line_segment([c + vec2(-r, r), c + vec2(r, -r)], stroke);
        }
    }
    resp.on_hover_text(tip).clicked()
}

/// The bar's background: drag to move the window, double-click to maximise. Call this first in the bar, with the
/// bar's whole rectangle, so that the widgets drawn on top of it get their clicks first.
pub fn drag_area(ui: &mut Ui, rect: Rect) {
    let resp = ui.interact(rect, ui.scope_id().with("drag-window"), Sense::click_and_drag());
    let maximised = ui.input(|i| i.viewport().maximized.unwrap_or(false));
    if resp.double_clicked() {
        ui.ctx().send_viewport_cmd(ViewportCommand::Maximized(!maximised));
    } else if resp.drag_started_by(egui::PointerButton::Primary) {
        ui.ctx().send_viewport_cmd(ViewportCommand::StartDrag);
    }
}

/// Minimise, maximise and close, from the right. Returns `true` if close was clicked.
pub fn window_buttons(ui: &mut Ui, can_maximise: bool) -> bool {
    ui.spacing_mut().item_spacing.x = 2.0;
    let close = button(ui, Icon::Close, "Close");
    if can_maximise {
        let maximised = ui.input(|i| i.viewport().maximized.unwrap_or(false));
        let (icon, tip) = if maximised { (Icon::Restore, "Restore") } else { (Icon::Maximise, "Maximise") };
        if button(ui, icon, tip) {
            ui.ctx().send_viewport_cmd(ViewportCommand::Maximized(!maximised));
        }
    }
    if button(ui, Icon::Minimise, "Minimise") {
        ui.ctx().send_viewport_cmd(ViewportCommand::Minimized(true));
    }
    close
}

/// Resize the window from its edges and corners, as the desktop's frame would. Call this once per frame, first.
pub fn resize_edges(ctx: &egui::Context) {
    let (rect, pos, pressed, maximised) = ctx.input(|i| {
        (i.viewport_rect(), i.pointer.hover_pos(), i.pointer.primary_pressed(), i.viewport().maximized.unwrap_or(false))
    });
    let Some(pos) = pos.filter(|_| !maximised) else { return };
    let (w, e, n, s) = (
        pos.x - rect.left() < EDGE,
        rect.right() - pos.x < EDGE,
        pos.y - rect.top() < EDGE,
        rect.bottom() - pos.y < EDGE,
    );
    let (dir, cursor) = match (n, s, w, e) {
        (true, _, true, _) => (ResizeDirection::NorthWest, CursorIcon::ResizeNorthWest),
        (true, _, _, true) => (ResizeDirection::NorthEast, CursorIcon::ResizeNorthEast),
        (_, true, true, _) => (ResizeDirection::SouthWest, CursorIcon::ResizeSouthWest),
        (_, true, _, true) => (ResizeDirection::SouthEast, CursorIcon::ResizeSouthEast),
        (true, ..) => (ResizeDirection::North, CursorIcon::ResizeNorth),
        (_, true, ..) => (ResizeDirection::South, CursorIcon::ResizeSouth),
        (_, _, true, _) => (ResizeDirection::West, CursorIcon::ResizeWest),
        (.., true) => (ResizeDirection::East, CursorIcon::ResizeEast),
        _ => return,
    };
    ctx.set_cursor_icon(cursor);
    if pressed {
        ctx.send_viewport_cmd(ViewportCommand::BeginResize(dir));
    }
}

/// A small cog, drawn, for the settings.
pub fn cog(ui: &mut Ui, tip: &str) -> bool {
    let (rect, resp) = ui.allocate_exact_size(BUTTON, Sense::click());
    if resp.hovered() {
        ui.painter().rect_filled(rect, 4.0, Color32::from_white_alpha(24));
    }
    let color = if resp.hovered() { Color32::WHITE } else { Color32::from_gray(200) };
    let (c, p) = (rect.center(), ui.painter());
    for i in 0..8 {
        let a = i as f32 * std::f32::consts::TAU / 8.0;
        let d = vec2(a.cos(), a.sin());
        p.line_segment([c + d * 5.0, c + d * 8.0], Stroke::new(2.6, color));
    }
    p.circle_stroke(c, 5.0, Stroke::new(2.0, color));
    p.circle_filled(c, 1.6, color);
    resp.on_hover_text(tip).clicked()
}
