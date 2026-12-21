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
    named(&resp, tip);
    resp.on_hover_text(tip).clicked()
}

/// Tell screen readers what a button is, when it shows a drawn symbol or one character instead of words.
pub fn named(resp: &egui::Response, name: &str) {
    let enabled = resp.enabled();
    resp.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, enabled, name));
}

/// How far the pointer moves with the button down before the window follows it.
const DRAG_START: f32 = 3.0;

/// The bar: drag it to move the window, double-click it to maximise. Call this after the bar's widgets, with the bar's
/// whole rectangle and the rectangle of its buttons. It reads the pointer itself instead of being a widget, so that no
/// layout inside the bar can take a press away from it.
pub fn drag_area(ui: &mut Ui, rect: Rect, buttons: Rect) {
    let id = ui.scope_id().with("drag-window");
    let (pos, pressed, down, released, double, maximised, window) = ui.input(|i| {
        (
            i.pointer.interact_pos(),
            i.pointer.primary_pressed(),
            i.pointer.primary_down(),
            i.pointer.primary_released(),
            i.pointer.button_double_clicked(egui::PointerButton::Primary),
            i.viewport().maximized.unwrap_or(false),
            i.viewport_rect(),
        )
    });
    let on_bar = |p: egui::Pos2| {
        rect.contains(p)
            && !buttons.contains(p)
            && (maximised || window.shrink(EDGE).contains(p))
            && ui.ctx().layer_id_at(p).is_none_or(|l| l == ui.layer_id())
    };
    let armed: Option<egui::Pos2> = ui.data(|d| d.get_temp(id));
    match pos {
        Some(p) if double && on_bar(p) => {
            ui.data_mut(|d| d.remove::<egui::Pos2>(id));
            ui.ctx().send_viewport_cmd(ViewportCommand::Maximized(!maximised));
        }
        Some(p) if pressed && on_bar(p) => ui.data_mut(|d| {
            d.insert_temp(id, p);
        }),
        Some(p) if down && armed.is_some_and(|a| a.distance(p) >= DRAG_START) => {
            ui.data_mut(|d| d.remove::<egui::Pos2>(id));
            ui.ctx().send_viewport_cmd(ViewportCommand::StartDrag);
        }
        _ if released || !down => ui.data_mut(|d| {
            d.remove::<egui::Pos2>(id);
        }),
        _ => {}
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
    named(&resp, tip);
    resp.on_hover_text(tip).clicked()
}

#[cfg(test)]
mod tests {
    use super::*;
    use egui::{Event, PointerButton, RawInput, pos2};

    /// A bar like the app's, with a wide empty middle, in a window 1200 wide. Returns the commands of each frame.
    fn run(frames: &[Vec<Event>]) -> Vec<Vec<ViewportCommand>> {
        let ctx = egui::Context::default();
        let mut out = vec![];
        for (n, events) in frames.iter().enumerate() {
            let input = RawInput {
                screen_rect: Some(Rect::from_min_size(pos2(0.0, 0.0), vec2(1200.0, 800.0))),
                events: events.clone(),
                time: Some(n as f64 * 0.016),
                ..Default::default()
            };
            let mut output = ctx.run_ui(input, |ui| {
                egui::Panel::top("bar").show(ui, |ui| {
                    let bar = ui.max_rect().expand(3.0);
                    let buttons = ui.horizontal(|ui| {
                        ui.add(egui::Label::new("R08 Twin").selectable(false));
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            window_buttons(ui, true);
                            let _ = ui.button("ABORT");
                            ui.min_rect()
                        })
                        .inner
                    });
                    drag_area(ui, bar, buttons.inner);
                });
            });
            output.textures_delta.clear();
            let cmds = output.viewport_output.values().flat_map(|v| v.commands.clone()).collect();
            out.push(cmds);
        }
        out
    }

    fn drag_from(x: f32, y: f32) -> Vec<Vec<ViewportCommand>> {
        let press = |pressed| Event::PointerButton {
            pos: pos2(x, y),
            button: PointerButton::Primary,
            pressed,
            modifiers: Default::default(),
        };
        run(&[
            vec![Event::PointerMoved(pos2(x, y))],
            vec![press(true)],
            vec![Event::PointerMoved(pos2(x + 2.0, y + 1.0))],
            vec![Event::PointerMoved(pos2(x + 20.0, y + 4.0))],
            vec![Event::PointerMoved(pos2(x + 40.0, y + 8.0))],
        ])
    }

    fn drags(x: f32, y: f32) -> bool {
        drag_from(x, y).iter().flatten().any(|c| *c == ViewportCommand::StartDrag)
    }

    #[test]
    fn the_whole_bar_moves_the_window_but_not_its_buttons() {
        for x in [30.0, 200.0, 450.0, 600.0, 800.0, 950.0] {
            assert!(drags(x, 12.0), "at x {x}");
        }
        assert!(!drags(1185.0, 12.0), "the close button");
        assert!(!drags(600.0, 400.0), "below the bar");
        assert!(!drags(600.0, 2.0), "the top edge resizes");
    }
}
