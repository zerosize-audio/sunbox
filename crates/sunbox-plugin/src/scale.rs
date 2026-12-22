//! Scalable 1280 × 960 logical canvas & aspect-locked bottom-right resize grip,
//! built directly on `zerosize_ui::metrics` and `zerosize_ui::Skin`.

#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::cast_sign_loss
)]

use nih_plug_egui::EguiState;
use nih_plug_egui::egui::{self, CursorIcon, Id, Pos2, Rect, Sense, Stroke, Ui, Vec2};
use zerosize_ui::{Skin, metrics};

pub const MIN_SCALE: f32 = 0.5;
pub const MAX_SCALE: f32 = 1.6;
/// Default host window scale (`0.625` -> `800 × 600` logical points).
pub const DEFAULT_SCALE: f32 = 0.625;
const GRIP: f32 = 22.0;

#[must_use]
pub fn size_for(scale: f32) -> (u32, u32) {
    let s = scale.clamp(MIN_SCALE, MAX_SCALE);
    (
        (metrics::CANVAS_W * s).round() as u32,
        (metrics::CANVAS_H * s).round() as u32,
    )
}

#[must_use]
pub fn fit(window: (u32, u32)) -> f32 {
    let sx = window.0 as f32 / metrics::CANVAS_W;
    let sy = window.1 as f32 / metrics::CANVAS_H;
    sx.min(sy).max(0.1)
}

pub fn apply_zoom(ctx: &egui::Context, state: &EguiState) {
    let zoom = fit(state.size());
    if (ctx.zoom_factor() - zoom).abs() > 1e-4 {
        ctx.options_mut(|o| o.zoom_factor = zoom);
        ctx.request_discard("window scale changed");
    }
}

pub fn configure(ctx: &egui::Context) {
    ctx.options_mut(|o| o.zoom_with_keyboard = false);
}

fn pass_zoom(ctx: &egui::Context) -> f32 {
    let ppp = ctx.input(|i| i.pixels_per_point);
    match ctx.input(|i| i.viewport().native_pixels_per_point) {
        Some(native) if native > 0.0 => (ppp / native).max(0.1),
        _ => (ppp / ctx.zoom_factor().max(0.1)).max(0.1),
    }
}

/// Draw the subtle 3-stroke diagonal resize grip in the bottom-right corner using the active
/// `zerosize_ui::Skin`. Double-clicking the grip resets the window to `DEFAULT_SCALE` (`800 × 600`).
pub fn grip(ui: &mut Ui, state: &EguiState) {
    let skin = Skin::current(ui.ctx());
    let w = metrics::CANVAS_W;
    let h = metrics::CANVAS_H;
    let rect = Rect::from_min_size(Pos2::new(w - GRIP, h - GRIP), Vec2::splat(GRIP));
    let id = Id::new("zs_resize_grip");
    let r = ui.interact(rect, id, Sense::click_and_drag());

    let color = if r.hovered() || r.dragged() {
        skin.ink_2()
    } else {
        skin.line_hi()
    };
    let stroke = Stroke::new(1.1_f32, color);
    let corner = Pos2::new(w - 14.0, h - 14.0);
    for d in [4.0_f32, 8.0, 12.0] {
        ui.painter().line_segment(
            [
                Pos2::new(corner.x - d, corner.y),
                Pos2::new(corner.x, corner.y - d),
            ],
            stroke,
        );
    }

    if r.hovered() || r.dragged() {
        ui.ctx().set_cursor_icon(CursorIcon::ResizeNwSe);
    }
    if r.double_clicked() {
        state.set_requested_size(size_for(DEFAULT_SCALE));
        return;
    }
    if r.dragged()
        && let Some(pos) = ui.ctx().pointer_latest_pos()
    {
        let zoom = pass_zoom(ui.ctx());
        let px = pos.x * zoom;
        let py = pos.y * zoom;
        let s = (px / w).max(py / h).clamp(MIN_SCALE, MAX_SCALE);
        state.set_requested_size(size_for(s));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_size_and_fit_roundtrip() {
        assert_eq!(size_for(DEFAULT_SCALE), (800, 600));
        for s in [MIN_SCALE, DEFAULT_SCALE, 0.75, 1.0, 1.25, MAX_SCALE] {
            assert!((fit(size_for(s)) - s).abs() < 0.002);
        }
    }
}
