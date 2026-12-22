//! Shared `zerosize-ui` widget helpers for Sunbox pages.
//!
//! Every control delegates directly to `zerosize-ui` (`Knob`, `NumberField`, `Label`) so all
//! continuous and named-list controls inherit the kit's uniform gestures:
//! - Drag ↕ / → (Shift fine)
//! - Mouse wheel ±1
//! - `Alt/Option-click` reset to loaded program reference (`stored` / `default`)
//! - Double-click inline typed value / name-prefix entry via `zerosize_ui::entry`
//! - Accent (`skin.accent`) highlight whenever edited away from `stored`.

#![allow(clippy::too_many_arguments)]

use std::ops::RangeInclusive;

use nih_plug_egui::egui::{Align, Layout, Rect, Ui, UiBuilder, vec2};
use zerosize_ui::{Knob, KnobSize, Label, NumberField};

/// Places a child UI constrained to an exact logical canvas rectangle.
pub fn at(ui: &mut Ui, rect: Rect, add: impl FnOnce(&mut Ui)) {
    ui.scope_builder(UiBuilder::new().max_rect(rect), add);
}

/// Renders a `zerosize_ui::Knob` for a non-CC / deep Single patch parameter with full
/// `.stored(stored)` reference arc, Alt-click reset, and double-click `zerosize_ui::entry`.
/// Returns `true` when `value` changed.
pub fn deep_knob(
    ui: &mut Ui,
    value: &mut i32,
    range: RangeInclusive<i32>,
    stored: i32,
    label: &str,
    size: KnobSize,
    signed: bool,
    format: Option<&dyn Fn(i32) -> String>,
    salt: impl std::hash::Hash,
) -> bool {
    let mut knob = Knob::new(value, range)
        .label(label)
        .size(size)
        .stored(stored)
        .signed(signed)
        .id_salt(salt);
    if let Some(f) = format {
        knob = knob.format(f);
    }
    ui.add(knob).changed()
}

/// Captioned `zerosize_ui::NumberField` for formatted named/numeric parameters (drag ↕/→,
/// Shift fine, scroll wheel ±1, `Alt-click` reset to `stored`, double-click typed entry).
pub fn named_stepper(
    ui: &mut Ui,
    caption: &str,
    value: &mut i32,
    lo: i32,
    hi: i32,
    stored: i32,
    width: f32,
    format: &dyn Fn(i32) -> String,
    salt: impl std::hash::Hash,
) -> bool {
    let mut changed = false;

    ui.vertical(|ui| {
        ui.spacing_mut().item_spacing.y = 4.0;
        if !caption.is_empty() {
            ui.add(Label::caption(caption));
        }
        let edited = *value != stored;
        if ui
            .add(
                NumberField::new(value, lo..=hi, ("nf-stepper", salt))
                    .default(stored)
                    .format(format)
                    .highlight(edited)
                    .size(width, 32.0),
            )
            .changed()
        {
            changed = true;
        }
    });

    changed
}

/// Inline captioned `zerosize_ui::NumberField` pill (vertical/horizontal drag, scroll wheel `±1`,
/// `Alt-click` reset to `default`, double-click typed entry).
pub fn draw_typed_pill(
    ui: &mut Ui,
    caption: &str,
    value: &mut i32,
    lo: i32,
    hi: i32,
    default: i32,
    width: f32,
    format: &dyn Fn(i32) -> String,
    salt: impl std::hash::Hash,
) -> bool {
    let mut changed = false;

    ui.allocate_ui_with_layout(
        vec2(width + if caption.is_empty() { 0.0 } else { 96.0 }, 32.0),
        Layout::left_to_right(Align::Center),
        |ui| {
            ui.spacing_mut().item_spacing.x = 10.0;
            if !caption.is_empty() {
                ui.add(Label::caption(caption));
            }
            let edited = *value != default;
            if ui
                .add(
                    NumberField::new(value, lo..=hi, ("nf-pill", salt))
                        .default(default)
                        .format(format)
                        .highlight(edited)
                        .size(width, 32.0),
                )
                .changed()
            {
                changed = true;
            }
        },
    );

    changed
}
