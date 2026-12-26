//! Headless / offscreen OpenGL snapshot driver for deterministic Retina screenshot capture
//! of every Sunbox editor page (including the Sculta 3D CAD background).

use std::sync::Arc;

use nih_plug::prelude::{GuiContext, ParamSetter, PluginApi, PluginState};
use nih_plug_egui::egui::{self, Pos2, Rect, ViewportId, ViewportInfo, vec2};
use zerosize_ui::metrics;

use super::EditorUi;
use crate::bg3d::BgView;
use crate::engine::Shared;
use crate::params::SunboxParams;
use crate::scale;

struct SnapshotGuiContext;

impl GuiContext for SnapshotGuiContext {
    fn plugin_api(&self) -> PluginApi {
        PluginApi::Clap
    }

    fn request_resize(&self) -> bool {
        false
    }

    unsafe fn raw_begin_set_parameter(&self, _param: nih_plug::prelude::ParamPtr) {}

    unsafe fn raw_set_parameter_normalized(
        &self,
        _param: nih_plug::prelude::ParamPtr,
        _normalized: f32,
    ) {
    }

    unsafe fn raw_end_set_parameter(&self, _param: nih_plug::prelude::ParamPtr) {}

    fn get_state(&self) -> PluginState {
        PluginState {
            version: "1".to_owned(),
            params: std::collections::BTreeMap::new(),
            fields: std::collections::BTreeMap::new(),
        }
    }

    fn set_state(&self, _state: PluginState) {}
}

/// Drives [`EditorUi`] outside a DAW window so offscreen OpenGL 3.2 Core examples can capture
/// pixel-exact Retina screenshots of every page.
pub struct SnapshotGui {
    ctx: egui::Context,
    ui: EditorUi,
    gui_ctx: SnapshotGuiContext,
}

impl SnapshotGui {
    /// Creates a new snapshot driver initialized with `SUNBOX_SKIN` and default scale.
    #[must_use]
    pub fn new(params: Arc<SunboxParams>, shared: Arc<Shared>) -> Self {
        let ctx = egui::Context::default();
        zerosize_ui::install(&ctx, crate::SUNBOX_SKIN);
        scale::configure(&ctx);
        let ui = EditorUi::new(params, shared);
        Self {
            ctx,
            ui,
            gui_ctx: SnapshotGuiContext,
        }
    }

    /// Returns the underlying `egui::Context` for tessellation and skin lookup.
    #[must_use]
    pub const fn ctx(&self) -> &egui::Context {
        &self.ctx
    }

    /// Switches the active tab (`0..11`) and snaps the 3D CAD camera to that tab's preset.
    pub fn set_page(&mut self, page: usize) {
        self.ui.page = page.min(10);
        self.ui.bg3d.snap_to_view(BgView::from_page(self.ui.page));
    }

    /// Switches the `ROUTING` page subview (`0 = Analog Routing`, `1 = Controllers`, `2 = Velocity`).
    pub fn set_routing_subview(&mut self, subview: usize) {
        self.ui.routing_subview = subview.min(2);
    }

    /// Shows the list of banks on the `PATCHES` page instead of a bank's patches.
    pub fn set_managing_banks(&mut self, managing: bool) {
        self.ui.library.managing = managing;
    }

    /// Shows the question STORE asks on the `PATCHES` page, or the one before a bank is removed.
    pub fn set_asking(&mut self, asking: bool) {
        self.ui.library.storing = asking;
        self.ui.library.removing = self.ui.library.shown.filter(|_| asking);
    }

    /// Toggles `PATCHES` page between Single (`false`) and 8-Part Multi (`true`) mode.
    pub fn set_multi_mode(&mut self, multi: bool) {
        self.ui
            .params
            .persisted_patch
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .multi_mode = multi;
    }

    /// Runs one full editor frame at `time_s` with `native_ppp` backing scale (e.g. `2.0` Retina).
    pub fn run_frame(&mut self, time_s: f64, native_ppp: f32) -> egui::FullOutput {
        let zoom = scale::fit(self.ui.params.editor_state.size());
        self.ctx.options_mut(|o| o.zoom_factor = zoom);

        let mut viewports = egui::ViewportIdMap::default();
        viewports.insert(
            ViewportId::ROOT,
            ViewportInfo {
                native_pixels_per_point: Some(native_ppp),
                ..Default::default()
            },
        );

        let raw = egui::RawInput {
            viewport_id: ViewportId::ROOT,
            viewports,
            screen_rect: Some(Rect::from_min_size(
                Pos2::ZERO,
                vec2(metrics::CANVAS_W, metrics::CANVAS_H),
            )),
            time: Some(time_s),
            ..egui::RawInput::default()
        };

        let setter = ParamSetter::new(&self.gui_ctx);
        let ui = &mut self.ui;
        self.ctx.run(raw, |ctx| {
            ui.draw(ctx, &setter);
        })
    }
}
