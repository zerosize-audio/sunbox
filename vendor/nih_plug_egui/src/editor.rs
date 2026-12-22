//! An [`Editor`] implementation for egui.

use crate::egui;
use crate::egui::Vec2;
use crate::egui::ViewportCommand;
use crate::EguiState;
use baseview::gl::GlConfig;
use baseview::PhySize;
use baseview::{Size, WindowHandle, WindowOpenOptions, WindowScalePolicy};
use crossbeam::atomic::AtomicCell;
use egui_baseview::egui::Context;
use egui_baseview::EguiWindow;
use nih_plug::editor::{BridgeKey, BridgeKeyEvent, KeyboardBridge};
use nih_plug::prelude::{Editor, GuiContext, ParamSetter, ParentWindowHandle};
use parking_lot::RwLock;
use raw_window_handle::{HasRawWindowHandle, RawWindowHandle};
use std::sync::atomic::Ordering;
use std::sync::Arc;

/// An [`Editor`] implementation that calls an egui draw loop.
pub(crate) struct EguiEditor<T> {
    pub(crate) egui_state: Arc<EguiState>,
    /// The plugin's state. This is kept in between editor openenings.
    pub(crate) user_state: Arc<RwLock<T>>,

    /// The user's build function. Applied once at the start of the application.
    pub(crate) build: Arc<dyn Fn(&Context, &mut T) + 'static + Send + Sync>,
    /// The user's update function.
    pub(crate) update: Arc<dyn Fn(&Context, &ParamSetter, &mut T) + 'static + Send + Sync>,

    /// The scaling factor reported by the host, if any. On macOS this will never be set and we
    /// should use the system scaling factor instead.
    pub(crate) scaling_factor: AtomicCell<Option<f32>>,

    /// Keys the host hands to the plugin view rather than to its window.
    pub(crate) keyboard: Arc<KeyboardBridge>,
}

/// This version of `baseview` uses a different version of `raw_window_handle than NIH-plug, so we
/// need to adapt it ourselves.
struct ParentWindowHandleAdapter(nih_plug::editor::ParentWindowHandle);

unsafe impl HasRawWindowHandle for ParentWindowHandleAdapter {
    fn raw_window_handle(&self) -> RawWindowHandle {
        match self.0 {
            ParentWindowHandle::X11Window(window) => {
                let mut handle = raw_window_handle::XcbWindowHandle::empty();
                handle.window = window;
                RawWindowHandle::Xcb(handle)
            }
            ParentWindowHandle::AppKitNsView(ns_view) => {
                let mut handle = raw_window_handle::AppKitWindowHandle::empty();
                handle.ns_view = ns_view;
                RawWindowHandle::AppKit(handle)
            }
            ParentWindowHandle::Win32Hwnd(hwnd) => {
                let mut handle = raw_window_handle::Win32WindowHandle::empty();
                handle.hwnd = hwnd;
                RawWindowHandle::Win32(handle)
            }
        }
    }
}

impl<T> Editor for EguiEditor<T>
where
    T: 'static + Send + Sync,
{
    fn spawn(
        &self,
        parent: ParentWindowHandle,
        context: Arc<dyn GuiContext>,
    ) -> Box<dyn std::any::Any + Send> {
        let build = self.build.clone();
        let update = self.update.clone();
        let state = self.user_state.clone();
        let egui_state = self.egui_state.clone();
        let keyboard = self.keyboard.clone();

        let (unscaled_width, unscaled_height) = self.egui_state.size();
        let scaling_factor = self.scaling_factor.load();
        let window = EguiWindow::open_parented(
            &ParentWindowHandleAdapter(parent),
            WindowOpenOptions {
                title: String::from("egui window"),
                // Baseview should be doing the DPI scaling for us
                size: Size::new(unscaled_width as f64, unscaled_height as f64),
                // NOTE: For some reason passing 1.0 here causes the UI to be scaled on macOS but
                //       not the mouse events.
                scale: scaling_factor
                    .map(|factor| WindowScalePolicy::ScaleFactor(factor as f64))
                    .unwrap_or(WindowScalePolicy::SystemScaleFactor),

                #[cfg(feature = "opengl")]
                gl_config: Some(GlConfig {
                    version: (3, 2),
                    red_bits: 8,
                    blue_bits: 8,
                    green_bits: 8,
                    alpha_bits: 8,
                    depth_bits: 24,
                    stencil_bits: 8,
                    samples: None,
                    srgb: true,
                    double_buffer: true,
                    vsync: true,
                    ..Default::default()
                }),
            },
            Default::default(),
            state,
            move |egui_ctx, _queue, state| build(egui_ctx, &mut state.write()),
            move |egui_ctx, queue, state| {
                let setter = ParamSetter::new(context.as_ref());

                // If the window was requested to resize
                if let Some(new_size) = egui_state.requested_size.load() {
                    // Ask the plugin host to resize to self.size(). The request stays pending until
                    // the host has answered, because the host reads the new size through
                    // `Editor::size()`, which returns the pending request while there is one.
                    if context.request_resize() {
                        // Resize the content of the egui window. The queue takes physical pixels,
                        // so the logical size is scaled by the display's own pixels per point.
                        let ppp = egui_ctx.pixels_per_point() / egui_ctx.zoom_factor();
                        let physical = |logical: u32| (logical as f32 * ppp).round() as u32;
                        queue.resize(PhySize::new(physical(new_size.0), physical(new_size.1)));
                        egui_ctx.send_viewport_cmd(ViewportCommand::InnerSize(Vec2::new(
                            new_size.0 as f32,
                            new_size.1 as f32,
                        )));

                        // Update the state
                        egui_state.size.store(new_size);
                    }
                    egui_state.requested_size.store(None);
                }

                // Let the editor's own `update` callback schedule repaints (continuous when
                // 3D animation is active, throttled otherwise).
                deliver_bridged_keys(egui_ctx, &keyboard.drain());
                (update)(egui_ctx, &setter, &mut state.write());
                keyboard.set_text_active(egui_ctx.wants_keyboard_input());
            },
        );

        self.egui_state.open.store(true, Ordering::Release);
        Box::new(EguiEditorHandle {
            egui_state: self.egui_state.clone(),
            window,
        })
    }

    /// Size of the editor window
    fn size(&self) -> (u32, u32) {
        let new_size = self.egui_state.requested_size.load();
        // This method will be used to ask the host for new size.
        // If the editor is currently being resized and new size hasn't been consumed and set yet, return new requested size.
        if let Some(new_size) = new_size {
            new_size
        } else {
            self.egui_state.size()
        }
    }

    fn set_scale_factor(&self, factor: f32) -> bool {
        // If the editor is currently open then the host must not change the current HiDPI scale as
        // we don't have a way to handle that. Ableton Live does this.
        if self.egui_state.is_open() {
            return false;
        }

        self.scaling_factor.store(Some(factor));
        true
    }

    fn param_value_changed(&self, _id: &str, _normalized_value: f32) {
        // As mentioned above, for now we'll always force a redraw to allow meter widgets to work
        // correctly. In the future we can use an `Arc<AtomicBool>` and only force a redraw when
        // that boolean is set.
    }

    fn param_modulation_changed(&self, _id: &str, _modulation_offset: f32) {}

    fn param_values_changed(&self) {
        // Same
    }

    fn keyboard(&self) -> Option<Arc<KeyboardBridge>> {
        Some(self.keyboard.clone())
    }
}

/// The window handle used for [`EguiEditor`].
struct EguiEditorHandle {
    egui_state: Arc<EguiState>,
    window: WindowHandle,
}

/// The window handle enum stored within 'WindowHandle' contains raw pointers. Is there a way around
/// having this requirement?
unsafe impl Send for EguiEditorHandle {}

impl Drop for EguiEditorHandle {
    fn drop(&mut self) {
        self.egui_state.open.store(false, Ordering::Release);
        // XXX: This should automatically happen when the handle gets dropped, but apparently not
        self.window.close();
    }
}

/// Adds keys from the plugin API to this frame's input, as the window would have. A key that the
/// window also delivered this frame is not added twice.
fn deliver_bridged_keys(ctx: &Context, keys: &[BridgeKeyEvent]) {
    if keys.is_empty() {
        return;
    }
    ctx.input_mut(|input| {
        let native = input.events.clone();
        let mut add = |event: egui::Event| {
            if !native.contains(&event) {
                input.events.push(event);
            }
        };
        for k in keys {
            let modifiers = egui::Modifiers {
                alt: k.alt,
                shift: k.shift,
                ctrl: if cfg!(target_os = "macos") { k.control } else { k.command },
                mac_cmd: cfg!(target_os = "macos") && k.command,
                command: k.command,
            };
            if let Some(key) = egui_key(k.key) {
                add(egui::Event::Key {
                    key,
                    physical_key: None,
                    pressed: k.pressed,
                    repeat: false,
                    modifiers,
                });
            }
            let typed = match k.key {
                BridgeKey::Char(c) => Some(c),
                BridgeKey::Space => Some(' '),
                _ => None,
            };
            if let Some(c) = typed.filter(|_| k.pressed && !k.command && !k.control) {
                add(egui::Event::Text(c.to_string()));
            }
        }
    });
}

fn egui_key(key: BridgeKey) -> Option<egui::Key> {
    use egui::Key;
    Some(match key {
        BridgeKey::Char(c) => return Key::from_name(c.encode_utf8(&mut [0; 4])),
        BridgeKey::Backspace => Key::Backspace,
        BridgeKey::Tab => Key::Tab,
        BridgeKey::Enter => Key::Enter,
        BridgeKey::Escape => Key::Escape,
        BridgeKey::Space => Key::Space,
        BridgeKey::Home => Key::Home,
        BridgeKey::End => Key::End,
        BridgeKey::PageUp => Key::PageUp,
        BridgeKey::PageDown => Key::PageDown,
        BridgeKey::Left => Key::ArrowLeft,
        BridgeKey::Up => Key::ArrowUp,
        BridgeKey::Right => Key::ArrowRight,
        BridgeKey::Down => Key::ArrowDown,
        BridgeKey::Insert => Key::Insert,
        BridgeKey::Delete => Key::Delete,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn key(key: BridgeKey, pressed: bool) -> BridgeKeyEvent {
        BridgeKeyEvent {
            key,
            pressed,
            shift: false,
            alt: false,
            command: false,
            control: false,
        }
    }

    fn frame(ctx: &Context, native: Vec<egui::Event>, bridged: &[BridgeKeyEvent]) -> Vec<egui::Event> {
        let input = egui::RawInput {
            events: native,
            ..Default::default()
        };
        let mut seen = Vec::new();
        let _ = ctx.run(input, |ctx| {
            deliver_bridged_keys(ctx, bridged);
            seen = ctx.input(|i| i.events.clone());
        });
        seen
    }

    #[test]
    fn bridged_typing_reaches_the_frame_once() {
        let ctx = Context::default();
        let seen = frame(&ctx, vec![], &[key(BridgeKey::Char('A'), true), key(BridgeKey::Enter, true)]);
        assert!(seen.contains(&egui::Event::Text("A".into())));
        assert!(seen.iter().any(|e| matches!(e, egui::Event::Key { key: egui::Key::Enter, pressed: true, .. })));

        // The window delivered the same character itself: no second copy.
        let seen = frame(&ctx, vec![egui::Event::Text("7".into())], &[key(BridgeKey::Char('7'), true)]);
        let sevens = seen.iter().filter(|e| **e == egui::Event::Text("7".into())).count();
        assert_eq!(sevens, 1);
    }

    #[test]
    fn keys_go_to_the_host_unless_a_text_field_is_active() {
        let bridge = KeyboardBridge::default();
        let press = |c| key(BridgeKey::Char(c), true);
        assert!(!bridge.push(press(' ')));
        assert!(bridge.drain().is_empty());

        bridge.set_text_active(true);
        assert!(bridge.push(press('4')));
        assert!(bridge.push(press('2')));
        assert_eq!(bridge.drain(), vec![press('4'), press('2')]);
        assert!(bridge.drain().is_empty());

        assert!(bridge.push(press('x')));
        bridge.set_text_active(false);
        assert!(bridge.drain().is_empty());
    }

    #[test]
    fn shortcuts_are_keys_without_text() {
        let ctx = Context::default();
        let mut paste = key(BridgeKey::Char('v'), true);
        paste.command = true;
        let seen = frame(&ctx, vec![], &[paste]);
        assert!(!seen.iter().any(|e| matches!(e, egui::Event::Text(_))));
        assert!(seen.iter().any(|e| matches!(e, egui::Event::Key { key: egui::Key::V, modifiers, .. } if modifiers.command)));
    }
}
