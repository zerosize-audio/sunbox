use std::time::{Duration, Instant};

use baseview::{
    Event, EventStatus, PhySize, Window, WindowHandle, WindowHandler, WindowOpenOptions,
    WindowScalePolicy,
};
use copypasta::ClipboardProvider;
use egui::{pos2, vec2, Pos2, Rect, Rgba, ViewportCommand};
use keyboard_types::Modifiers;
use raw_window_handle::HasRawWindowHandle;

use crate::{renderer::Renderer, GraphicsConfig};

/// The most passes a frame runs when its layout is discarded.
const MAX_PASSES: usize = 3;

pub struct Queue<'a> {
    bg_color: &'a mut Rgba,
    close_requested: &'a mut bool,
    physical_size: &'a mut PhySize,
}

impl<'a> Queue<'a> {
    pub(crate) fn new(
        bg_color: &'a mut Rgba,
        close_requested: &'a mut bool,
        physical_size: &'a mut PhySize,
    ) -> Self {
        Self {
            bg_color,
            //renderer,
            //repaint_requested,
            close_requested,
            physical_size,
        }
    }

    /// Set the background color.
    pub fn bg_color(&mut self, bg_color: Rgba) {
        *self.bg_color = bg_color;
    }

    /// Set size of the window.
    pub fn resize(&mut self, physical_size: PhySize) {
        *self.physical_size = physical_size;
    }

    /// Close the window.
    pub fn close_window(&mut self) {
        *self.close_requested = true;
    }
}

struct OpenSettings {
    scale_policy: WindowScalePolicy,
    logical_width: f64,
    logical_height: f64,
    title: String,
}

impl OpenSettings {
    fn new(settings: &WindowOpenOptions) -> Self {
        // WindowScalePolicy does not implement copy/clone.
        let scale_policy = match &settings.scale {
            WindowScalePolicy::SystemScaleFactor => WindowScalePolicy::SystemScaleFactor,
            WindowScalePolicy::ScaleFactor(scale) => WindowScalePolicy::ScaleFactor(*scale),
        };

        Self {
            scale_policy,
            logical_width: settings.size.width,
            logical_height: settings.size.height,
            title: settings.title.clone(),
        }
    }
}

/// Handles an egui-baseview application
pub struct EguiWindow<State, U>
where
    State: 'static + Send,
    U: FnMut(&egui::Context, &mut Queue, &mut State),
    U: 'static + Send,
{
    user_state: Option<State>,
    user_update: U,

    egui_ctx: egui::Context,
    viewport_id: egui::ViewportId,
    start_time: Instant,
    egui_input: egui::RawInput,
    /// The pointer in native points, `None` outside the window.
    pointer_pos_logical: Option<egui::Pos2>,
    /// The zoom in which egui was last given it.
    pointer_zoom: f32,
    pointer_hold: PointerHold,
    current_cursor_icon: baseview::MouseCursor,

    renderer: Renderer,

    clipboard_ctx: Option<copypasta::ClipboardContext>,

    physical_size: PhySize,
    scale_policy: WindowScalePolicy,
    pixels_per_point: f32,
    points_per_pixel: f32,
    bg_color: Rgba,
    close_requested: bool,
    repaint_after: Option<Instant>,
    /// Whether a text field had keyboard focus at the end of the last pass. Keys reach egui
    /// only then; otherwise they go back to the host (REAPER's Spacebar and transport keys).
    text_active: bool,
}

impl<State, U> EguiWindow<State, U>
where
    State: 'static + Send,
    U: FnMut(&egui::Context, &mut Queue, &mut State),
    U: 'static + Send,
{
    fn new<B>(
        window: &mut baseview::Window<'_>,
        open_settings: OpenSettings,
        graphics_config: GraphicsConfig,
        mut build: B,
        update: U,
        mut state: State,
    ) -> EguiWindow<State, U>
    where
        B: FnMut(&egui::Context, &mut Queue, &mut State),
        B: 'static + Send,
    {
        let renderer = Renderer::new(window, graphics_config).unwrap_or_else(|err| {
            // TODO: better error log and not panicking, but that's gonna require baseview changes
            log::error!("oops! the gpu backend couldn't initialize! \n {err}");
            panic!("gpu backend failed to initialize: \n {err}")
        });
        let egui_ctx = egui::Context::default();
        // With egui's own limit of 2 the last pass here would not paint.
        egui_ctx.options_mut(|o| o.max_passes = MAX_PASSES.try_into().unwrap());

        // Assume scale for now until there is an event with a new one.
        let pixels_per_point = match open_settings.scale_policy {
            WindowScalePolicy::ScaleFactor(scale) => scale,
            WindowScalePolicy::SystemScaleFactor => 1.0,
        } as f32;
        let points_per_pixel = pixels_per_point.recip();

        let screen_rect = Rect::from_min_size(
            Pos2::new(0f32, 0f32),
            vec2(
                open_settings.logical_width as f32,
                open_settings.logical_height as f32,
            ),
        );

        let viewport_info = egui::ViewportInfo {
            parent: None,
            title: Some(open_settings.title),
            native_pixels_per_point: Some(pixels_per_point),
            focused: Some(true),
            inner_rect: Some(screen_rect),
            ..Default::default()
        };
        let viewport_id = egui::ViewportId::default();

        let mut egui_input = egui::RawInput {
            max_texture_side: Some(renderer.max_texture_side()),
            screen_rect: Some(screen_rect),
            ..Default::default()
        };
        let _ = egui_input.viewports.insert(viewport_id, viewport_info);

        let mut physical_size = PhySize {
            width: (open_settings.logical_width * pixels_per_point as f64).round() as u32,
            height: (open_settings.logical_height * pixels_per_point as f64).round() as u32,
        };

        let mut bg_color = Rgba::BLACK;
        let mut close_requested = false;
        let mut queue = Queue::new(&mut bg_color, &mut close_requested, &mut physical_size);
        (build)(&egui_ctx, &mut queue, &mut state);

        let clipboard_ctx = match copypasta::ClipboardContext::new() {
            Ok(clipboard_ctx) => Some(clipboard_ctx),
            Err(e) => {
                log::error!("Failed to initialize clipboard: {}", e);
                None
            }
        };

        let start_time = Instant::now();

        Self {
            user_state: Some(state),
            user_update: update,

            egui_ctx,
            viewport_id,
            start_time,
            egui_input,
            pointer_pos_logical: None,
            pointer_zoom: 1.0,
            pointer_hold: PointerHold::default(),
            current_cursor_icon: baseview::MouseCursor::Default,

            renderer,

            clipboard_ctx,

            physical_size,
            pixels_per_point,
            points_per_pixel,
            scale_policy: open_settings.scale_policy,
            bg_color,
            close_requested,
            repaint_after: Some(start_time),
            text_active: false,
        }
    }

    /// Open a new child window.
    ///
    /// * `parent` - The parent window.
    /// * `settings` - The settings of the window.
    /// * `state` - The initial state of your application.
    /// * `build` - Called once before the first frame. Allows you to do setup code and to
    /// call `ctx.set_fonts()`. Optional.
    /// * `update` - Called before each frame. Here you should update the state of your
    /// application and build the UI.
    pub fn open_parented<P, B>(
        parent: &P,
        #[allow(unused_mut)] mut settings: WindowOpenOptions,
        graphics_config: GraphicsConfig,
        state: State,
        build: B,
        update: U,
    ) -> WindowHandle
    where
        P: HasRawWindowHandle,
        B: FnMut(&egui::Context, &mut Queue, &mut State),
        B: 'static + Send,
    {
        #[cfg(feature = "opengl")]
        if settings.gl_config.is_none() {
            settings.gl_config = Some(Default::default());
        }

        let open_settings = OpenSettings::new(&settings);

        Window::open_parented(
            parent,
            settings,
            move |window: &mut baseview::Window<'_>| -> EguiWindow<State, U> {
                EguiWindow::new(window, open_settings, graphics_config, build, update, state)
            },
        )
    }

    /// Open a new window that blocks the current thread until the window is destroyed.
    ///
    /// * `settings` - The settings of the window.
    /// * `state` - The initial state of your application.
    /// * `build` - Called once before the first frame. Allows you to do setup code and to
    /// call `ctx.set_fonts()`. Optional.
    /// * `update` - Called before each frame. Here you should update the state of your
    /// application and build the UI.
    pub fn open_blocking<B>(
        #[allow(unused_mut)] mut settings: WindowOpenOptions,
        graphics_config: GraphicsConfig,
        state: State,
        build: B,
        update: U,
    ) where
        B: FnMut(&egui::Context, &mut Queue, &mut State),
        B: 'static + Send,
    {
        #[cfg(feature = "opengl")]
        if settings.gl_config.is_none() {
            settings.gl_config = Some(Default::default());
        }

        let open_settings = OpenSettings::new(&settings);

        Window::open_blocking(
            settings,
            move |window: &mut baseview::Window<'_>| -> EguiWindow<State, U> {
                EguiWindow::new(window, open_settings, graphics_config, build, update, state)
            },
        )
    }

    /// egui's zoom factor: the UI's scale over the display's own.
    fn zoom(&self) -> f32 {
        self.egui_ctx.zoom_factor()
    }

    /// The pointer in egui's points at the zoom of now.
    fn pointer_in_points(&mut self) -> Option<Pos2> {
        self.pointer_zoom = self.zoom();
        Some(self.pointer_pos_logical? / self.pointer_zoom)
    }

    /// Update the pressed key modifiers when a mouse event has sent a new set of modifiers.
    fn update_modifiers(&mut self, modifiers: &Modifiers) {
        let m = &mut self.egui_input.modifiers;
        m.alt = modifiers.contains(Modifiers::ALT);
        m.shift = modifiers.contains(Modifiers::SHIFT);
        m.ctrl = modifiers.contains(Modifiers::CONTROL);
        // Command is Cmd (Meta) on macOS and Ctrl elsewhere.
        if cfg!(target_os = "macos") {
            m.mac_cmd = modifiers.contains(Modifiers::META);
            m.command = m.mac_cmd;
        } else {
            m.mac_cmd = false;
            m.command = m.ctrl;
        }
    }
}

impl<State, U> WindowHandler for EguiWindow<State, U>
where
    State: 'static + Send,
    U: FnMut(&egui::Context, &mut Queue, &mut State),
    U: 'static + Send,
{
    fn on_frame(&mut self, window: &mut Window) {
        let Some(state) = &mut self.user_state else {
            return;
        };

        self.egui_input.time = Some(self.start_time.elapsed().as_secs_f64());
        // Like `egui::Context::run`: a pass that asks to be discarded, because the window or the
        // zoom changed in it, is run again, so that the frame shown fits the window it is in.
        // Only the shapes of the last pass are painted.
        let mut full_output = egui::FullOutput::default();
        for completed in 0..MAX_PASSES {
            self.egui_ctx.output_mut(|output| {
                output.num_completed_passes = completed;
                output.request_discard_reasons.clear();
            });

            // In zoomed points: egui lays out at native pixels per point times its zoom factor.
            let zoom = self.egui_ctx.zoom_factor();
            self.egui_input.screen_rect = Some(calculate_screen_rect(
                self.physical_size,
                self.points_per_pixel / zoom,
            ));
            // egui keeps the last position it was given, in the zoom of that time. A pointer held
            // still would be read in the wrong place, and the resize grip would run away from it.
            if let Some(native) = self.pointer_pos_logical {
                if (self.pointer_zoom - zoom).abs() > 1e-6 {
                    self.pointer_zoom = zoom;
                    let moved = egui::Event::PointerMoved(native / zoom);
                    self.egui_input.events.push(moved);
                }
            }

            self.egui_ctx.begin_pass(self.egui_input.take());

            let mut queue = Queue::new(
                &mut self.bg_color,
                &mut self.close_requested,
                &mut self.physical_size,
            );

            (self.user_update)(&self.egui_ctx, &mut queue, state);

            let output = self.egui_ctx.end_pass();
            let again = output.platform_output.requested_discard();
            full_output.append(output);
            if !again {
                break;
            }
        }

        if self.close_requested {
            window.close();
        }

        // A text field that just took focus needs the keyboard. Hosts such as REAPER keep the
        // first responder on macOS, so take it back for this view.
        let text_active = self.egui_ctx.wants_keyboard_input();
        if text_active && !self.text_active {
            window.focus();
        }
        self.text_active = text_active;

        let Some(viewport_output) = full_output.viewport_output.get(&self.viewport_id) else {
            // The main window was closed by egui.
            window.close();
            return;
        };

        for command in viewport_output.commands.iter() {
            match command {
                ViewportCommand::Close => {
                    window.close();
                }
                ViewportCommand::InnerSize(size) => window.resize(baseview::Size {
                    width: size.x.max(1.0) as f64,
                    height: size.y.max(1.0) as f64,
                }),
                _ => {}
            }
        }

        let now = Instant::now();
        let do_repaint_now = if let Some(t) = self.repaint_after {
            now >= t || viewport_output.repaint_delay.is_zero()
        } else {
            viewport_output.repaint_delay.is_zero()
        };
        self.repaint_after = next_repaint(
            self.repaint_after,
            do_repaint_now,
            now,
            viewport_output.repaint_delay,
        );

        if do_repaint_now {
            self.renderer.render(
                #[cfg(feature = "opengl")]
                window,
                self.bg_color,
                self.physical_size,
                full_output.pixels_per_point,
                &mut self.egui_ctx,
                &mut full_output,
            );
        }

        for command in full_output.platform_output.commands {
            match command {
                egui::OutputCommand::CopyText(text) => {
                    if let Some(clipboard_ctx) = &mut self.clipboard_ctx {
                        if let Err(err) = clipboard_ctx.set_contents(text) {
                            log::error!("Copy/Cut error: {}", err);
                        }
                    }
                }
                egui::OutputCommand::CopyImage(_) => {
                    log::warn!("Copying images is not supported in egui_baseview.");
                }
                egui::OutputCommand::OpenUrl(open_url) => {
                    if let Err(err) = open::that_detached(&open_url.url) {
                        log::error!("Open error: {}", err);
                    }
                }
            }
        }

        let cursor_icon =
            crate::translate::translate_cursor_icon(full_output.platform_output.cursor_icon);
        if self.current_cursor_icon != cursor_icon {
            self.current_cursor_icon = cursor_icon;

            // TODO: Set mouse cursor for MacOS once baseview supports it.
            #[cfg(not(target_os = "macos"))]
            window.set_mouse_cursor(cursor_icon);
        }

        // A temporary workaround for keyboard input not working sometimes in Windows.
        // See https://github.com/BillyDM/egui-baseview/issues/20
        #[cfg(feature = "windows_keyboard_workaround")]
        {
            #[cfg(target_os = "windows")]
            {
                if !full_output.platform_output.events.is_empty()
                    || full_output.platform_output.ime.is_some()
                {
                    window.focus();
                }
            }
        }
    }

    fn on_event(&mut self, window: &mut Window, event: Event) -> EventStatus {
        #[cfg(not(target_os = "macos"))]
        let _ = window;
        match &event {
            baseview::Event::Mouse(event) => match event {
                baseview::MouseEvent::CursorMoved {
                    position,
                    modifiers,
                } => {
                    self.update_modifiers(modifiers);

                    self.pointer_pos_logical = Some(pos2(position.x as f32, position.y as f32));
                    if let Some(pos) = self.pointer_in_points() {
                        self.egui_input.events.push(egui::Event::PointerMoved(pos));
                    }
                }
                baseview::MouseEvent::ButtonPressed { button, modifiers } => {
                    self.update_modifiers(modifiers);
                    self.pointer_hold.pressed();

                    // A click in the editor takes the keyboard back from the host on macOS, so
                    // a double-click that opens a text field can be typed into at once.
                    #[cfg(target_os = "macos")]
                    window.focus();

                    if let Some(pos) = self.pointer_in_points() {
                        if let Some(button) = crate::translate::translate_mouse_button(*button) {
                            self.egui_input.events.push(egui::Event::PointerButton {
                                pos,
                                button,
                                pressed: true,
                                modifiers: self.egui_input.modifiers,
                            });
                        }
                    }
                }
                baseview::MouseEvent::ButtonReleased { button, modifiers } => {
                    self.update_modifiers(modifiers);

                    if let Some(pos) = self.pointer_in_points() {
                        if let Some(button) = crate::translate::translate_mouse_button(*button) {
                            self.egui_input.events.push(egui::Event::PointerButton {
                                pos,
                                button,
                                pressed: false,
                                modifiers: self.egui_input.modifiers,
                            });
                        }
                    }
                    if self.pointer_hold.released() {
                        self.pointer_pos_logical = None;
                        self.egui_input.events.push(egui::Event::PointerGone);
                    }
                }
                baseview::MouseEvent::WheelScrolled {
                    delta: scroll_delta,
                    modifiers,
                } => {
                    self.update_modifiers(modifiers);

                    #[allow(unused_mut)]
                    let (unit, mut delta) = match scroll_delta {
                        baseview::ScrollDelta::Lines { x, y } => {
                            (egui::MouseWheelUnit::Line, egui::vec2(*x, *y))
                        }

                        baseview::ScrollDelta::Pixels { x, y } => (
                            egui::MouseWheelUnit::Point,
                            egui::vec2(*x, *y) * self.points_per_pixel / self.zoom(),
                        ),
                    };

                    if cfg!(target_os = "macos") {
                        // This is still buggy in winit despite
                        // https://github.com/rust-windowing/winit/issues/1695 being closed
                        //
                        // TODO: See if this is an issue in baseview as well.
                        delta.x *= -1.0;
                    }

                    self.egui_input.events.push(egui::Event::MouseWheel {
                        unit,
                        delta,
                        modifiers: self.egui_input.modifiers,
                    });
                }
                baseview::MouseEvent::CursorEntered => self.pointer_hold.entered(),
                baseview::MouseEvent::CursorLeft => {
                    if self.pointer_hold.cursor_left() {
                        self.pointer_pos_logical = None;
                        self.egui_input.events.push(egui::Event::PointerGone);
                    }
                }
                _ => {}
            },
            baseview::Event::Keyboard(event) => {
                use keyboard_types::Code;

                let pressed = event.state == keyboard_types::KeyState::Down;

                // The event's own modifier state, then the modifier key itself: some hosts
                // report a modifier's press before its flag is set.
                self.update_modifiers(&event.modifiers);
                let m = &mut self.egui_input.modifiers;
                match event.code {
                    Code::ShiftLeft | Code::ShiftRight => m.shift = pressed,
                    Code::ControlLeft | Code::ControlRight => {
                        m.ctrl = pressed;
                        if !cfg!(target_os = "macos") {
                            m.command = pressed;
                        }
                    }
                    Code::AltLeft | Code::AltRight => m.alt = pressed,
                    Code::MetaLeft | Code::MetaRight => {
                        if cfg!(target_os = "macos") {
                            m.mac_cmd = pressed;
                            m.command = pressed;
                        }
                    }
                    _ => (),
                }

                // With no text field to type into, the key belongs to the host.
                if !self.text_active {
                    return EventStatus::Ignored;
                }

                if let Some(key) = crate::translate::translate_virtual_key(&event.key) {
                    self.egui_input.events.push(egui::Event::Key {
                        key,
                        physical_key: None,
                        pressed,
                        repeat: event.repeat,
                        modifiers: self.egui_input.modifiers,
                    });
                }

                if pressed {
                    // VirtualKeyCode::Paste etc in winit are broken/untrustworthy,
                    // so we detect these things manually:
                    //
                    // TODO: See if this is an issue in baseview as well.
                    if is_cut_command(self.egui_input.modifiers, event.code) {
                        self.egui_input.events.push(egui::Event::Cut);
                    } else if is_copy_command(self.egui_input.modifiers, event.code) {
                        self.egui_input.events.push(egui::Event::Copy);
                    } else if is_paste_command(self.egui_input.modifiers, event.code) {
                        if let Some(clipboard_ctx) = &mut self.clipboard_ctx {
                            match clipboard_ctx.get_contents() {
                                Ok(contents) => {
                                    self.egui_input.events.push(egui::Event::Text(contents))
                                }
                                Err(err) => {
                                    log::error!("Paste error: {}", err);
                                }
                            }
                        }
                    } else if let keyboard_types::Key::Character(written) = &event.key {
                        let printable = !written.chars().any(char::is_control);
                        if printable
                            && !self.egui_input.modifiers.ctrl
                            && !self.egui_input.modifiers.command
                        {
                            self.egui_input
                                .events
                                .push(egui::Event::Text(written.clone()));
                        }
                    }
                }
            }
            baseview::Event::Window(event) => match event {
                baseview::WindowEvent::Resized(window_info) => {
                    self.pixels_per_point = match self.scale_policy {
                        WindowScalePolicy::ScaleFactor(scale) => scale,
                        WindowScalePolicy::SystemScaleFactor => window_info.scale(),
                    } as f32;
                    self.points_per_pixel = self.pixels_per_point.recip();

                    self.physical_size = window_info.physical_size();

                    let screen_rect = calculate_screen_rect(
                        self.physical_size,
                        self.points_per_pixel / self.zoom(),
                    );

                    self.egui_input.screen_rect = Some(screen_rect);

                    let viewport_info = self
                        .egui_input
                        .viewports
                        .get_mut(&self.viewport_id)
                        .unwrap();
                    viewport_info.native_pixels_per_point = Some(self.pixels_per_point);
                    viewport_info.inner_rect = Some(screen_rect);

                    // Schedule to repaint on the next frame.
                    self.repaint_after = Some(Instant::now());
                }
                baseview::WindowEvent::Focused => {
                    self.egui_input
                        .events
                        .push(egui::Event::WindowFocused(true));
                    self.egui_input
                        .viewports
                        .get_mut(&self.viewport_id)
                        .unwrap()
                        .focused = Some(true);
                }
                baseview::WindowEvent::Unfocused => {
                    self.egui_input
                        .events
                        .push(egui::Event::WindowFocused(false));
                    self.egui_input
                        .viewports
                        .get_mut(&self.viewport_id)
                        .unwrap()
                        .focused = Some(false);
                }
                baseview::WindowEvent::WillClose => {}
            },
        }

        EventStatus::Captured
    }
}

/// When the next repaint is due, given the one already `pending` and the `delay` this pass asked
/// for. Counted from the last painted pass: every frame runs a pass that asks anew, so starting
/// over each time would keep moving the repaint out of reach, and an animation would stand still.
pub fn next_repaint(
    pending: Option<Instant>,
    painted: bool,
    now: Instant,
    delay: Duration,
) -> Option<Instant> {
    let asked = now.checked_add(delay);
    if painted {
        asked
    } else {
        pending.into_iter().chain(asked).min()
    }
}

fn is_cut_command(modifiers: egui::Modifiers, keycode: keyboard_types::Code) -> bool {
    (modifiers.command && keycode == keyboard_types::Code::KeyX)
        || (cfg!(target_os = "windows")
            && modifiers.shift
            && keycode == keyboard_types::Code::Delete)
}

fn is_copy_command(modifiers: egui::Modifiers, keycode: keyboard_types::Code) -> bool {
    (modifiers.command && keycode == keyboard_types::Code::KeyC)
        || (cfg!(target_os = "windows")
            && modifiers.ctrl
            && keycode == keyboard_types::Code::Insert)
}

fn is_paste_command(modifiers: egui::Modifiers, keycode: keyboard_types::Code) -> bool {
    (modifiers.command && keycode == keyboard_types::Code::KeyV)
        || (cfg!(target_os = "windows")
            && modifiers.shift
            && keycode == keyboard_types::Code::Insert)
}

/// Calculate screen rectangle in logical size.
fn calculate_screen_rect(physical_size: PhySize, points_per_pixel: f32) -> Rect {
    let logical_size = (
        physical_size.width as f32 * points_per_pixel,
        physical_size.height as f32 * points_per_pixel,
    );
    Rect::from_min_size(Pos2::new(0f32, 0f32), vec2(logical_size.0, logical_size.1))
}

/// Keeps the pointer while a drag leaves the window. macOS reports the cursor leaving even while a
/// button is held, and egui takes `PointerGone` as the end of the drag, so the resize grip stopped
/// as soon as it was pulled outward. The pointer goes when the last button is released outside.
#[derive(Default)]
struct PointerHold {
    /// Mouse buttons down now.
    buttons: u8,
    /// The cursor left the window while a button was held and has not come back.
    left: bool,
}

impl PointerHold {
    fn pressed(&mut self) {
        self.buttons = self.buttons.saturating_add(1);
    }

    /// A button was released. True if the pointer is gone now.
    fn released(&mut self) -> bool {
        self.buttons = self.buttons.saturating_sub(1);
        self.buttons == 0 && std::mem::take(&mut self.left)
    }

    /// The cursor left the window. True if the pointer is gone now.
    fn cursor_left(&mut self) -> bool {
        self.left = self.buttons > 0;
        !self.left
    }

    fn entered(&mut self) {
        self.left = false;
    }
}

#[cfg(test)]
mod tests {
    use super::PointerHold;

    #[test]
    fn a_drag_keeps_its_pointer_outside_the_window() {
        let mut hold = PointerHold::default();
        assert!(hold.cursor_left(), "no button held");

        hold.pressed();
        hold.pressed();
        assert!(!hold.cursor_left());
        assert!(!hold.released(), "one button is still held");
        assert!(hold.released(), "released outside");
        assert!(!hold.released(), "a stray release changes nothing");

        hold.pressed();
        assert!(!hold.cursor_left());
        hold.entered();
        assert!(!hold.released(), "released inside");
        assert!(hold.cursor_left());
    }
}
