//! Headless OpenGL 3.2 Core Retina screenshot renderer for Sunbox (`sunbox-plugin`).
//!
//! Renders `00_onboarding.png` (first-launch BYO OS prompt, no firmware loaded) plus every live
//! editor page (`home`, `vco`, `rco`, `filter`, `env_lfo`, `routing`, `routing_ctrl`,
//! `routing_vel`, `patches`, `patches_multi`, `rom`, `analyzer` driven by real silicon audio,
//! `setup`) using real hardware OpenGL 3.2 Core (macOS CGL offscreen FBO) so both the Sculta
//! 3D CAD wireframe (`bg3d.rs`) AND the `zerosize-ui` editor are captured pixel-for-pixel.
//!
//! Usage:
//!   SYNTH_FW_PATH=/path/to/SUNOS_202.MID \
//!     cargo run --release -p sunbox-plugin --example screenshots -- screenshots

#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::cast_sign_loss,
    clippy::cast_possible_wrap,
    clippy::doc_markdown,
    clippy::missing_panics_doc,
    clippy::too_many_lines
)]

use std::ffi::{CString, c_char, c_int, c_void};
use std::fs::File;
use std::io::BufWriter;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::time::{Duration, Instant};

use nih_plug::prelude::{BoolParam, IntParam, IntRange};
use nih_plug_egui::egui::{self, ClippedPrimitive};
use nih_plug_egui::egui_glow::{self, glow, glow::HasContext as _};
use sunbox_plugin::banks::Place;
use sunbox_plugin::editor::snapshot::SnapshotGui;
use sunbox_plugin::engine::{Control, EngineStatus, EngineWorker, Shared};
use sunbox_plugin::init_patch;
use sunbox_plugin::os_files::PresetBank;
use sunbox_plugin::params::SunboxParams;
use sunbox_plugin::patch_model::encode_ascii_name;
use sunbox_plugin::saturation::Saturation;
use sunbox_plugin::scale;
use sunbox_plugin::settings::Settings;
use zerosize_ui::Skin;

const NATIVE_PPP: f32 = 2.0; // Retina 2x (1600x1200 at default 800x600 window)

mod cgl {
    use super::*;

    type CGLPixelFormatObj = *mut c_void;
    type CGLContextObj = *mut c_void;
    type CGLError = i32;

    const K_CGL_PFA_COLOR_SIZE: u32 = 8;
    const K_CGL_PFA_ALPHA_SIZE: u32 = 11;
    const K_CGL_PFA_DEPTH_SIZE: u32 = 12;
    const K_CGL_PFA_STENCIL_SIZE: u32 = 13;
    const K_CGL_PFA_ACCELERATED: u32 = 73;
    const K_CGL_PFA_ALLOW_OFFLINE_RENDERERS: u32 = 96;
    const K_CGL_PFA_OPENGL_PROFILE: u32 = 99;
    const K_CGL_OGLP_VERSION_3_2_CORE: u32 = 0x3200;

    #[link(name = "OpenGL", kind = "framework")]
    unsafe extern "C" {
        fn CGLChoosePixelFormat(
            attribs: *const u32,
            pix: *mut CGLPixelFormatObj,
            npix: *mut c_int,
        ) -> CGLError;
        fn CGLDestroyPixelFormat(pix: CGLPixelFormatObj) -> CGLError;
        fn CGLCreateContext(
            pix: CGLPixelFormatObj,
            share: CGLContextObj,
            ctx: *mut CGLContextObj,
        ) -> CGLError;
        fn CGLDestroyContext(ctx: CGLContextObj) -> CGLError;
        fn CGLSetCurrentContext(ctx: CGLContextObj) -> CGLError;
    }

    unsafe extern "C" {
        fn dlopen(filename: *const c_char, flag: c_int) -> *mut c_void;
        fn dlsym(handle: *mut c_void, symbol: *const c_char) -> *mut c_void;
    }

    pub struct OffscreenGl {
        w: usize,
        h: usize,
        gl: Arc<glow::Context>,
        painter: egui_glow::Painter,
        fbo: glow::Framebuffer,
        color_tex: glow::Texture,
        depth_rbo: glow::Renderbuffer,
        cgl_ctx: CGLContextObj,
    }

    impl OffscreenGl {
        pub fn new(w: usize, h: usize) -> Self {
            let attribs = [
                K_CGL_PFA_OPENGL_PROFILE,
                K_CGL_OGLP_VERSION_3_2_CORE,
                K_CGL_PFA_COLOR_SIZE,
                24,
                K_CGL_PFA_ALPHA_SIZE,
                8,
                K_CGL_PFA_DEPTH_SIZE,
                24,
                K_CGL_PFA_STENCIL_SIZE,
                8,
                K_CGL_PFA_ACCELERATED,
                K_CGL_PFA_ALLOW_OFFLINE_RENDERERS,
                0,
            ];
            let mut pix: CGLPixelFormatObj = std::ptr::null_mut();
            let mut npix: c_int = 0;
            let err =
                unsafe { CGLChoosePixelFormat(attribs.as_ptr(), &raw mut pix, &raw mut npix) };
            assert!(
                err == 0 && !pix.is_null(),
                "CGLChoosePixelFormat failed: {err}"
            );

            let mut cgl_ctx: CGLContextObj = std::ptr::null_mut();
            let err = unsafe { CGLCreateContext(pix, std::ptr::null_mut(), &raw mut cgl_ctx) };
            unsafe {
                CGLDestroyPixelFormat(pix);
            }
            assert!(
                err == 0 && !cgl_ctx.is_null(),
                "CGLCreateContext failed: {err}"
            );
            let err = unsafe { CGLSetCurrentContext(cgl_ctx) };
            assert!(err == 0, "CGLSetCurrentContext failed: {err}");

            let gl_lib_path =
                CString::new("/System/Library/Frameworks/OpenGL.framework/OpenGL").unwrap();
            let handle = unsafe {
                dlopen(gl_lib_path.as_ptr(), 1 /* RTLD_LAZY */)
            };
            assert!(!handle.is_null(), "dlopen OpenGL.framework failed");

            let gl = Arc::new(unsafe {
                glow::Context::from_loader_function(|name| {
                    let c = CString::new(name).unwrap();
                    dlsym(handle, c.as_ptr()).cast_const()
                })
            });

            // Offscreen FBO with RGBA8 texture + DEPTH24_STENCIL8 renderbuffer.
            let (fbo, color_tex, depth_rbo) = unsafe {
                let fbo = gl.create_framebuffer().expect("create_framebuffer");
                gl.bind_framebuffer(glow::FRAMEBUFFER, Some(fbo));

                let color_tex = gl.create_texture().expect("create_texture");
                gl.bind_texture(glow::TEXTURE_2D, Some(color_tex));
                gl.tex_image_2d(
                    glow::TEXTURE_2D,
                    0,
                    glow::RGBA8 as i32,
                    w as i32,
                    h as i32,
                    0,
                    glow::RGBA,
                    glow::UNSIGNED_BYTE,
                    glow::PixelUnpackData::Slice(None),
                );
                gl.tex_parameter_i32(
                    glow::TEXTURE_2D,
                    glow::TEXTURE_MIN_FILTER,
                    glow::LINEAR as i32,
                );
                gl.tex_parameter_i32(
                    glow::TEXTURE_2D,
                    glow::TEXTURE_MAG_FILTER,
                    glow::LINEAR as i32,
                );
                gl.framebuffer_texture_2d(
                    glow::FRAMEBUFFER,
                    glow::COLOR_ATTACHMENT0,
                    glow::TEXTURE_2D,
                    Some(color_tex),
                    0,
                );

                let depth_rbo = gl.create_renderbuffer().expect("create_renderbuffer");
                gl.bind_renderbuffer(glow::RENDERBUFFER, Some(depth_rbo));
                gl.renderbuffer_storage(
                    glow::RENDERBUFFER,
                    glow::DEPTH24_STENCIL8,
                    w as i32,
                    h as i32,
                );
                gl.framebuffer_renderbuffer(
                    glow::FRAMEBUFFER,
                    glow::DEPTH_STENCIL_ATTACHMENT,
                    glow::RENDERBUFFER,
                    Some(depth_rbo),
                );

                let status = gl.check_framebuffer_status(glow::FRAMEBUFFER);
                assert_eq!(
                    status,
                    glow::FRAMEBUFFER_COMPLETE,
                    "FBO incomplete: 0x{status:x}"
                );
                (fbo, color_tex, depth_rbo)
            };

            let painter =
                egui_glow::Painter::new(gl.clone(), "", None, false).expect("egui_glow::Painter");

            Self {
                w,
                h,
                gl,
                painter,
                fbo,
                color_tex,
                depth_rbo,
                cgl_ctx,
            }
        }

        pub fn paint_and_read(
            &mut self,
            prims: &[ClippedPrimitive],
            delta: &egui::TexturesDelta,
            ppp: f32,
            ground: egui::Color32,
        ) -> Vec<u8> {
            unsafe {
                self.gl.bind_framebuffer(glow::FRAMEBUFFER, Some(self.fbo));
                self.gl.viewport(0, 0, self.w as i32, self.h as i32);
                self.gl.disable(glow::SCISSOR_TEST);
                self.gl.clear_color(
                    f32::from(ground.r()) / 255.0,
                    f32::from(ground.g()) / 255.0,
                    f32::from(ground.b()) / 255.0,
                    1.0,
                );
                self.gl.clear_depth_f32(1.0);
                self.gl.clear(
                    glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT | glow::STENCIL_BUFFER_BIT,
                );
            }

            self.painter.paint_and_update_textures(
                [self.w as u32, self.h as u32],
                ppp,
                prims,
                delta,
            );

            let mut raw = vec![0u8; self.w * self.h * 4];
            unsafe {
                self.gl.bind_framebuffer(glow::FRAMEBUFFER, Some(self.fbo));
                self.gl.finish();
                self.gl.read_pixels(
                    0,
                    0,
                    self.w as i32,
                    self.h as i32,
                    glow::RGBA,
                    glow::UNSIGNED_BYTE,
                    glow::PixelPackData::Slice(Some(&mut raw)),
                );
            }

            let row_bytes = self.w * 4;
            let mut flipped = vec![0u8; raw.len()];
            for y in 0..self.h {
                let src = (self.h - 1 - y) * row_bytes;
                let dst = y * row_bytes;
                flipped[dst..dst + row_bytes].copy_from_slice(&raw[src..src + row_bytes]);
            }
            for px in flipped.chunks_exact_mut(4) {
                px[3] = 255;
            }
            flipped
        }
    }

    impl Drop for OffscreenGl {
        fn drop(&mut self) {
            self.painter.destroy();
            unsafe {
                self.gl.delete_framebuffer(self.fbo);
                self.gl.delete_texture(self.color_tex);
                self.gl.delete_renderbuffer(self.depth_rbo);
                CGLSetCurrentContext(std::ptr::null_mut());
                CGLDestroyContext(self.cgl_ctx);
            }
        }
    }
}

fn save_png(path: &Path, w: u32, h: u32, rgba: &[u8]) {
    let file = File::create(path).expect("create png");
    let mut enc = png::Encoder::new(BufWriter::new(file), w, h);
    enc.set_color(png::ColorType::Rgba);
    enc.set_depth(png::BitDepth::Eight);
    let mut writer = enc.write_header().expect("png header");
    writer.write_image_data(rgba).expect("png write");
}

fn capture_page(
    gl: &mut cgl::OffscreenGl,
    snap: &mut SnapshotGui,
    out_dir: &Path,
    filename: &str,
    time_s: f64,
    w: u32,
    h: u32,
) {
    let mut final_rgba = None;
    for i in 0..3 {
        let out = snap.run_frame(time_s + f64::from(i) * 0.016, NATIVE_PPP);
        let prims = snap.ctx().tessellate(out.shapes, out.pixels_per_point);
        let ground = Skin::current(snap.ctx()).ground;
        let rgba = gl.paint_and_read(&prims, &out.textures_delta, out.pixels_per_point, ground);
        if i == 2 {
            final_rgba = Some(rgba);
        }
    }
    let path = out_dir.join(filename);
    save_png(&path, w, h, final_rgba.as_ref().expect("rendered frame"));
    println!("Saved {}", path.display());
}

fn resolve_fw_path() -> PathBuf {
    if let Ok(p) = std::env::var("SYNTH_FW_PATH") {
        let pb = PathBuf::from(p);
        if pb.is_file() {
            return pb;
        }
    }
    for candidate in ["private-os/SUNOS_202.MID", "SUNOS_202.MID"] {
        let pb = PathBuf::from(candidate);
        if pb.is_file() {
            return pb;
        }
    }
    panic!("Set SYNTH_FW_PATH=/path/to/SUNOS_202.MID (or place it in private-os/)");
}

/// A library of made-up banks, apart from the user's own.
fn demo_library() -> Place {
    let place = Place {
        data: std::env::temp_dir().join("sunbox-screenshots"),
        old_bank: None,
    };
    if place.load().banks.is_empty() {
        let names = [
            "Slow Glass",
            "Copper Pad",
            "Low Tide",
            "Two Suns",
            "Wire Bass",
        ];
        let files = [("Evening Set", 256u16), ("Basses", 40), ("Finds", 3)].map(|(bank, n)| {
            let singles = (0..n).map(|i| {
                let mut words = init_patch::single();
                words[0x13] = i;
                let name = names[usize::from(i) % names.len()];
                let name = if i < 5 {
                    name.to_owned()
                } else {
                    format!("{name} {}", i / 5 + 1)
                };
                encode_ascii_name(&name, &mut words[0x3A..]);
                words
            });
            let presets = PresetBank {
                singles: singles.collect(),
                multis: vec![init_patch::multi(); if n == 256 { 128 } else { 0 }],
            };
            let file = place.data.join(format!("{bank}.syx"));
            presets.save_to(&file).expect("write demo bank");
            file
        });
        assert!(!place.import(&files).failed());
    }
    place
}

pub fn main() {
    let out_dir = std::env::args()
        .nth(1)
        .map_or_else(|| PathBuf::from("screenshots"), PathBuf::from);
    std::fs::create_dir_all(&out_dir).expect("create out dir");

    let (win_w, win_h) = scale::size_for(scale::DEFAULT_SCALE);
    let w = (win_w as f32 * NATIVE_PPP).round() as usize;
    let h = (win_h as f32 * NATIVE_PPP).round() as usize;
    let mut gl = cgl::OffscreenGl::new(w, h);

    // 1. Capture first-launch BYO OS onboarding screen (NoFirmware state).
    {
        let params = Arc::new(SunboxParams::default());
        let settings = Settings {
            firmware_path: None,
            bg3d_enabled: true,
            ..Settings::default()
        };
        let shared = Arc::new(Shared::new(settings, demo_library()));
        shared
            .status
            .store(EngineStatus::NoFirmware as u8, Ordering::Release);
        let mut snap = SnapshotGui::new(params, shared);
        snap.set_page(0);
        capture_page(
            &mut gl,
            &mut snap,
            &out_dir,
            "00_onboarding.png",
            1.0,
            w as u32,
            h as u32,
        );
    }

    // 2. Boot unmodified synth OS v2.02 + CC0 1.0 Wave Flash on real silicon worker.
    let fw_path = resolve_fw_path();
    let settings = Settings {
        firmware_path: Some(fw_path),
        bg3d_enabled: true,
        ..Settings::default()
    };
    let mut worker = EngineWorker::spawn(settings, demo_library());
    let shared = Arc::clone(&worker.shared);

    let deadline = Instant::now() + Duration::from_secs(15);
    while shared.status() != EngineStatus::Running {
        assert!(
            Instant::now() < deadline,
            "synth OS boot timed out (status={:?}, err={:?})",
            shared.status(),
            shared.last_error.lock().ok()
        );
        std::thread::sleep(Duration::from_millis(10));
    }

    // Open filter resonance/cutoff slightly and play a rich 4-voice chord (C3 + G3 + D4 + E4)
    // so the live ANALYZER captures real PIC17C44 + TMS320C25 + CB-SPMP VCO audio!
    shared.send(Control::ControlChange { cc: 24, value: 96 }); // Cutoff
    shared.send(Control::ControlChange { cc: 25, value: 44 }); // Resonance
    shared.send(Control::ControlChange { cc: 20, value: 96 }); // RCO1 Level
    shared.send(Control::ControlChange { cc: 21, value: 84 }); // RCO2 Level
    shared.send(Control::ControlChange { cc: 16, value: 112 }); // VCO1 Level
    shared.send(Control::ControlChange { cc: 17, value: 108 }); // VCO2 Level
    shared.send(Control::ControlChange { cc: 5, value: 68 }); // VCO2 Fine detune
    shared.analyzer.set_sample_rate(44_100.0);

    for &note in &[48u8, 55, 62, 64] {
        shared.send(Control::Midi([0x90, note, 112], 3));
    }
    shared.wake();

    let mut collected = 0usize;
    let mut peak = 0.0f32;
    let mut chord = Vec::with_capacity(16_384);
    let audio_deadline = Instant::now() + Duration::from_secs(10);
    while collected < 16_384 {
        assert!(
            Instant::now() < audio_deadline,
            "Timed out waiting for 16,384 silicon audio frames (got {collected})"
        );
        if let Some((l, r)) = worker.pop_stereo() {
            shared.analyzer.push(l, r);
            peak = peak.max(l.abs()).max(r.abs());
            chord.push((l, r));
            collected += 1;
        } else {
            shared.wake();
            std::thread::sleep(Duration::from_millis(1));
        }
    }
    println!("Captured {collected} live silicon audio frames (peak={peak:.4})");
    assert!(
        peak > 0.01,
        "Expected audible silicon signal, got peak={peak}"
    );

    // Seed interesting routing slots & filter morph for visual inspection of live curves.
    let params = Arc::new(SunboxParams::default());
    {
        let mut patch = params.persisted_patch.lock().unwrap();
        patch.adopt_init_patch();
        "Slow Glass".clone_into(&mut patch.name);
        patch.pole_lp = [true, true, false, true];
        patch.routing_slots = [
            [8, 4, 5, 5], // R1: LFO1 + ENV2 * ENV2 -> CUTOFF
            [1, 2, 4, 1], // R2: VCO1 SAW + VCO2 PLS * ENV1 -> VCO1 FM
            [0, 8, 4, 3], // R3: LFO2 * ENV1 -> VCO1 PW
            [3, 3, 7, 7], // R4: RCO1 + RCO2 * LFO1 -> VCF IN
        ];
    }

    "Slow Glass".clone_into(&mut shared.patch_name.lock().unwrap());

    // Request live TMS320C25 Wave Flash preview for RCO / ROM pages.
    shared.send(Control::RequestWavePreview {
        rco_bank: 0,
        rco1_wave: 2,
        rco2_wave: 14,
        rom_bank: 0,
        rom_wave: 2,
    });
    std::thread::sleep(Duration::from_millis(40));

    let mut snap = SnapshotGui::new(params, Arc::clone(&shared));

    let pages: &[(usize, usize, bool, &str)] = &[
        (0, 0, false, "home.png"),
        (1, 0, false, "vco.png"),
        (2, 0, false, "rco.png"),
        (3, 0, false, "filter.png"),
        (4, 0, false, "env_lfo.png"),
        (5, 0, false, "routing.png"),
        (5, 1, false, "routing_ctrl.png"),
        (5, 2, false, "routing_vel.png"),
        (7, 0, false, "patches.png"),
        (7, 1, false, "patches_banks.png"),
        (7, 2, false, "patches_store.png"),
        (7, 3, false, "patches_remove.png"),
        (7, 0, true, "patches_multi.png"),
        (8, 0, false, "rom.png"),
        (9, 0, false, "analyzer.png"),
        (10, 0, false, "setup.png"),
    ];

    let only_filter = std::env::args().nth(2);
    for (idx, &(page, routing_sub, multi_mode, filename)) in pages.iter().enumerate() {
        if let Some(ref f) = only_filter
            && !filename.contains(f.as_str())
        {
            continue;
        }
        snap.set_page(page);
        snap.set_routing_subview(routing_sub);
        snap.set_managing_banks(page == 7 && routing_sub % 2 == 1);
        snap.set_asking(page == 7 && routing_sub >= 2);
        snap.set_multi_mode(multi_mode);
        capture_page(
            &mut gl,
            &mut snap,
            &out_dir,
            filename,
            2.0 + idx as f64 * 0.5,
            w as u32,
            h as u32,
        );
    }

    // The SAT page has settings of its own, and its meters show the chord.
    for (on, mid_side, filename) in [
        (false, false, "sat_off.png"),
        (true, false, "sat.png"),
        (true, true, "sat_mid_side.png"),
    ] {
        if only_filter
            .as_ref()
            .is_some_and(|f| !filename.contains(f.as_str()))
        {
            continue;
        }
        let mut params = SunboxParams::default();
        params.saturation.on = BoolParam::new("", on);
        params.saturation.mid_side = BoolParam::new("", mid_side);
        let range = |min, max| IntRange::Linear { min, max };
        params.saturation.main.drive = IntParam::new("", 18, range(0, 36)).with_unit(" dB");
        params.saturation.main.even = IntParam::new("", 24, range(-100, 100)).with_unit(" %");
        let mut saturation = Saturation::new(44_100.0);
        saturation.reset(&params.saturation);
        for &(l, r) in &chord {
            saturation.process(l, r);
        }
        saturation.write_meters(&shared.saturation);
        let mut snap = SnapshotGui::new(Arc::new(params), Arc::clone(&shared));
        snap.set_page(6);
        capture_page(
            &mut gl, &mut snap, &out_dir, filename, 2.0, w as u32, h as u32,
        );
    }

    drop(worker);
    println!(
        "All Retina screenshots rendered cleanly to {}",
        out_dir.display()
    );
}
