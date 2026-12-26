//! Native OpenGL 3.2 Core architectural hidden-line 3D hardware background renderer.
//!
//! Renders the embedded watertight Sculta CAD model (`assets/sunbox_cad.glb`) of the
//! Sunbox behind the `zerosize-ui` faceplate with:
//! - Two-pass hidden-line removal driven dynamically by `zerosize_ui::Skin::current(ctx)`
//!   (`skin.ground` opaque depth occluder + subtle `skin.ink` drafting creases & silhouettes)
//! - GPU view-dependent 1 px contour silhouettes for the 40 cylindrical knobs, 43 round
//!   tactile buttons, curved front sheet-steel apron, and beveled walnut side cheeks
//! - Drafting floor dot-matrix, orthogonal datum rules, rotating 470 × 290 mm CAD witness
//!   lines, BPM-pulsed hardware LEDs & 3-digit 7-segment display (`skin.accent`), filter
//!   cutoff scanning frame, and per-tab 3D focus callout brackets for all 9 Sunbox views.
//! - Layering inside `plate.shrink(1.0)` from `zerosize_ui::faceplate(ui)` or directly via
//!   `zerosize_ui::Backdrop` / `zerosize_ui::faceplate_with`.

#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::cast_sign_loss,
    clippy::cast_possible_wrap,
    clippy::doc_markdown,
    clippy::many_single_char_names,
    clippy::similar_names,
    clippy::too_many_lines
)]

use std::collections::HashMap;
use std::mem::size_of;
use std::sync::{Arc, Mutex, OnceLock, Weak};
use std::time::{Duration, Instant};

use nih_plug_egui::egui::{self, Color32, PaintCallback, Rect, Shape, Ui};
use nih_plug_egui::egui_glow::{self, glow};
use zerosize_ui::{Backdrop, Skin};

// --------------------------------------------------------------------------- constants & palette

const HARDWARE_GLB: &[u8] = include_bytes!("../assets/sunbox_cad.glb");

/// Ambient 3D background repaint cadence (~30 FPS) when idle.
pub const AMBIENT_BG_REPAINT_INTERVAL: Duration = Duration::from_millis(33);

const FOG_DENSITY: f32 = 0.012;

// Normalized model dimensions (470 mm × 177.8 mm × 298.5 mm scaled by 17.5 -> ~8.23 × 3.11 × 5.22).
const MODEL_SCALE: f32 = 17.5;
const BOX_W: f32 = 0.470 * MODEL_SCALE;
const BOX_H: f32 = 0.1778 * MODEL_SCALE;
const BOX_D: f32 = 0.2985 * MODEL_SCALE;
const FLOOR_Y: f32 = -2.10;

/// Display-sRGB `[r, g, b]` in `0.0..=1.0` for `RGBA8` OpenGL framebuffers (matches `egui`'s
/// `Color32` faceplate fill bit-for-bit with zero seam).
#[inline]
fn srgb_f32(c: Color32) -> [f32; 3] {
    [
        f32::from(c.r()) / 255.0,
        f32::from(c.g()) / 255.0,
        f32::from(c.b()) / 255.0,
    ]
}

/// Linear blend between two `[f32; 3]` RGB colors.
#[inline]
fn mix_rgb(a: [f32; 3], b: [f32; 3], t: f32) -> [f32; 3] {
    let t = t.clamp(0.0, 1.0);
    [
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
        a[2] + (b[2] - a[2]) * t,
    ]
}

/// Skin-derived sRGB shader palette (zero hardcoded RGB constants).
#[derive(Debug, Clone, Copy)]
struct SkinPalette {
    ground: [f32; 3],
    line_primary: [f32; 3],
    line_control: [f32; 3],
    line_detail: [f32; 3],
    accent: [f32; 3],
    accent_soft: [f32; 3],
    is_light_ground: bool,
}

impl SkinPalette {
    fn from_skin(skin: Skin) -> Self {
        let ground = srgb_f32(skin.ground);
        let ink = srgb_f32(skin.ink);
        let accent = srgb_f32(skin.accent);
        let is_light_ground = Skin::contrast(skin.ground, Color32::BLACK)
            > Skin::contrast(skin.ground, Color32::WHITE);

        // Keep architectural lines crisp & readable on light satin-white (`#F2F0EC`) as well as
        // dark studio (`#0A0A0A`) and blueprint (`#1E4DA8`) skins.
        let line_control = ink;
        let line_primary = mix_rgb(ground, ink, 0.82);
        let line_detail = mix_rgb(ground, ink, 0.62);
        let accent_soft = mix_rgb(accent, ink, 0.16);

        Self {
            ground,
            line_primary,
            line_control,
            line_detail,
            accent,
            accent_soft,
            is_light_ground,
        }
    }
}

/// Active Sunbox editor tab mapped to a 3D hardware focus preset.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum BgView {
    Home,
    Vco,
    Rco,
    Filter,
    EnvLfo,
    Routing,
    Sat,
    Patches,
    Rom,
    Analyzer,
    Setup,
}

impl BgView {
    /// All 11 Sunbox views in canonical tab-bar order.
    pub const ALL: [Self; 11] = [
        Self::Home,
        Self::Vco,
        Self::Rco,
        Self::Filter,
        Self::EnvLfo,
        Self::Routing,
        Self::Sat,
        Self::Patches,
        Self::Rom,
        Self::Analyzer,
        Self::Setup,
    ];

    /// Maps a tab index (`0..11`) to its corresponding [`BgView`].
    #[must_use]
    pub const fn from_page(page: usize) -> Self {
        match page {
            1 => Self::Vco,
            2 => Self::Rco,
            3 => Self::Filter,
            4 => Self::EnvLfo,
            5 => Self::Routing,
            6 => Self::Sat,
            7 => Self::Patches,
            8 => Self::Rom,
            9 => Self::Analyzer,
            10 => Self::Setup,
            _ => Self::Home,
        }
    }
}

/// Live parameters driven from the synth editor & engine telemetry.
#[derive(Debug, Clone, Copy)]
pub struct BgParams {
    pub cutoff: f32,
    pub resonance: f32,
    pub morph: f32,
    pub energy: f32,
    pub speed: f32,
    pub bpm: f32,
    pub pointer_parallax: bool,
}

impl Default for BgParams {
    fn default() -> Self {
        Self {
            cutoff: 0.62,
            resonance: 0.25,
            morph: 0.35,
            energy: 0.65,
            speed: 0.65,
            bpm: 120.0,
            pointer_parallax: true,
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct IntensityValues {
    primary_alpha: f32,
    control_alpha: f32,
    detail_alpha: f32,
    xray_alpha: f32,
    floor_alpha: f32,
    accent_alpha: f32,
    occluder_enabled: bool,
}

impl IntensityValues {
    const fn off() -> Self {
        Self {
            primary_alpha: 0.0,
            control_alpha: 0.0,
            detail_alpha: 0.0,
            xray_alpha: 0.0,
            floor_alpha: 0.0,
            accent_alpha: 0.0,
            occluder_enabled: false,
        }
    }

    const fn subtle() -> Self {
        Self {
            primary_alpha: 0.135,
            control_alpha: 0.155,
            detail_alpha: 0.095,
            xray_alpha: 0.03,
            floor_alpha: 0.065,
            accent_alpha: 0.20,
            occluder_enabled: true,
        }
    }

    const fn for_enabled(enabled: bool) -> Self {
        if enabled { Self::subtle() } else { Self::off() }
    }
}

#[derive(Debug, Clone, Copy)]
struct FocusBox {
    x: f32,
    y: f32,
    z: f32,
    w: f32,
    h: f32,
    d: f32,
}

#[derive(Debug, Clone, Copy)]
struct ViewPreset {
    cam_pos: [f32; 3],
    look_at: [f32; 3],
    base_yaw: f32,
    sway_amp: f32,
    spin_speed: f32,
    cutoff_alpha: f32,
    hover_tilt_x: f32,
    focus_box: Option<FocusBox>,
}

const fn view_preset(view: BgView) -> ViewPreset {
    match view {
        // Hero 3/4 overview of the sloped satin-white desktop console + walnut cheeks.
        BgView::Home => ViewPreset {
            cam_pos: [12.5, 13.5, 24.5],
            look_at: [0.0, -0.20, 0.0],
            base_yaw: -0.22,
            sway_amp: 0.34,
            spin_speed: 0.062,
            cutoff_alpha: 0.22,
            hover_tilt_x: 0.05,
            focus_box: None,
        },
        // Front-left upper VCO 1 & VCO 2 analog oscillator bank.
        BgView::Vco => ViewPreset {
            cam_pos: [-8.2, 8.0, 12.8],
            look_at: [-2.30, 0.85, -0.58],
            base_yaw: 0.0,
            sway_amp: 0.045,
            spin_speed: 0.05,
            cutoff_alpha: 0.0,
            hover_tilt_x: 0.02,
            focus_box: Some(FocusBox {
                x: -2.30,
                y: 0.92,
                z: -0.58,
                w: 2.55,
                h: 0.58,
                d: 1.18,
            }),
        },
        // Left-middle RCO 1 & RCO 2 digital wavetable controls + 2×24 LCD.
        BgView::Rco => ViewPreset {
            cam_pos: [-7.4, 7.6, 13.4],
            look_at: [-2.30, 0.55, 0.50],
            base_yaw: 0.0,
            sway_amp: 0.045,
            spin_speed: 0.048,
            cutoff_alpha: 0.0,
            hover_tilt_x: 0.02,
            focus_box: Some(FocusBox {
                x: -2.30,
                y: 0.58,
                z: 0.50,
                w: 2.45,
                h: 0.48,
                d: 1.10,
            }),
        },
        // Center 4-pole X-Pole Filter section (Cutoff/Reso/Structure/Poles 1..4/Morph).
        BgView::Filter => ViewPreset {
            cam_pos: [2.4, 8.8, 12.4],
            look_at: [0.0, 0.98, -1.10],
            base_yaw: 0.0,
            sway_amp: 0.04,
            spin_speed: 0.045,
            cutoff_alpha: 0.92,
            hover_tilt_x: 0.02,
            focus_box: Some(FocusBox {
                x: 0.0,
                y: 1.04,
                z: -1.10,
                w: 1.95,
                h: 0.72,
                d: 2.05,
            }),
        },
        // Right-upper ENV 1 Filter, ENV 2 Amp, LFO 1 & LFO 2 modulator bank.
        BgView::EnvLfo => ViewPreset {
            cam_pos: [8.8, 8.4, 12.6],
            look_at: [2.36, 0.85, -0.58],
            base_yaw: 0.0,
            sway_amp: 0.045,
            spin_speed: 0.048,
            cutoff_alpha: 0.0,
            hover_tilt_x: 0.02,
            focus_box: Some(FocusBox {
                x: 2.36,
                y: 0.92,
                z: -0.58,
                w: 2.35,
                h: 0.72,
                d: 2.05,
            }),
        },
        // Lower-right 4×8 Analog Routing System LED matrix & selector buttons.
        BgView::Routing => ViewPreset {
            cam_pos: [7.6, 8.2, 13.8],
            look_at: [2.36, 0.32, 1.25],
            base_yaw: 0.0,
            sway_amp: 0.04,
            spin_speed: 0.045,
            cutoff_alpha: 0.0,
            hover_tilt_x: 0.015,
            focus_box: Some(FocusBox {
                x: 2.36,
                y: 0.34,
                z: 1.25,
                w: 2.45,
                h: 0.46,
                d: 1.50,
            }),
        },
        // The stereo mix output at the rear, from the side: the saturator comes after it.
        BgView::Sat => ViewPreset {
            cam_pos: [12.4, 9.8, -17.5],
            look_at: [2.30, -0.18, -2.40],
            base_yaw: 0.0,
            sway_amp: 0.045,
            spin_speed: 0.045,
            cutoff_alpha: 0.0,
            hover_tilt_x: -0.015,
            focus_box: Some(FocusBox {
                x: 1.98,
                y: -0.18,
                z: -2.58,
                w: 2.55,
                h: 0.52,
                d: 0.45,
            }),
        },
        // Lower-left/center 2×24 LCD, 4 Soft Encoders & 3-digit 7-segment Program section.
        BgView::Patches => ViewPreset {
            cam_pos: [-4.6, 7.6, 15.2],
            look_at: [-1.20, 0.30, 1.30],
            base_yaw: 0.0,
            sway_amp: 0.04,
            spin_speed: 0.045,
            cutoff_alpha: 0.0,
            hover_tilt_x: 0.015,
            focus_box: Some(FocusBox {
                x: -1.20,
                y: 0.35,
                z: 1.32,
                w: 4.45,
                h: 0.46,
                d: 1.42,
            }),
        },
        // Rear-center PCMCIA Wave Flash / RCO Memory expansion slot.
        BgView::Rom => ViewPreset {
            cam_pos: [-1.4, 5.8, -14.2],
            look_at: [-0.45, -0.10, -2.55],
            base_yaw: 0.0,
            sway_amp: 0.045,
            spin_speed: 0.045,
            cutoff_alpha: 0.0,
            hover_tilt_x: -0.015,
            focus_box: Some(FocusBox {
                x: -0.45,
                y: -0.10,
                z: -2.58,
                w: 2.25,
                h: 0.52,
                d: 0.45,
            }),
        },
        // Rear audio output panel: 8 Individual Voice Outs + Headphone + Stereo Mix Out.
        BgView::Analyzer => ViewPreset {
            cam_pos: [7.8, 5.4, -14.8],
            look_at: [1.95, -0.18, -2.55],
            base_yaw: 0.0,
            sway_amp: 0.045,
            spin_speed: 0.045,
            cutoff_alpha: 0.0,
            hover_tilt_x: -0.015,
            focus_box: Some(FocusBox {
                x: 1.98,
                y: -0.18,
                z: -2.58,
                w: 3.85,
                h: 0.62,
                d: 0.45,
            }),
        },
        // Rear system panel: IEC AC power inlet, switch, PCMCIA slot & MIDI In/Out/Thru.
        BgView::Setup => ViewPreset {
            cam_pos: [-8.0, 5.2, -15.2],
            look_at: [-1.95, -0.22, -2.55],
            base_yaw: 0.0,
            sway_amp: 0.04,
            spin_speed: 0.04,
            cutoff_alpha: 0.0,
            hover_tilt_x: -0.015,
            focus_box: Some(FocusBox {
                x: -1.98,
                y: -0.22,
                z: -2.58,
                w: 3.65,
                h: 1.45,
                d: 0.45,
            }),
        },
    }
}

#[inline]
fn lerp(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}

// --------------------------------------------------------------------------- minimal 3D math

/// Column-major 4×4 matrix matching OpenGL conventions.
type Mat4 = [f32; 16];

#[cfg(test)]
const MAT4_IDENTITY: Mat4 = [
    1.0, 0.0, 0.0, 0.0, //
    0.0, 1.0, 0.0, 0.0, //
    0.0, 0.0, 1.0, 0.0, //
    0.0, 0.0, 0.0, 1.0,
];

fn mat4_mul(a: &Mat4, b: &Mat4) -> Mat4 {
    let mut out = [0.0_f32; 16];
    for col in 0..4 {
        for row in 0..4 {
            out[col * 4 + row] = a[row] * b[col * 4]
                + a[4 + row] * b[col * 4 + 1]
                + a[8 + row] * b[col * 4 + 2]
                + a[12 + row] * b[col * 4 + 3];
        }
    }
    out
}

fn mat4_translate(x: f32, y: f32, z: f32) -> Mat4 {
    [
        1.0, 0.0, 0.0, 0.0, //
        0.0, 1.0, 0.0, 0.0, //
        0.0, 0.0, 1.0, 0.0, //
        x, y, z, 1.0,
    ]
}

fn mat4_rot_x(rad: f32) -> Mat4 {
    let (s, c) = rad.sin_cos();
    [
        1.0, 0.0, 0.0, 0.0, //
        0.0, c, s, 0.0, //
        0.0, -s, c, 0.0, //
        0.0, 0.0, 0.0, 1.0,
    ]
}

fn mat4_rot_y(rad: f32) -> Mat4 {
    let (s, c) = rad.sin_cos();
    [
        c, 0.0, -s, 0.0, //
        0.0, 1.0, 0.0, 0.0, //
        s, 0.0, c, 0.0, //
        0.0, 0.0, 0.0, 1.0,
    ]
}

fn mat4_rot_z(rad: f32) -> Mat4 {
    let (s, c) = rad.sin_cos();
    [
        c, s, 0.0, 0.0, //
        -s, c, 0.0, 0.0, //
        0.0, 0.0, 1.0, 0.0, //
        0.0, 0.0, 0.0, 1.0,
    ]
}

fn vec3_sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn vec3_cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn vec3_dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn vec3_normalize(v: [f32; 3]) -> [f32; 3] {
    let len = vec3_dot(v, v).sqrt();
    if len > 1e-12 {
        [v[0] / len, v[1] / len, v[2] / len]
    } else {
        [0.0, 0.0, 0.0]
    }
}

fn mat4_perspective(fov_deg: f32, aspect: f32, near: f32, far: f32) -> Mat4 {
    let f = 1.0 / (fov_deg.to_radians() * 0.5).tan();
    let nf = 1.0 / (near - far);
    [
        f / aspect.max(1e-4),
        0.0,
        0.0,
        0.0,
        0.0,
        f,
        0.0,
        0.0,
        0.0,
        0.0,
        (far + near) * nf,
        -1.0,
        0.0,
        0.0,
        2.0 * far * near * nf,
        0.0,
    ]
}

fn mat4_look_at(eye: [f32; 3], target: [f32; 3], up: [f32; 3]) -> Mat4 {
    let f = vec3_normalize(vec3_sub(target, eye));
    let s = vec3_normalize(vec3_cross(f, up));
    let u = vec3_cross(s, f);
    [
        s[0],
        u[0],
        -f[0],
        0.0,
        s[1],
        u[1],
        -f[1],
        0.0,
        s[2],
        u[2],
        -f[2],
        0.0,
        -vec3_dot(s, eye),
        -vec3_dot(u, eye),
        vec3_dot(f, eye),
        1.0,
    ]
}

// --------------------------------------------------------------------------- GLB & edge extractor

#[repr(C)]
#[derive(Debug, Clone, Copy)]
struct PosVertex([f32; 3]);

#[repr(C)]
#[derive(Debug, Clone, Copy)]
struct SilVertex {
    pos: [f32; 3],
    mid: [f32; 3],
    n_a: [f32; 3],
    n_b: [f32; 3],
}

struct HardwareGeometry {
    occluder_verts: Vec<PosVertex>,
    occluder_indices: Vec<u32>,
    lit_led_verts: Vec<PosVertex>,
    lit_led_indices: Vec<u32>,
    lit_seg7_verts: Vec<PosVertex>,
    lit_seg7_indices: Vec<u32>,
    primary_creases: Vec<PosVertex>,
    control_creases: Vec<PosVertex>,
    detail_creases: Vec<PosVertex>,
    xray_creases: Vec<PosVertex>,
    primary_sils: Vec<SilVertex>,
    control_sils: Vec<SilVertex>,
    detail_sils: Vec<SilVertex>,
    floor_dots: Vec<PosVertex>,
    floor_rules: Vec<PosVertex>,
    dim_lines: Vec<PosVertex>,
    cutoff_slice: Vec<PosVertex>,
}

fn is_primary_mesh(name: &str) -> bool {
    matches!(
        name,
        "chassis_body" | "wood_cheeks" | "lcd_bezel" | "seg7_bezel"
    )
}

fn is_control_mesh(name: &str) -> bool {
    matches!(name, "knobs" | "buttons")
}

fn is_xray_mesh(name: &str) -> bool {
    matches!(name, "chassis_body" | "wood_cheeks")
}

fn skip_occlude(name: &str) -> bool {
    matches!(
        name,
        "display_segs_lit" | "leds_lit" | "leds_off" | "lcd_screen" | "seg7_window"
    )
}

fn skip_edges(name: &str) -> bool {
    matches!(name, "display_segs_lit" | "leds_lit" | "leds_off")
}

struct RawMesh {
    name: String,
    positions: Vec<[f32; 3]>,
    indices: Vec<u32>,
}

fn parse_glb(bytes: &[u8]) -> Vec<RawMesh> {
    assert!(bytes.len() >= 20 && &bytes[0..4] == b"glTF", "invalid GLB");
    let json_len = u32::from_le_bytes(bytes[12..16].try_into().expect("4 bytes")) as usize;
    assert_eq!(&bytes[16..20], b"JSON", "missing GLB JSON chunk");
    let json_end = 20 + json_len;
    let doc: serde_json::Value =
        serde_json::from_slice(&bytes[20..json_end]).expect("valid GLB JSON");

    let bin_header = json_end;
    let bin_len = u32::from_le_bytes(
        bytes[bin_header..bin_header + 4]
            .try_into()
            .expect("4 bytes"),
    ) as usize;
    assert_eq!(&bytes[bin_header + 4..bin_header + 8], b"BIN\0");
    let bin = &bytes[bin_header + 8..bin_header + 8 + bin_len];

    let accessors = doc["accessors"].as_array().expect("accessors");
    let buffer_views = doc["bufferViews"].as_array().expect("bufferViews");
    let meshes = doc["meshes"].as_array().expect("meshes");
    let nodes = doc["nodes"].as_array().expect("nodes");

    let accessor_slice = |idx: usize| -> (&[u8], usize, u64) {
        let acc = &accessors[idx];
        let bv_idx = acc["bufferView"].as_u64().expect("bufferView") as usize;
        let bv = &buffer_views[bv_idx];
        let bv_offset = bv["byteOffset"].as_u64().unwrap_or(0) as usize;
        let acc_offset = acc["byteOffset"].as_u64().unwrap_or(0) as usize;
        let count = acc["count"].as_u64().expect("count") as usize;
        let comp_type = acc["componentType"].as_u64().expect("componentType");
        (&bin[bv_offset + acc_offset..], count, comp_type)
    };

    let mut out = Vec::with_capacity(nodes.len());
    for node in nodes {
        let Some(mesh_idx) = node["mesh"].as_u64() else {
            continue;
        };
        let name = node["name"].as_str().unwrap_or("").to_owned();
        let prim = &meshes[mesh_idx as usize]["primitives"][0];
        let pos_idx = prim["attributes"]["POSITION"].as_u64().expect("POSITION") as usize;
        let (pos_bytes, pos_count, pos_type) = accessor_slice(pos_idx);
        assert_eq!(pos_type, 5126, "expected f32 POSITION");
        let mut positions = Vec::with_capacity(pos_count);
        for i in 0..pos_count {
            let b = &pos_bytes[i * 12..i * 12 + 12];
            positions.push([
                f32::from_le_bytes(b[0..4].try_into().expect("4")),
                f32::from_le_bytes(b[4..8].try_into().expect("4")),
                f32::from_le_bytes(b[8..12].try_into().expect("4")),
            ]);
        }

        let indices = if let Some(idx_acc) = prim["indices"].as_u64() {
            let (idx_bytes, idx_count, idx_type) = accessor_slice(idx_acc as usize);
            let mut indices = Vec::with_capacity(idx_count);
            match idx_type {
                5123 => {
                    for i in 0..idx_count {
                        let b = &idx_bytes[i * 2..i * 2 + 2];
                        indices.push(u32::from(u16::from_le_bytes([b[0], b[1]])));
                    }
                }
                5125 => {
                    for i in 0..idx_count {
                        let b = &idx_bytes[i * 4..i * 4 + 4];
                        indices.push(u32::from_le_bytes([b[0], b[1], b[2], b[3]]));
                    }
                }
                other => panic!("unsupported index component type {other}"),
            }
            indices
        } else {
            (0..pos_count as u32).collect()
        };

        out.push(RawMesh {
            name,
            positions,
            indices,
        });
    }
    out
}

#[derive(Clone, Copy)]
struct EdgeRec {
    a: usize,
    b: usize,
    n1: [f32; 3],
    n2: [f32; 3],
    count: u32,
}

/// Welded architectural edge extractor.
///
/// Welds vertices at 0.01 mm (`1e5` quantization in meters), splits edges into sharp creases
/// (`> threshold_deg` + open seams) and smooth curved-surface edges (`dot < 0.9997`) with
/// per-edge midpoint and adjacent face normals, then bakes the centered model scale transform.
fn extract_blueprint_edges(
    positions: &[[f32; 3]],
    indices: &[u32],
    threshold_deg: f32,
    center: [f32; 3],
    creases_out: &mut Vec<PosVertex>,
    sils_out: &mut Vec<SilVertex>,
    xray_out: Option<&mut Vec<PosVertex>>,
) {
    const QUANT: f64 = 1e5;
    let mut vert_map: HashMap<(i64, i64, i64), usize> = HashMap::with_capacity(positions.len());
    let mut unique_pos: Vec<[f32; 3]> = Vec::with_capacity(positions.len());
    let mut welded_ids: Vec<usize> = Vec::with_capacity(positions.len());

    for &p in positions {
        let key = (
            (f64::from(p[0]) * QUANT).round() as i64,
            (f64::from(p[1]) * QUANT).round() as i64,
            (f64::from(p[2]) * QUANT).round() as i64,
        );
        let id = *vert_map.entry(key).or_insert_with(|| {
            let id = unique_pos.len();
            unique_pos.push(p);
            id
        });
        welded_ids.push(id);
    }

    let tri_count = indices.len() / 3;
    let mut edges: HashMap<(usize, usize), EdgeRec> = HashMap::with_capacity(tri_count * 2);

    for t in 0..tri_count {
        let w0 = welded_ids[indices[t * 3] as usize];
        let w1 = welded_ids[indices[t * 3 + 1] as usize];
        let w2 = welded_ids[indices[t * 3 + 2] as usize];
        if w0 == w1 || w1 == w2 || w2 == w0 {
            continue;
        }
        let v0 = unique_pos[w0];
        let v1 = unique_pos[w1];
        let v2 = unique_pos[w2];
        let e1 = vec3_sub(v1, v0);
        let e2 = vec3_sub(v2, v0);
        let n_raw = vec3_cross(e1, e2);
        let len_sq = vec3_dot(n_raw, n_raw);
        if len_sq < 1e-18 {
            continue;
        }
        let inv_len = len_sq.sqrt().recip();
        let n = [n_raw[0] * inv_len, n_raw[1] * inv_len, n_raw[2] * inv_len];

        for (u, v) in [(w0, w1), (w1, w2), (w2, w0)] {
            let (a, b) = if u < v { (u, v) } else { (v, u) };
            edges
                .entry((a, b))
                .and_modify(|rec| {
                    if rec.count == 1 {
                        rec.n2 = n;
                    }
                    rec.count += 1;
                })
                .or_insert(EdgeRec {
                    a,
                    b,
                    n1: n,
                    n2: [0.0; 3],
                    count: 1,
                });
        }
    }

    let cos_thresh = threshold_deg.to_radians().cos();
    let coplanar_eps = 0.9997_f32;
    let scale_pt = |p: [f32; 3]| -> [f32; 3] {
        [
            (p[0] - center[0]) * MODEL_SCALE,
            (p[1] - center[1]) * MODEL_SCALE,
            (p[2] - center[2]) * MODEL_SCALE,
        ]
    };

    let mut xray = xray_out;
    for rec in edges.values() {
        let a = scale_pt(unique_pos[rec.a]);
        let b = scale_pt(unique_pos[rec.b]);

        if rec.count != 2 {
            creases_out.push(PosVertex(a));
            creases_out.push(PosVertex(b));
            if let Some(xr) = xray.as_deref_mut() {
                xr.push(PosVertex(a));
                xr.push(PosVertex(b));
            }
            continue;
        }

        let dot = vec3_dot(rec.n1, rec.n2);
        if dot <= cos_thresh {
            creases_out.push(PosVertex(a));
            creases_out.push(PosVertex(b));
            if let Some(xr) = xray.as_deref_mut() {
                xr.push(PosVertex(a));
                xr.push(PosVertex(b));
            }
        } else if dot < coplanar_eps {
            let mid = [
                (a[0] + b[0]) * 0.5,
                (a[1] + b[1]) * 0.5,
                (a[2] + b[2]) * 0.5,
            ];
            sils_out.push(SilVertex {
                pos: a,
                mid,
                n_a: rec.n1,
                n_b: rec.n2,
            });
            sils_out.push(SilVertex {
                pos: b,
                mid,
                n_a: rec.n1,
                n_b: rec.n2,
            });
        }
    }
}

fn append_mesh(
    verts: &mut Vec<PosVertex>,
    indices: &mut Vec<u32>,
    raw_pos: &[[f32; 3]],
    raw_idx: &[u32],
    center: [f32; 3],
) {
    let base = verts.len() as u32;
    verts.extend(raw_pos.iter().map(|p| {
        PosVertex([
            (p[0] - center[0]) * MODEL_SCALE,
            (p[1] - center[1]) * MODEL_SCALE,
            (p[2] - center[2]) * MODEL_SCALE,
        ])
    }));
    indices.extend(raw_idx.iter().map(|&i| base + i));
}

fn push_seg(out: &mut Vec<PosVertex>, a: [f32; 3], b: [f32; 3]) {
    out.push(PosVertex(a));
    out.push(PosVertex(b));
}

fn build_hardware_geometry() -> HardwareGeometry {
    let raw_meshes = parse_glb(HARDWARE_GLB);

    let mut bmin = [f32::INFINITY; 3];
    let mut bmax = [f32::NEG_INFINITY; 3];
    for m in &raw_meshes {
        for p in &m.positions {
            for k in 0..3 {
                bmin[k] = bmin[k].min(p[k]);
                bmax[k] = bmax[k].max(p[k]);
            }
        }
    }
    let center = [
        (bmin[0] + bmax[0]) * 0.5,
        (bmin[1] + bmax[1]) * 0.5,
        (bmin[2] + bmax[2]) * 0.5,
    ];

    let mut occluder_verts = Vec::new();
    let mut occluder_indices = Vec::new();
    let mut lit_led_verts = Vec::new();
    let mut lit_led_indices = Vec::new();
    let mut lit_seg7_verts = Vec::new();
    let mut lit_seg7_indices = Vec::new();
    let mut primary_creases = Vec::new();
    let mut control_creases = Vec::new();
    let mut detail_creases = Vec::new();
    let mut xray_creases = Vec::new();
    let mut primary_sils = Vec::new();
    let mut control_sils = Vec::new();
    let mut detail_sils = Vec::new();

    for m in &raw_meshes {
        let name = m.name.as_str();
        if name == "leds_lit" {
            append_mesh(
                &mut lit_led_verts,
                &mut lit_led_indices,
                &m.positions,
                &m.indices,
                center,
            );
            continue;
        }
        if name == "display_segs_lit" {
            append_mesh(
                &mut lit_seg7_verts,
                &mut lit_seg7_indices,
                &m.positions,
                &m.indices,
                center,
            );
            continue;
        }

        if !skip_occlude(name) {
            append_mesh(
                &mut occluder_verts,
                &mut occluder_indices,
                &m.positions,
                &m.indices,
                center,
            );
        }

        if !skip_edges(name) {
            let xray_target = if is_xray_mesh(name) {
                Some(&mut xray_creases)
            } else {
                None
            };
            if is_primary_mesh(name) {
                extract_blueprint_edges(
                    &m.positions,
                    &m.indices,
                    18.0,
                    center,
                    &mut primary_creases,
                    &mut primary_sils,
                    xray_target,
                );
            } else if is_control_mesh(name) {
                extract_blueprint_edges(
                    &m.positions,
                    &m.indices,
                    22.0,
                    center,
                    &mut control_creases,
                    &mut control_sils,
                    xray_target,
                );
            } else {
                extract_blueprint_edges(
                    &m.positions,
                    &m.indices,
                    24.0,
                    center,
                    &mut detail_creases,
                    &mut detail_sils,
                    xray_target,
                );
            }
        }
    }

    // 1. Minimal drafting floor dot-matrix (25 × 17 over 26 × 18).
    let cols = 25usize;
    let rows = 17usize;
    let span_x = 26.0_f32;
    let span_z = 18.0_f32;
    let mut floor_dots = Vec::with_capacity(cols * rows);
    for r in 0..rows {
        let z = (r as f32 / (rows - 1) as f32 - 0.5) * span_z;
        for c in 0..cols {
            let x = (c as f32 / (cols - 1) as f32 - 0.5) * span_x;
            floor_dots.push(PosVertex([x, FLOOR_Y, z]));
        }
    }

    // 2. Orthogonal datum lines + corner registration '+' crosshairs.
    let mut floor_rules = Vec::with_capacity(4 + 4 * 2 * 4);
    push_seg(
        &mut floor_rules,
        [-13.0, FLOOR_Y, 0.0],
        [13.0, FLOOR_Y, 0.0],
    );
    push_seg(&mut floor_rules, [0.0, FLOOR_Y, -9.0], [0.0, FLOOR_Y, 9.0]);
    let cross = 0.28_f32;
    for gx in [-8.5_f32, -4.25, 4.25, 8.5] {
        for gz in [-6.0_f32, 6.0] {
            push_seg(
                &mut floor_rules,
                [gx - cross, FLOOR_Y, gz],
                [gx + cross, FLOOR_Y, gz],
            );
            push_seg(
                &mut floor_rules,
                [gx, FLOOR_Y, gz - cross],
                [gx, FLOOR_Y, gz + cross],
            );
        }
    }

    // 3. Rotating CAD dimension witness lines & orthographic footprint (470 × 290 mm).
    let hw = BOX_W * 0.5;
    let hd = BOX_D * 0.5;
    let dim_gap = 0.65_f32;
    let tick = 0.20_f32;
    let foot_y = FLOOR_Y + 0.01;
    let mut dim_lines = Vec::with_capacity(28);
    // Footprint rectangle.
    push_seg(&mut dim_lines, [-hw, foot_y, -hd], [hw, foot_y, -hd]);
    push_seg(&mut dim_lines, [hw, foot_y, -hd], [hw, foot_y, hd]);
    push_seg(&mut dim_lines, [hw, foot_y, hd], [-hw, foot_y, hd]);
    push_seg(&mut dim_lines, [-hw, foot_y, hd], [-hw, foot_y, -hd]);
    // Width witness line (470 mm).
    push_seg(
        &mut dim_lines,
        [-hw, foot_y, hd + dim_gap],
        [hw, foot_y, hd + dim_gap],
    );
    push_seg(
        &mut dim_lines,
        [-hw, foot_y, hd + 0.18],
        [-hw, foot_y, hd + dim_gap + tick],
    );
    push_seg(
        &mut dim_lines,
        [hw, foot_y, hd + 0.18],
        [hw, foot_y, hd + dim_gap + tick],
    );
    // Depth witness line (290 mm).
    push_seg(
        &mut dim_lines,
        [hw + dim_gap, foot_y, -hd],
        [hw + dim_gap, foot_y, hd],
    );
    push_seg(
        &mut dim_lines,
        [hw + 0.18, foot_y, -hd],
        [hw + dim_gap + tick, foot_y, -hd],
    );
    push_seg(
        &mut dim_lines,
        [hw + 0.18, foot_y, hd],
        [hw + dim_gap + tick, foot_y, hd],
    );
    // 4 plumb drop lines from bottom chassis corners to floor footprint.
    for &(cx, cz) in &[(-hw, -hd), (hw, -hd), (hw, hd), (-hw, hd)] {
        push_seg(&mut dim_lines, [cx, -BOX_H * 0.5, cz], [cx, foot_y, cz]);
    }

    // 4. Filter cutoff scanning frame (sweeps across X-Pole Filter width).
    let slice_h = BOX_H * 0.62;
    let slice_d = hd + 0.28;
    let mut cutoff_slice = Vec::with_capacity(10);
    push_seg(
        &mut cutoff_slice,
        [0.0, -slice_h, -slice_d],
        [0.0, slice_h, -slice_d],
    );
    push_seg(
        &mut cutoff_slice,
        [0.0, slice_h, -slice_d],
        [0.0, slice_h, slice_d],
    );
    push_seg(
        &mut cutoff_slice,
        [0.0, slice_h, slice_d],
        [0.0, -slice_h, slice_d],
    );
    push_seg(
        &mut cutoff_slice,
        [0.0, -slice_h, slice_d],
        [0.0, -slice_h, -slice_d],
    );
    push_seg(
        &mut cutoff_slice,
        [0.0, -slice_h, slice_d],
        [0.0, foot_y, slice_d],
    );

    HardwareGeometry {
        occluder_verts,
        occluder_indices,
        lit_led_verts,
        lit_led_indices,
        lit_seg7_verts,
        lit_seg7_indices,
        primary_creases,
        control_creases,
        detail_creases,
        xray_creases,
        primary_sils,
        control_sils,
        detail_sils,
        floor_dots,
        floor_rules,
        dim_lines,
        cutoff_slice,
    }
}

fn shared_geometry() -> &'static HardwareGeometry {
    static GEOM: OnceLock<HardwareGeometry> = OnceLock::new();
    GEOM.get_or_init(build_hardware_geometry)
}

fn build_focus_bracket_vertices(w: f32, h: f32, d: f32) -> [PosVertex; 48] {
    let hw = w * 0.5;
    let hh = h * 0.5;
    let hd = d * 0.5;
    let arm_x = (hw * 0.42).min(0.28);
    let arm_y = (hh * 0.70).min(0.22);
    let arm_z = (hd * 0.42).min(0.28);
    let mut out = [PosVertex([0.0; 3]); 48];
    let mut idx = 0;
    for sx in [-1.0_f32, 1.0] {
        for sy in [-1.0_f32, 1.0] {
            for sz in [-1.0_f32, 1.0] {
                let x = sx * hw;
                let y = sy * hh;
                let z = sz * hd;
                out[idx] = PosVertex([x, y, z]);
                out[idx + 1] = PosVertex([x - sx * arm_x, y, z]);
                out[idx + 2] = PosVertex([x, y, z]);
                out[idx + 3] = PosVertex([x, y - sy * arm_y, z]);
                out[idx + 4] = PosVertex([x, y, z]);
                out[idx + 5] = PosVertex([x, y, z - sz * arm_z]);
                idx += 6;
            }
        }
    }
    out
}

// --------------------------------------------------------------------------- simulation snapshot

#[derive(Clone, Copy)]
struct FrameSnapshot {
    palette: SkinPalette,
    cam_pos: [f32; 3],
    look_at: [f32; 3],
    turntable_yaw: f32,
    hover_y: f32,
    tilt_x: f32,
    tilt_z: f32,
    cutoff_x: f32,
    focus_pos: [f32; 3],
    focus_size: [f32; 3],
    show_model: bool,
    primary_alpha: f32,
    control_alpha: f32,
    detail_alpha: f32,
    xray_alpha: f32,
    floor_alpha: f32,
    lit_led_alpha: f32,
    lit_seg7_alpha: f32,
    cutoff_slice_alpha: f32,
    focus_bracket_alpha: f32,
    backing_scale: f32,
}

/// Desired offscreen FBO geometry and MSAA configuration for a physical viewport.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct MsaaSpec {
    width: i32,
    height: i32,
    requested_samples: i32,
    scaled: bool,
}

/// Computes offscreen FBO size and sample count for a physical viewport and display backing
/// scale.
///
/// Renders the subtle architectural wireframe background at 1× logical resolution (and 2× MSAA
/// on ≥2× Retina displays), cutting pixel fill-rate by 4–8× while keeping crisp anti-aliased
/// hairlines.
fn msaa_target_spec(w_phys: i32, h_phys: i32, backing_scale: f32) -> MsaaSpec {
    let scale = if backing_scale.is_finite() {
        backing_scale.clamp(1.0, 4.0)
    } else {
        1.0
    };
    if scale > 1.05 {
        let fbo_w = ((w_phys as f32 / scale).round() as i32).clamp(1, w_phys);
        let fbo_h = ((h_phys as f32 / scale).round() as i32).clamp(1, h_phys);
        let requested_samples = if scale >= 2.0 { 2 } else { 4 };
        let scaled = fbo_w != w_phys || fbo_h != h_phys;
        MsaaSpec {
            width: fbo_w,
            height: fbo_h,
            requested_samples,
            scaled,
        }
    } else {
        MsaaSpec {
            width: w_phys,
            height: h_phys,
            requested_samples: 4,
            scaled: false,
        }
    }
}

/// Whether the dynamic focus-bracket dimensions changed enough to warrant a VBO upload.
fn focus_size_changed(prev: [f32; 3], next: [f32; 3]) -> bool {
    (next[0] - prev[0]).abs() > 1e-4
        || (next[1] - prev[1]).abs() > 1e-4
        || (next[2] - prev[2]).abs() > 1e-4
}

/// CPU-side animation state & OpenGL 3.2 Core renderer handle for the Sunbox
/// architectural 3D hardware background.
pub struct Bg3d {
    target_params: BgParams,
    params: BgParams,
    target_intensity: IntensityValues,
    intensity: IntensityValues,
    enabled: bool,
    view: BgView,
    target_view: ViewPreset,
    current_cam_pos: [f32; 3],
    current_look_at: [f32; 3],
    base_yaw: f32,
    sway_amp: f32,
    spin_speed: f32,
    cutoff_alpha: f32,
    hover_tilt_x: f32,
    focus_alpha: f32,
    fx: f32,
    fy: f32,
    fz: f32,
    fw: f32,
    fh: f32,
    fd: f32,
    pointer: [f32; 2],
    pointer_target: [f32; 2],
    time: f32,
    spin_accum: f32,
    backing_scale: f32,
    last_instant: Option<Instant>,
    gl_state: Arc<Mutex<Option<GlScene>>>,
    /// The GL context on which setting up the scene failed, if any. Setup is not retried
    /// on the same live context to avoid repeated shader compilation and leaks.
    gl_failed: Arc<Mutex<Option<Weak<glow::Context>>>>,
}

impl Bg3d {
    /// Creates a new subtle architectural 3D background controller initialised to `HOME`.
    #[must_use]
    pub fn new(enabled: bool) -> Self {
        let init_int = IntensityValues::for_enabled(enabled);
        let init_view = view_preset(BgView::Home);
        let (focus_alpha, fx, fy, fz, fw, fh, fd) = match init_view.focus_box {
            Some(b) => (1.0, b.x, b.y, b.z, b.w, b.h, b.d),
            None => (0.0, 0.0, 0.6, 0.0, 2.0, 0.5, 1.2),
        };
        Self {
            target_params: BgParams::default(),
            params: BgParams::default(),
            target_intensity: init_int,
            intensity: init_int,
            enabled,
            view: BgView::Home,
            target_view: init_view,
            current_cam_pos: init_view.cam_pos,
            current_look_at: init_view.look_at,
            base_yaw: init_view.base_yaw,
            sway_amp: init_view.sway_amp,
            spin_speed: init_view.spin_speed,
            cutoff_alpha: init_view.cutoff_alpha,
            hover_tilt_x: init_view.hover_tilt_x,
            focus_alpha,
            fx,
            fy,
            fz,
            fw,
            fh,
            fd,
            pointer: [0.0; 2],
            pointer_target: [0.0; 2],
            time: 0.0,
            spin_accum: 0.0,
            backing_scale: 1.0,
            last_instant: None,
            gl_state: Arc::new(Mutex::new(None)),
            gl_failed: Arc::new(Mutex::new(None)),
        }
    }

    /// Clears cached GL scene and failure markers when a new editor window / GL context
    /// is built, preventing ABA reuse of a closed context's address on DAW editor reopen.
    pub fn reset_gl_context(&self) {
        *self
            .gl_state
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = None;
        *self
            .gl_failed
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = None;
    }

    /// Sets the target hardware camera preset for the active tab.
    pub fn set_view(&mut self, view: BgView) {
        if self.view != view {
            self.view = view;
            self.target_view = view_preset(view);
        }
    }

    /// Immediately snaps the camera and focus box to `view` without interpolation (useful for
    /// deterministic headless/offscreen screenshots of each tab's hardware camera preset).
    pub fn snap_to_view(&mut self, view: BgView) {
        let vp = view_preset(view);
        self.view = view;
        self.target_view = vp;
        self.current_cam_pos = vp.cam_pos;
        self.current_look_at = vp.look_at;
        self.base_yaw = vp.base_yaw;
        self.sway_amp = vp.sway_amp;
        self.spin_speed = vp.spin_speed;
        self.cutoff_alpha = vp.cutoff_alpha;
        self.hover_tilt_x = vp.hover_tilt_x;
        match vp.focus_box {
            Some(b) => {
                self.focus_alpha = 1.0;
                self.fx = b.x;
                self.fy = b.y;
                self.fz = b.z;
                self.fw = b.w;
                self.fh = b.h;
                self.fd = b.d;
            }
            None => {
                self.focus_alpha = 0.0;
            }
        }
    }

    /// Current active [`BgView`].
    #[must_use]
    pub const fn view(&self) -> BgView {
        self.view
    }

    /// Enables or disables the subtle animated 3D architectural background.
    ///
    /// When disabled, 3D rendering and simulation stop immediately (no fade-out frames).
    pub fn set_enabled(&mut self, enabled: bool) {
        if self.enabled != enabled {
            self.enabled = enabled;
            let iv = IntensityValues::for_enabled(enabled);
            self.target_intensity = iv;
            if !enabled {
                self.intensity = iv;
                self.last_instant = None;
            }
        }
    }

    /// Sets target synth parameters (internally damped per frame).
    pub fn set_params(&mut self, next: BgParams) {
        self.target_params = next;
    }

    /// Sets normalized pointer coordinates in `[-1, 1]` (or `[0, 0]` when pointer is outside).
    pub fn set_pointer(&mut self, nx: f32, ny: f32) {
        self.pointer_target = [nx.clamp(-1.0, 1.0), ny.clamp(-1.0, 1.0)];
    }

    /// Sets the display's physical-to-logical backing scale (e.g. `2.0` on Retina).
    pub fn set_backing_scale(&mut self, scale: f32) {
        self.backing_scale = if scale.is_finite() {
            scale.clamp(1.0, 4.0)
        } else {
            1.0
        };
    }

    /// Whether the 3D background is currently enabled and should render.
    #[must_use]
    pub const fn is_visible(&self) -> bool {
        self.enabled
    }

    /// Whether continuous per-frame animation repaints are needed.
    #[must_use]
    pub const fn needs_repaint(&self) -> bool {
        self.enabled
    }

    /// Whether a camera, focus-box, cutoff, fade, or pointer-parallax transition is still
    /// visibly moving toward its target (used to run at full frame rate during transitions
    /// and throttle to ~30 FPS once idle).
    #[must_use]
    pub fn is_transitioning(&self) -> bool {
        if !self.enabled {
            return false;
        }
        let tv = self.target_view;
        let cam_moving = (0..3).any(|k| {
            (self.current_cam_pos[k] - tv.cam_pos[k]).abs() > 0.03
                || (self.current_look_at[k] - tv.look_at[k]).abs() > 0.03
        });
        let target_focus = if tv.focus_box.is_some() { 1.0 } else { 0.0 };
        let focus_moving = (self.focus_alpha - target_focus).abs() > 0.01
            || tv.focus_box.is_some_and(|b| {
                (self.fx - b.x).abs() > 0.02
                    || (self.fy - b.y).abs() > 0.02
                    || (self.fz - b.z).abs() > 0.02
                    || (self.fw - b.w).abs() > 0.02
                    || (self.fh - b.h).abs() > 0.02
                    || (self.fd - b.d).abs() > 0.02
            });
        let param_moving = (self.cutoff_alpha - tv.cutoff_alpha).abs() > 0.01
            || (self.params.cutoff - self.target_params.cutoff).abs() > 0.005
            || (self.intensity.primary_alpha - self.target_intensity.primary_alpha).abs() > 0.005;
        let pointer_moving = (self.pointer[0] - self.pointer_target[0]).abs() > 0.01
            || (self.pointer[1] - self.pointer_target[1]).abs() > 0.01;
        cam_moving || focus_moving || param_moving || pointer_moving
    }

    /// Whether previously allocated GL resources are waiting to be released after disabling.
    #[must_use]
    pub fn has_gl_resources(&self) -> bool {
        self.gl_state
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .is_some()
    }

    /// One-shot callback that frees GPU resources when 3D animation is turned off.
    #[must_use]
    pub fn release_callback(&self, rect: Rect) -> PaintCallback {
        let gl_state = Arc::clone(&self.gl_state);
        PaintCallback {
            rect,
            callback: Arc::new(egui_glow::CallbackFn::new(move |_info, painter| {
                let gl = painter.gl();
                let mut guard = gl_state
                    .lock()
                    .unwrap_or_else(std::sync::PoisonError::into_inner);
                if let Some(mut scene) = guard.take()
                    && scene.matches_ctx(gl)
                {
                    scene.destroy(gl);
                }
            })),
        }
    }

    /// Advances the damped camera, turntable, hover, pointer parallax, and pulse simulation
    /// using wall-clock time clamped to `<= 0.05 s` so stalls or focus loss never cause jumps.
    pub fn step_realtime(&mut self) {
        let now = Instant::now();
        let dt = self.last_instant.map_or(0.016, |prev| {
            now.saturating_duration_since(prev)
                .as_secs_f32()
                .clamp(0.001, 0.05)
        });
        self.last_instant = Some(now);
        self.step(dt);
    }

    /// Advances simulation by a deterministic `dt` in seconds.
    pub fn step(&mut self, dt: f32) {
        let dt = dt.clamp(0.001, 0.05);
        let smooth = 1.0 - (-dt * 4.5).exp();

        self.params.cutoff = lerp(self.params.cutoff, self.target_params.cutoff, smooth);
        self.params.resonance = lerp(self.params.resonance, self.target_params.resonance, smooth);
        self.params.morph = lerp(self.params.morph, self.target_params.morph, smooth);
        self.params.energy = lerp(self.params.energy, self.target_params.energy, smooth);
        self.params.speed = lerp(self.params.speed, self.target_params.speed, smooth);
        self.params.bpm = lerp(self.params.bpm, self.target_params.bpm, smooth);
        self.params.pointer_parallax = self.target_params.pointer_parallax;

        self.intensity.primary_alpha = lerp(
            self.intensity.primary_alpha,
            self.target_intensity.primary_alpha,
            smooth,
        );
        self.intensity.control_alpha = lerp(
            self.intensity.control_alpha,
            self.target_intensity.control_alpha,
            smooth,
        );
        self.intensity.detail_alpha = lerp(
            self.intensity.detail_alpha,
            self.target_intensity.detail_alpha,
            smooth,
        );
        self.intensity.xray_alpha = lerp(
            self.intensity.xray_alpha,
            self.target_intensity.xray_alpha,
            smooth,
        );
        self.intensity.floor_alpha = lerp(
            self.intensity.floor_alpha,
            self.target_intensity.floor_alpha,
            smooth,
        );
        self.intensity.accent_alpha = lerp(
            self.intensity.accent_alpha,
            self.target_intensity.accent_alpha,
            smooth,
        );
        self.intensity.occluder_enabled = self.target_intensity.occluder_enabled;

        let view_smooth = 1.0 - (-dt * 2.8).exp();
        let tv = self.target_view;
        for k in 0..3 {
            self.current_cam_pos[k] = lerp(self.current_cam_pos[k], tv.cam_pos[k], view_smooth);
            self.current_look_at[k] = lerp(self.current_look_at[k], tv.look_at[k], view_smooth);
        }

        self.base_yaw = lerp(self.base_yaw, tv.base_yaw, view_smooth);
        self.sway_amp = lerp(self.sway_amp, tv.sway_amp, view_smooth);
        self.spin_speed = lerp(self.spin_speed, tv.spin_speed, view_smooth);
        self.cutoff_alpha = lerp(self.cutoff_alpha, tv.cutoff_alpha, view_smooth);
        self.hover_tilt_x = lerp(self.hover_tilt_x, tv.hover_tilt_x, view_smooth);

        let has_focus = tv.focus_box.is_some();
        self.focus_alpha = lerp(
            self.focus_alpha,
            if has_focus { 1.0 } else { 0.0 },
            view_smooth,
        );
        if let Some(b) = tv.focus_box {
            self.fx = lerp(self.fx, b.x, view_smooth);
            self.fy = lerp(self.fy, b.y, view_smooth);
            self.fz = lerp(self.fz, b.z, view_smooth);
            self.fw = lerp(self.fw, b.w, view_smooth);
            self.fh = lerp(self.fh, b.h, view_smooth);
            self.fd = lerp(self.fd, b.d, view_smooth);
        }

        self.time += dt * (0.55 + self.params.speed * 0.7);
        self.spin_accum += dt * self.spin_speed * (0.55 + self.params.speed * 0.65);

        let ptr_smooth = 1.0 - (-dt * 3.2).exp();
        self.pointer[0] = lerp(self.pointer[0], self.pointer_target[0], ptr_smooth);
        self.pointer[1] = lerp(self.pointer[1], self.pointer_target[1], ptr_smooth);
    }

    fn snapshot(&self, skin: Skin) -> FrameSnapshot {
        let palette = SkinPalette::from_skin(skin);
        let has_focus = self.target_view.focus_box.is_some();
        let parallax_scale = if has_focus { 0.45 } else { 1.0 };
        let px = if self.params.pointer_parallax {
            self.pointer[0] * 1.1 * parallax_scale
        } else {
            0.0
        };
        let py = if self.params.pointer_parallax {
            self.pointer[1] * 0.6 * parallax_scale
        } else {
            0.0
        };

        let cam_pos = [
            self.current_cam_pos[0] + px,
            self.current_cam_pos[1] - py,
            self.current_cam_pos[2],
        ];

        let t = self.time;
        let hover_y = (t * 0.75).sin()
            * if has_focus { 0.032 } else { 0.085 }
            * (0.35 + self.params.energy * 0.65);
        let turntable_yaw = self.base_yaw + self.spin_accum.sin() * self.sway_amp;
        let tilt_x = self.hover_tilt_x + (t * 0.55).cos() * if has_focus { 0.01 } else { 0.022 };
        let tilt_z =
            (t * 0.48).sin() * if has_focus { 0.008 } else { 0.016 } * (0.4 + self.params.morph);
        let beat_phase = t * (self.params.bpm / 60.0) * std::f32::consts::TAU;
        let led_pulse = 0.78 + 0.22 * (0.5 + 0.5 * beat_phase.sin());

        // Cutoff scanning plane sweeps across the center X-Pole Filter section width.
        let cutoff_x = (self.params.cutoff - 0.5) * (BOX_W - 0.5);

        // Slightly gentler line weight on light grounds so foreground text/knobs stay effortless.
        let light_scale = if palette.is_light_ground { 0.92 } else { 1.0 };

        FrameSnapshot {
            palette,
            cam_pos,
            look_at: self.current_look_at,
            turntable_yaw,
            hover_y,
            tilt_x,
            tilt_z,
            cutoff_x,
            focus_pos: [self.fx, self.fy, self.fz],
            focus_size: [self.fw, self.fh, self.fd],
            show_model: self.intensity.occluder_enabled && self.intensity.primary_alpha > 0.005,
            primary_alpha: self.intensity.primary_alpha * light_scale,
            control_alpha: self.intensity.control_alpha * light_scale,
            detail_alpha: self.intensity.detail_alpha * light_scale,
            xray_alpha: self.intensity.xray_alpha * light_scale,
            floor_alpha: self.intensity.floor_alpha * light_scale,
            lit_led_alpha: self.intensity.accent_alpha * 0.72 * led_pulse,
            lit_seg7_alpha: self.intensity.accent_alpha * (0.86 + 0.14 * led_pulse),
            cutoff_slice_alpha: self.intensity.accent_alpha * self.cutoff_alpha * 0.85,
            focus_bracket_alpha: self.intensity.accent_alpha * self.focus_alpha * 0.85,
            backing_scale: self.backing_scale,
        }
    }

    /// Creates the `egui::PaintCallback` that renders the 3D scene into `rect`, tinted from `skin`.
    #[must_use]
    pub fn paint_callback(&self, rect: Rect, skin: Skin) -> PaintCallback {
        let snap = self.snapshot(skin);
        let gl_state = Arc::clone(&self.gl_state);
        let gl_failed = Arc::clone(&self.gl_failed);
        PaintCallback {
            rect,
            callback: Arc::new(egui_glow::CallbackFn::new(move |info, painter| {
                let gl = painter.gl();
                let matches =
                    |w: &Weak<glow::Context>| w.upgrade().is_some_and(|a| Arc::ptr_eq(&a, gl));
                let mut guard = gl_state
                    .lock()
                    .unwrap_or_else(std::sync::PoisonError::into_inner);
                let needs_init = guard.as_ref().is_none_or(|s| !s.matches_ctx(gl));
                if needs_init {
                    *guard = None;
                    let failed = gl_failed
                        .lock()
                        .unwrap_or_else(std::sync::PoisonError::into_inner)
                        .as_ref()
                        .is_some_and(matches);
                    if !failed {
                        match GlScene::new(gl) {
                            Ok(scene) => *guard = Some(scene),
                            Err(_) => {
                                *gl_failed
                                    .lock()
                                    .unwrap_or_else(std::sync::PoisonError::into_inner) =
                                    Some(Arc::downgrade(gl));
                            }
                        }
                    }
                }
                if let Some(scene) = guard.as_mut()
                    && scene.matches_ctx(gl)
                {
                    // Preserve whichever draw FBO is currently bound (handles both egui_glow's
                    // intermediate FBO and host/offscreen FBOs where intermediate_fbo() is None).
                    let target_fbo = painter.intermediate_fbo().or_else(|| {
                        use glow::HasContext as _;
                        let raw = unsafe { gl.get_parameter_i32(glow::DRAW_FRAMEBUFFER_BINDING) };
                        std::num::NonZeroU32::new(raw.max(0) as u32).map(glow::NativeFramebuffer)
                    });
                    scene.render(gl, &info, target_fbo, &snap);
                }
            })),
        }
    }

    /// Convenience helper for editors calling `let plate = zerosize_ui::faceplate(ui);`
    /// directly: reads `Skin::current(ui.ctx())`, updates backing scale & pointer parallax,
    /// steps wall-clock animation, and paints strictly inside `plate.shrink(1.0)`.
    pub fn paint_into_faceplate(&mut self, ui: &Ui, plate: Rect) {
        let ctx = ui.ctx();
        let skin = Skin::current(ctx);
        self.set_backing_scale(ctx.pixels_per_point());

        if let Some(pos) = ui.input(|i| i.pointer.hover_pos()) {
            let c = plate.center();
            let hw = (plate.width() * 0.5).max(1.0);
            let hh = (plate.height() * 0.5).max(1.0);
            self.set_pointer((pos.x - c.x) / hw, (pos.y - c.y) / hh);
        }

        let inner = plate.shrink(1.0);
        if self.is_visible() {
            self.step_realtime();
            ui.painter()
                .add(Shape::Callback(self.paint_callback(inner, skin)));
            if self.is_transitioning() {
                ctx.request_repaint();
            } else {
                ctx.request_repaint_after(AMBIENT_BG_REPAINT_INTERVAL);
            }
        } else if self.has_gl_resources() {
            ui.painter()
                .add(Shape::Callback(self.release_callback(inner)));
        }
    }
}

impl Backdrop for Bg3d {
    fn prepare(&mut self, ctx: &egui::Context) {
        self.set_backing_scale(ctx.pixels_per_point());
    }

    fn step(&mut self, dt: f32) {
        if self.enabled {
            Self::step(self, dt);
        }
    }

    fn set_page(&mut self, page: usize) {
        self.set_view(BgView::from_page(page));
    }

    fn set_pointer(&mut self, x: f32, y: f32) {
        Self::set_pointer(self, x, y);
    }

    fn repaint_after(&self) -> Option<Duration> {
        if !self.needs_repaint() {
            return None;
        }
        if self.is_transitioning() {
            Some(Duration::ZERO)
        } else {
            Some(AMBIENT_BG_REPAINT_INTERVAL)
        }
    }

    fn shape(&mut self, rect: Rect, skin: &Skin) -> Option<Shape> {
        let inner = rect.shrink(1.0);
        if self.is_visible() {
            Some(Shape::Callback(self.paint_callback(inner, *skin)))
        } else if self.has_gl_resources() {
            Some(Shape::Callback(self.release_callback(inner)))
        } else {
            None
        }
    }
}

// --------------------------------------------------------------------------- OpenGL 3.2 Core

const SOLID_VS: &str = r"#version 150 core
in vec3 aPos;
uniform mat4 uModelView;
uniform mat4 uProj;
uniform float uDepthBias;
out float vFogDepth;
void main() {
    vec4 mvPos = uModelView * vec4(aPos, 1.0);
    vFogDepth = -mvPos.z;
    vec4 clip = uProj * mvPos;
    clip.z -= uDepthBias * clip.w;
    gl_Position = clip;
}
";

const FOG_FS: &str = r"#version 150 core
uniform vec3 uColor;
uniform float uOpacity;
uniform vec3 uFogColor;
uniform float uFogDensity;
in float vFogDepth;
out vec4 fragColor;
void main() {
    float fogFactor = 1.0 - exp(-uFogDensity * uFogDensity * vFogDepth * vFogDepth);
    vec3 col = mix(uColor, uFogColor, clamp(fogFactor, 0.0, 1.0));
    fragColor = vec4(col, uOpacity);
}
";

const SIL_VS: &str = r"#version 150 core
in vec3 aPos;
in vec3 aMid;
in vec3 aNormalA;
in vec3 aNormalB;
uniform mat4 uModel;
uniform mat4 uView;
uniform mat4 uProj;
uniform vec3 uCamPos;
uniform float uDepthBias;
out float vFogDepth;
void main() {
    vec3 worldMid = (uModel * vec4(aMid, 1.0)).xyz;
    mat3 nMat = mat3(uModel);
    vec3 nA = normalize(nMat * aNormalA);
    vec3 nB = normalize(nMat * aNormalB);
    vec3 viewDir = normalize(uCamPos - worldMid);

    float dA = dot(nA, viewDir);
    float dB = dot(nB, viewDir);
    if (dA * dB > 0.0) {
        gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
        vFogDepth = 0.0;
        return;
    }

    vec4 mvPos = uView * (uModel * vec4(aPos, 1.0));
    vFogDepth = -mvPos.z;
    vec4 clip = uProj * mvPos;
    clip.z -= uDepthBias * clip.w;
    gl_Position = clip;
}
";

const DOT_VS: &str = r"#version 150 core
in vec3 aPos;
uniform mat4 uModelView;
uniform mat4 uProj;
uniform float uSize;
uniform float uPixelRatio;
void main() {
    vec4 mvPosition = uModelView * vec4(aPos, 1.0);
    gl_PointSize = uSize * uPixelRatio * (24.0 / max(-mvPosition.z, 1.0));
    gl_Position = uProj * mvPosition;
}
";

const DOT_FS: &str = r"#version 150 core
uniform vec3 uColor;
uniform float uOpacity;
out vec4 fragColor;
void main() {
    float d = length(gl_PointCoord - vec2(0.5));
    float alpha = 1.0 - smoothstep(0.30, 0.50, d);
    if (alpha <= 0.01) discard;
    fragColor = vec4(uColor, alpha * uOpacity);
}
";

struct SolidUniforms {
    model_view: Option<glow::UniformLocation>,
    proj: Option<glow::UniformLocation>,
    depth_bias: Option<glow::UniformLocation>,
    color: Option<glow::UniformLocation>,
    opacity: Option<glow::UniformLocation>,
    fog_color: Option<glow::UniformLocation>,
    fog_density: Option<glow::UniformLocation>,
}

struct SilUniforms {
    model: Option<glow::UniformLocation>,
    view: Option<glow::UniformLocation>,
    proj: Option<glow::UniformLocation>,
    cam_pos: Option<glow::UniformLocation>,
    depth_bias: Option<glow::UniformLocation>,
    color: Option<glow::UniformLocation>,
    opacity: Option<glow::UniformLocation>,
    fog_color: Option<glow::UniformLocation>,
    fog_density: Option<glow::UniformLocation>,
}

struct DotUniforms {
    model_view: Option<glow::UniformLocation>,
    proj: Option<glow::UniformLocation>,
    size: Option<glow::UniformLocation>,
    pixel_ratio: Option<glow::UniformLocation>,
    color: Option<glow::UniformLocation>,
    opacity: Option<glow::UniformLocation>,
}

struct IndexedMesh {
    vao: glow::VertexArray,
    vbo: glow::Buffer,
    ebo: glow::Buffer,
    index_count: i32,
}

impl IndexedMesh {
    unsafe fn destroy(&self, gl: &glow::Context) {
        use glow::HasContext as _;
        unsafe {
            gl.delete_vertex_array(self.vao);
            gl.delete_buffer(self.vbo);
            gl.delete_buffer(self.ebo);
        }
    }
}

struct VertexArrayBuf {
    vao: glow::VertexArray,
    vbo: glow::Buffer,
    vert_count: i32,
}

impl VertexArrayBuf {
    unsafe fn destroy(&self, gl: &glow::Context) {
        use glow::HasContext as _;
        unsafe {
            gl.delete_vertex_array(self.vao);
            gl.delete_buffer(self.vbo);
        }
    }
}

struct MsaaTarget {
    fbo: glow::Framebuffer,
    color_rbo: glow::Renderbuffer,
    depth_rbo: glow::Renderbuffer,
    /// Single-sampled resolve target used when upscaling an MSAA buffer to the physical
    /// viewport (OpenGL 3.2 Core forbids scaling during a multisample resolve blit).
    resolve_fbo: Option<glow::Framebuffer>,
    resolve_color_rbo: Option<glow::Renderbuffer>,
    width: i32,
    height: i32,
    requested_samples: i32,
    scaled: bool,
}

impl MsaaTarget {
    unsafe fn destroy(self, gl: &glow::Context) {
        use glow::HasContext as _;
        unsafe {
            gl.delete_framebuffer(self.fbo);
            gl.delete_renderbuffer(self.color_rbo);
            gl.delete_renderbuffer(self.depth_rbo);
            if let Some(rfbo) = self.resolve_fbo {
                gl.delete_framebuffer(rfbo);
            }
            if let Some(rcol) = self.resolve_color_rbo {
                gl.delete_renderbuffer(rcol);
            }
        }
    }
}

struct GlScene {
    ctx: Weak<glow::Context>,
    solid_prog: glow::Program,
    solid_u: SolidUniforms,
    sil_prog: glow::Program,
    sil_u: SilUniforms,
    dot_prog: glow::Program,
    dot_u: DotUniforms,
    occluder: IndexedMesh,
    lit_led: IndexedMesh,
    lit_seg7: IndexedMesh,
    primary_creases: VertexArrayBuf,
    control_creases: VertexArrayBuf,
    detail_creases: VertexArrayBuf,
    xray_creases: VertexArrayBuf,
    primary_sils: VertexArrayBuf,
    control_sils: VertexArrayBuf,
    detail_sils: VertexArrayBuf,
    floor_dots: VertexArrayBuf,
    floor_rules: VertexArrayBuf,
    dim_lines: VertexArrayBuf,
    cutoff_slice: VertexArrayBuf,
    focus_bracket: VertexArrayBuf,
    last_focus_size: [f32; 3],
    msaa: Option<MsaaTarget>,
    msaa_failed: bool,
}

// `GlScene` is only ever accessed on the UI thread inside `egui_glow::CallbackFn` while
// its GL context is current; `CallbackFn` requires `Send + Sync`.
unsafe impl Send for GlScene {}

unsafe fn slice_as_bytes<T>(slice: &[T]) -> &[u8] {
    unsafe { std::slice::from_raw_parts(slice.as_ptr().cast::<u8>(), std::mem::size_of_val(slice)) }
}

unsafe fn compile_program(
    gl: &glow::Context,
    vs_src: &str,
    fs_src: &str,
    attribs: &[(u32, &str)],
) -> Result<glow::Program, String> {
    use glow::HasContext as _;
    unsafe {
        let program = gl.create_program()?;
        let vs = match gl.create_shader(glow::VERTEX_SHADER) {
            Ok(s) => s,
            Err(e) => {
                gl.delete_program(program);
                return Err(e);
            }
        };
        gl.shader_source(vs, vs_src);
        gl.compile_shader(vs);
        if !gl.get_shader_compile_status(vs) {
            let log = gl.get_shader_info_log(vs);
            gl.delete_shader(vs);
            gl.delete_program(program);
            return Err(format!("vertex shader error: {log}"));
        }
        let fs = match gl.create_shader(glow::FRAGMENT_SHADER) {
            Ok(s) => s,
            Err(e) => {
                gl.delete_shader(vs);
                gl.delete_program(program);
                return Err(e);
            }
        };
        gl.shader_source(fs, fs_src);
        gl.compile_shader(fs);
        if !gl.get_shader_compile_status(fs) {
            let log = gl.get_shader_info_log(fs);
            gl.delete_shader(vs);
            gl.delete_shader(fs);
            gl.delete_program(program);
            return Err(format!("fragment shader error: {log}"));
        }
        gl.attach_shader(program, vs);
        gl.attach_shader(program, fs);
        for &(loc, name) in attribs {
            gl.bind_attrib_location(program, loc, name);
        }
        gl.link_program(program);
        gl.detach_shader(program, vs);
        gl.detach_shader(program, fs);
        gl.delete_shader(vs);
        gl.delete_shader(fs);
        if !gl.get_program_link_status(program) {
            let log = gl.get_program_info_log(program);
            gl.delete_program(program);
            return Err(format!("program link error: {log}"));
        }
        Ok(program)
    }
}

unsafe fn upload_indexed(
    gl: &glow::Context,
    verts: &[PosVertex],
    indices: &[u32],
) -> Result<IndexedMesh, String> {
    use glow::HasContext as _;
    unsafe {
        let vao = gl.create_vertex_array()?;
        let vbo = match gl.create_buffer() {
            Ok(b) => b,
            Err(e) => {
                gl.delete_vertex_array(vao);
                return Err(e);
            }
        };
        let ebo = match gl.create_buffer() {
            Ok(b) => b,
            Err(e) => {
                gl.delete_buffer(vbo);
                gl.delete_vertex_array(vao);
                return Err(e);
            }
        };
        gl.bind_vertex_array(Some(vao));
        gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));
        gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, slice_as_bytes(verts), glow::STATIC_DRAW);
        gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(ebo));
        gl.buffer_data_u8_slice(
            glow::ELEMENT_ARRAY_BUFFER,
            slice_as_bytes(indices),
            glow::STATIC_DRAW,
        );
        gl.enable_vertex_attrib_array(0);
        gl.vertex_attrib_pointer_f32(0, 3, glow::FLOAT, false, size_of::<PosVertex>() as i32, 0);
        gl.bind_vertex_array(None);
        gl.bind_buffer(glow::ARRAY_BUFFER, None);
        gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, None);
        Ok(IndexedMesh {
            vao,
            vbo,
            ebo,
            index_count: indices.len() as i32,
        })
    }
}

unsafe fn upload_pos_array(
    gl: &glow::Context,
    verts: &[PosVertex],
    usage: u32,
) -> Result<VertexArrayBuf, String> {
    use glow::HasContext as _;
    unsafe {
        let vao = gl.create_vertex_array()?;
        let vbo = match gl.create_buffer() {
            Ok(b) => b,
            Err(e) => {
                gl.delete_vertex_array(vao);
                return Err(e);
            }
        };
        gl.bind_vertex_array(Some(vao));
        gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));
        gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, slice_as_bytes(verts), usage);
        gl.enable_vertex_attrib_array(0);
        gl.vertex_attrib_pointer_f32(0, 3, glow::FLOAT, false, size_of::<PosVertex>() as i32, 0);
        gl.bind_vertex_array(None);
        gl.bind_buffer(glow::ARRAY_BUFFER, None);
        Ok(VertexArrayBuf {
            vao,
            vbo,
            vert_count: verts.len() as i32,
        })
    }
}

unsafe fn upload_sil_array(
    gl: &glow::Context,
    verts: &[SilVertex],
) -> Result<VertexArrayBuf, String> {
    use glow::HasContext as _;
    unsafe {
        let vao = gl.create_vertex_array()?;
        let vbo = match gl.create_buffer() {
            Ok(b) => b,
            Err(e) => {
                gl.delete_vertex_array(vao);
                return Err(e);
            }
        };
        let stride = size_of::<SilVertex>() as i32;
        gl.bind_vertex_array(Some(vao));
        gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));
        gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, slice_as_bytes(verts), glow::STATIC_DRAW);
        for loc in 0..4u32 {
            gl.enable_vertex_attrib_array(loc);
            gl.vertex_attrib_pointer_f32(loc, 3, glow::FLOAT, false, stride, (loc as i32) * 12);
        }
        gl.bind_vertex_array(None);
        gl.bind_buffer(glow::ARRAY_BUFFER, None);
        Ok(VertexArrayBuf {
            vao,
            vbo,
            vert_count: verts.len() as i32,
        })
    }
}

impl GlScene {
    fn matches_ctx(&self, gl: &Arc<glow::Context>) -> bool {
        self.ctx.upgrade().is_some_and(|a| Arc::ptr_eq(&a, gl))
    }

    fn destroy(&mut self, gl: &glow::Context) {
        use glow::HasContext as _;
        unsafe {
            if let Some(m) = self.msaa.take() {
                m.destroy(gl);
            }
            self.occluder.destroy(gl);
            self.lit_led.destroy(gl);
            self.lit_seg7.destroy(gl);
            self.primary_creases.destroy(gl);
            self.control_creases.destroy(gl);
            self.detail_creases.destroy(gl);
            self.xray_creases.destroy(gl);
            self.primary_sils.destroy(gl);
            self.control_sils.destroy(gl);
            self.detail_sils.destroy(gl);
            self.floor_dots.destroy(gl);
            self.floor_rules.destroy(gl);
            self.dim_lines.destroy(gl);
            self.cutoff_slice.destroy(gl);
            self.focus_bracket.destroy(gl);
            gl.delete_program(self.solid_prog);
            gl.delete_program(self.sil_prog);
            gl.delete_program(self.dot_prog);
        }
    }

    fn new(gl: &Arc<glow::Context>) -> Result<Self, String> {
        use glow::HasContext as _;

        // Guard every created GL object so an error halfway through setup never leaks.
        struct Cleanup<'a> {
            gl: &'a glow::Context,
            progs: Vec<glow::Program>,
            indexed: Vec<IndexedMesh>,
            arrays: Vec<VertexArrayBuf>,
        }
        impl Cleanup<'_> {
            fn take_all(mut self) {
                self.progs.clear();
                self.indexed.clear();
                self.arrays.clear();
            }
        }
        impl Drop for Cleanup<'_> {
            fn drop(&mut self) {
                unsafe {
                    for m in &self.indexed {
                        m.destroy(self.gl);
                    }
                    for a in &self.arrays {
                        a.destroy(self.gl);
                    }
                    for &p in &self.progs {
                        self.gl.delete_program(p);
                    }
                }
            }
        }

        let geom = shared_geometry();

        unsafe {
            let mut clean = Cleanup {
                gl,
                progs: Vec::new(),
                indexed: Vec::new(),
                arrays: Vec::new(),
            };

            let solid_prog = compile_program(gl, SOLID_VS, FOG_FS, &[(0, "aPos")])?;
            clean.progs.push(solid_prog);
            let solid_u = SolidUniforms {
                model_view: gl.get_uniform_location(solid_prog, "uModelView"),
                proj: gl.get_uniform_location(solid_prog, "uProj"),
                depth_bias: gl.get_uniform_location(solid_prog, "uDepthBias"),
                color: gl.get_uniform_location(solid_prog, "uColor"),
                opacity: gl.get_uniform_location(solid_prog, "uOpacity"),
                fog_color: gl.get_uniform_location(solid_prog, "uFogColor"),
                fog_density: gl.get_uniform_location(solid_prog, "uFogDensity"),
            };

            let sil_prog = compile_program(
                gl,
                SIL_VS,
                FOG_FS,
                &[(0, "aPos"), (1, "aMid"), (2, "aNormalA"), (3, "aNormalB")],
            )?;
            clean.progs.push(sil_prog);
            let sil_u = SilUniforms {
                model: gl.get_uniform_location(sil_prog, "uModel"),
                view: gl.get_uniform_location(sil_prog, "uView"),
                proj: gl.get_uniform_location(sil_prog, "uProj"),
                cam_pos: gl.get_uniform_location(sil_prog, "uCamPos"),
                depth_bias: gl.get_uniform_location(sil_prog, "uDepthBias"),
                color: gl.get_uniform_location(sil_prog, "uColor"),
                opacity: gl.get_uniform_location(sil_prog, "uOpacity"),
                fog_color: gl.get_uniform_location(sil_prog, "uFogColor"),
                fog_density: gl.get_uniform_location(sil_prog, "uFogDensity"),
            };

            let dot_prog = compile_program(gl, DOT_VS, DOT_FS, &[(0, "aPos")])?;
            clean.progs.push(dot_prog);
            let dot_u = DotUniforms {
                model_view: gl.get_uniform_location(dot_prog, "uModelView"),
                proj: gl.get_uniform_location(dot_prog, "uProj"),
                size: gl.get_uniform_location(dot_prog, "uSize"),
                pixel_ratio: gl.get_uniform_location(dot_prog, "uPixelRatio"),
                color: gl.get_uniform_location(dot_prog, "uColor"),
                opacity: gl.get_uniform_location(dot_prog, "uOpacity"),
            };

            macro_rules! push_indexed {
                ($e:expr) => {{
                    let m = $e?;
                    clean.indexed.push(IndexedMesh {
                        vao: m.vao,
                        vbo: m.vbo,
                        ebo: m.ebo,
                        index_count: m.index_count,
                    });
                    m
                }};
            }
            macro_rules! push_array {
                ($e:expr) => {{
                    let a = $e?;
                    clean.arrays.push(VertexArrayBuf {
                        vao: a.vao,
                        vbo: a.vbo,
                        vert_count: a.vert_count,
                    });
                    a
                }};
            }

            let occluder = push_indexed!(upload_indexed(
                gl,
                &geom.occluder_verts,
                &geom.occluder_indices
            ));
            let lit_led = push_indexed!(upload_indexed(
                gl,
                &geom.lit_led_verts,
                &geom.lit_led_indices
            ));
            let lit_seg7 = push_indexed!(upload_indexed(
                gl,
                &geom.lit_seg7_verts,
                &geom.lit_seg7_indices
            ));

            let primary_creases = push_array!(upload_pos_array(
                gl,
                &geom.primary_creases,
                glow::STATIC_DRAW
            ));
            let control_creases = push_array!(upload_pos_array(
                gl,
                &geom.control_creases,
                glow::STATIC_DRAW
            ));
            let detail_creases = push_array!(upload_pos_array(
                gl,
                &geom.detail_creases,
                glow::STATIC_DRAW
            ));
            let xray_creases =
                push_array!(upload_pos_array(gl, &geom.xray_creases, glow::STATIC_DRAW));

            let primary_sils = push_array!(upload_sil_array(gl, &geom.primary_sils));
            let control_sils = push_array!(upload_sil_array(gl, &geom.control_sils));
            let detail_sils = push_array!(upload_sil_array(gl, &geom.detail_sils));

            let floor_dots = push_array!(upload_pos_array(gl, &geom.floor_dots, glow::STATIC_DRAW));
            let floor_rules =
                push_array!(upload_pos_array(gl, &geom.floor_rules, glow::STATIC_DRAW));
            let dim_lines = push_array!(upload_pos_array(gl, &geom.dim_lines, glow::STATIC_DRAW));
            let cutoff_slice =
                push_array!(upload_pos_array(gl, &geom.cutoff_slice, glow::STATIC_DRAW));

            let init_bracket = build_focus_bracket_vertices(2.0, 0.5, 1.2);
            let focus_bracket =
                push_array!(upload_pos_array(gl, &init_bracket, glow::DYNAMIC_DRAW));

            clean.take_all();
            Ok(Self {
                ctx: Arc::downgrade(gl),
                solid_prog,
                solid_u,
                sil_prog,
                sil_u,
                dot_prog,
                dot_u,
                occluder,
                lit_led,
                lit_seg7,
                primary_creases,
                control_creases,
                detail_creases,
                xray_creases,
                primary_sils,
                control_sils,
                detail_sils,
                floor_dots,
                floor_rules,
                dim_lines,
                cutoff_slice,
                focus_bracket,
                last_focus_size: [2.0, 0.5, 1.2],
                msaa: None,
                msaa_failed: false,
            })
        }
    }

    unsafe fn ensure_msaa(
        &mut self,
        gl: &glow::Context,
        spec: MsaaSpec,
        target_fbo: Option<glow::Framebuffer>,
    ) {
        use glow::HasContext as _;
        let MsaaSpec {
            width,
            height,
            requested_samples,
            scaled,
        } = spec;
        if self.msaa_failed {
            return;
        }
        if let Some(ref m) = self.msaa
            && m.width == width
            && m.height == height
            && m.requested_samples == requested_samples
            && m.scaled == scaled
        {
            return;
        }
        unsafe {
            if let Some(old) = self.msaa.take() {
                old.destroy(gl);
            }

            let max_samples = gl.get_parameter_i32(glow::MAX_SAMPLES).clamp(0, 4);
            let Ok(fbo) = gl.create_framebuffer() else {
                self.msaa_failed = true;
                return;
            };
            let Ok(color_rbo) = gl.create_renderbuffer() else {
                gl.delete_framebuffer(fbo);
                self.msaa_failed = true;
                return;
            };
            let Ok(depth_rbo) = gl.create_renderbuffer() else {
                gl.delete_renderbuffer(color_rbo);
                gl.delete_framebuffer(fbo);
                self.msaa_failed = true;
                return;
            };

            gl.bind_framebuffer(glow::FRAMEBUFFER, Some(fbo));

            let attach = |samples: i32| -> bool {
                gl.bind_renderbuffer(glow::RENDERBUFFER, Some(color_rbo));
                if samples >= 2 {
                    gl.renderbuffer_storage_multisample(
                        glow::RENDERBUFFER,
                        samples,
                        glow::RGBA8,
                        width,
                        height,
                    );
                } else {
                    gl.renderbuffer_storage(glow::RENDERBUFFER, glow::RGBA8, width, height);
                }
                gl.framebuffer_renderbuffer(
                    glow::FRAMEBUFFER,
                    glow::COLOR_ATTACHMENT0,
                    glow::RENDERBUFFER,
                    Some(color_rbo),
                );

                gl.bind_renderbuffer(glow::RENDERBUFFER, Some(depth_rbo));
                if samples >= 2 {
                    gl.renderbuffer_storage_multisample(
                        glow::RENDERBUFFER,
                        samples,
                        glow::DEPTH_COMPONENT24,
                        width,
                        height,
                    );
                } else {
                    gl.renderbuffer_storage(
                        glow::RENDERBUFFER,
                        glow::DEPTH_COMPONENT24,
                        width,
                        height,
                    );
                }
                gl.framebuffer_renderbuffer(
                    glow::FRAMEBUFFER,
                    glow::DEPTH_ATTACHMENT,
                    glow::RENDERBUFFER,
                    Some(depth_rbo),
                );
                gl.check_framebuffer_status(glow::FRAMEBUFFER) == glow::FRAMEBUFFER_COMPLETE
            };

            let target_samples = max_samples.min(requested_samples);
            let actual_samples = if target_samples >= 2 && attach(target_samples) {
                Some(target_samples)
            } else if max_samples > target_samples && max_samples >= 2 && attach(max_samples) {
                Some(max_samples)
            } else if attach(0) {
                Some(0)
            } else {
                None
            };

            let Some(samples) = actual_samples else {
                gl.bind_renderbuffer(glow::RENDERBUFFER, None);
                gl.bind_framebuffer(glow::FRAMEBUFFER, target_fbo);
                gl.delete_framebuffer(fbo);
                gl.delete_renderbuffer(color_rbo);
                gl.delete_renderbuffer(depth_rbo);
                self.msaa_failed = true;
                return;
            };

            let (resolve_fbo, resolve_color_rbo) = if scaled && samples >= 2 {
                let Ok(rfbo) = gl.create_framebuffer() else {
                    gl.bind_renderbuffer(glow::RENDERBUFFER, None);
                    gl.bind_framebuffer(glow::FRAMEBUFFER, target_fbo);
                    gl.delete_framebuffer(fbo);
                    gl.delete_renderbuffer(color_rbo);
                    gl.delete_renderbuffer(depth_rbo);
                    self.msaa_failed = true;
                    return;
                };
                let Ok(rcol) = gl.create_renderbuffer() else {
                    gl.bind_renderbuffer(glow::RENDERBUFFER, None);
                    gl.bind_framebuffer(glow::FRAMEBUFFER, target_fbo);
                    gl.delete_framebuffer(rfbo);
                    gl.delete_framebuffer(fbo);
                    gl.delete_renderbuffer(color_rbo);
                    gl.delete_renderbuffer(depth_rbo);
                    self.msaa_failed = true;
                    return;
                };
                gl.bind_framebuffer(glow::FRAMEBUFFER, Some(rfbo));
                gl.bind_renderbuffer(glow::RENDERBUFFER, Some(rcol));
                gl.renderbuffer_storage(glow::RENDERBUFFER, glow::RGBA8, width, height);
                gl.framebuffer_renderbuffer(
                    glow::FRAMEBUFFER,
                    glow::COLOR_ATTACHMENT0,
                    glow::RENDERBUFFER,
                    Some(rcol),
                );
                if gl.check_framebuffer_status(glow::FRAMEBUFFER) != glow::FRAMEBUFFER_COMPLETE {
                    gl.bind_renderbuffer(glow::RENDERBUFFER, None);
                    gl.bind_framebuffer(glow::FRAMEBUFFER, target_fbo);
                    gl.delete_framebuffer(rfbo);
                    gl.delete_renderbuffer(rcol);
                    gl.delete_framebuffer(fbo);
                    gl.delete_renderbuffer(color_rbo);
                    gl.delete_renderbuffer(depth_rbo);
                    self.msaa_failed = true;
                    return;
                }
                (Some(rfbo), Some(rcol))
            } else {
                (None, None)
            };

            gl.bind_renderbuffer(glow::RENDERBUFFER, None);
            self.msaa = Some(MsaaTarget {
                fbo,
                color_rbo,
                depth_rbo,
                resolve_fbo,
                resolve_color_rbo,
                width,
                height,
                requested_samples,
                scaled,
            });
        }
    }

    fn render(
        &mut self,
        gl: &glow::Context,
        info: &egui::PaintCallbackInfo,
        target_fbo: Option<glow::Framebuffer>,
        snap: &FrameSnapshot,
    ) {
        use glow::HasContext as _;

        let vp = info.viewport_in_pixels();
        if vp.width_px <= 0 || vp.height_px <= 0 {
            return;
        }
        let w = vp.width_px;
        let h = vp.height_px;
        let pal = snap.palette;

        let aspect = w as f32 / h as f32;
        let proj = mat4_perspective(20.0, aspect, 0.5, 160.0);
        let view = mat4_look_at(snap.cam_pos, snap.look_at, [0.0, 1.0, 0.0]);

        let turntable = mat4_rot_y(snap.turntable_yaw);
        let model_local = mat4_mul(
            &mat4_translate(0.0, snap.hover_y, 0.0),
            &mat4_mul(&mat4_rot_x(snap.tilt_x), &mat4_rot_z(snap.tilt_z)),
        );
        let model = mat4_mul(&turntable, &model_local);
        let mv_root = view;
        let mv_turntable = mat4_mul(&view, &turntable);
        let mv_model = mat4_mul(&view, &model);

        let spec = msaa_target_spec(w, h, snap.backing_scale);

        unsafe {
            self.ensure_msaa(gl, spec, target_fbo);
            let use_msaa = self.msaa.is_some();
            let render_w = if let Some(ref m) = self.msaa {
                gl.bind_framebuffer(glow::FRAMEBUFFER, Some(m.fbo));
                gl.disable(glow::SCISSOR_TEST);
                gl.viewport(0, 0, m.width, m.height);
                m.width
            } else {
                w
            };

            gl.color_mask(true, true, true, true);
            gl.depth_mask(true);
            gl.disable(glow::CULL_FACE);
            gl.enable(glow::DEPTH_TEST);
            gl.depth_func(glow::LESS);

            if use_msaa {
                gl.clear_color(pal.ground[0], pal.ground[1], pal.ground[2], 1.0);
                gl.clear_depth_f64(1.0);
                gl.clear(glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT);
            } else {
                gl.clear_depth_f64(1.0);
                gl.clear(glow::DEPTH_BUFFER_BIT);
            }

            // Pass 1 (opaque): Exact `skin.ground` depth occluder for clean hidden-line removal.
            if snap.show_model {
                gl.disable(glow::BLEND);
                gl.enable(glow::POLYGON_OFFSET_FILL);
                gl.polygon_offset(2.0, 2.5);
                self.bind_solid(gl, &mv_model, &proj, 0.0, pal.ground, 1.0, pal.ground, 0.0);
                gl.bind_vertex_array(Some(self.occluder.vao));
                gl.draw_elements(
                    glow::TRIANGLES,
                    self.occluder.index_count,
                    glow::UNSIGNED_INT,
                    0,
                );
                gl.disable(glow::POLYGON_OFFSET_FILL);
                gl.polygon_offset(0.0, 0.0);
            }

            // Standard non-premultiplied alpha blending for architectural hairlines & accents.
            gl.enable(glow::BLEND);
            gl.blend_equation_separate(glow::FUNC_ADD, glow::FUNC_ADD);
            gl.blend_func_separate(
                glow::SRC_ALPHA,
                glow::ONE_MINUS_SRC_ALPHA,
                glow::ONE,
                glow::ONE_MINUS_SRC_ALPHA,
            );
            gl.depth_mask(false);

            // Pass 2: Drafting floor dot-matrix, datum crosshairs & 470×290 mm witness lines.
            if snap.floor_alpha > 0.001 {
                gl.depth_func(glow::LESS);

                let dpr = (render_w as f32 / 800.0).clamp(1.0, 2.0);
                gl.enable(glow::PROGRAM_POINT_SIZE);
                gl.use_program(Some(self.dot_prog));
                gl.uniform_matrix_4_f32_slice(self.dot_u.model_view.as_ref(), false, &mv_root);
                gl.uniform_matrix_4_f32_slice(self.dot_u.proj.as_ref(), false, &proj);
                gl.uniform_1_f32(self.dot_u.size.as_ref(), 2.2);
                gl.uniform_1_f32(self.dot_u.pixel_ratio.as_ref(), dpr);
                gl.uniform_3_f32_slice(self.dot_u.color.as_ref(), &pal.line_primary);
                gl.uniform_1_f32(self.dot_u.opacity.as_ref(), snap.floor_alpha * 1.35);
                gl.bind_vertex_array(Some(self.floor_dots.vao));
                gl.draw_arrays(glow::POINTS, 0, self.floor_dots.vert_count);
                gl.disable(glow::PROGRAM_POINT_SIZE);

                self.bind_solid(
                    gl,
                    &mv_root,
                    &proj,
                    0.0,
                    pal.line_primary,
                    snap.floor_alpha,
                    pal.ground,
                    FOG_DENSITY,
                );
                gl.bind_vertex_array(Some(self.floor_rules.vao));
                gl.draw_arrays(glow::LINES, 0, self.floor_rules.vert_count);

                self.bind_solid(
                    gl,
                    &mv_turntable,
                    &proj,
                    0.0,
                    pal.line_detail,
                    snap.floor_alpha * 1.15,
                    pal.ground,
                    FOG_DENSITY,
                );
                gl.bind_vertex_array(Some(self.dim_lines.vao));
                gl.draw_arrays(glow::LINES, 0, self.dim_lines.vert_count);
            }

            // Pass 3: Ultra-faint X-ray hidden-line hint on outer steel chassis & walnut cheeks.
            if snap.xray_alpha > 0.001 {
                gl.depth_func(glow::GREATER);
                self.bind_solid(
                    gl,
                    &mv_model,
                    &proj,
                    0.0,
                    pal.line_detail,
                    snap.xray_alpha,
                    pal.ground,
                    FOG_DENSITY,
                );
                gl.bind_vertex_array(Some(self.xray_creases.vao));
                gl.draw_arrays(glow::LINES, 0, self.xray_creases.vert_count);
            }

            // Pass 4: Welded architectural creases + GPU view-dependent silhouette contours.
            gl.depth_func(glow::LEQUAL);
            if snap.primary_alpha > 0.001 {
                self.bind_solid(
                    gl,
                    &mv_model,
                    &proj,
                    0.0010,
                    pal.line_primary,
                    snap.primary_alpha,
                    pal.ground,
                    FOG_DENSITY,
                );
                gl.bind_vertex_array(Some(self.primary_creases.vao));
                gl.draw_arrays(glow::LINES, 0, self.primary_creases.vert_count);
            }
            if snap.control_alpha > 0.001 {
                self.bind_solid(
                    gl,
                    &mv_model,
                    &proj,
                    0.0012,
                    pal.line_control,
                    snap.control_alpha,
                    pal.ground,
                    FOG_DENSITY,
                );
                gl.bind_vertex_array(Some(self.control_creases.vao));
                gl.draw_arrays(glow::LINES, 0, self.control_creases.vert_count);
            }
            if snap.detail_alpha > 0.001 {
                self.bind_solid(
                    gl,
                    &mv_model,
                    &proj,
                    0.0009,
                    pal.line_detail,
                    snap.detail_alpha,
                    pal.ground,
                    FOG_DENSITY,
                );
                gl.bind_vertex_array(Some(self.detail_creases.vao));
                gl.draw_arrays(glow::LINES, 0, self.detail_creases.vert_count);
            }

            if snap.primary_alpha > 0.001 && self.primary_sils.vert_count > 0 {
                self.bind_sil(
                    gl,
                    &model,
                    &view,
                    &proj,
                    snap.cam_pos,
                    0.0015,
                    pal.line_primary,
                    snap.primary_alpha,
                    pal.ground,
                );
                gl.bind_vertex_array(Some(self.primary_sils.vao));
                gl.draw_arrays(glow::LINES, 0, self.primary_sils.vert_count);
            }
            if snap.control_alpha > 0.001 && self.control_sils.vert_count > 0 {
                self.bind_sil(
                    gl,
                    &model,
                    &view,
                    &proj,
                    snap.cam_pos,
                    0.0017,
                    pal.line_control,
                    snap.control_alpha,
                    pal.ground,
                );
                gl.bind_vertex_array(Some(self.control_sils.vao));
                gl.draw_arrays(glow::LINES, 0, self.control_sils.vert_count);
            }
            if snap.detail_alpha > 0.001 && self.detail_sils.vert_count > 0 {
                self.bind_sil(
                    gl,
                    &model,
                    &view,
                    &proj,
                    snap.cam_pos,
                    0.0013,
                    pal.line_detail,
                    snap.detail_alpha,
                    pal.ground,
                );
                gl.bind_vertex_array(Some(self.detail_sils.vao));
                gl.draw_arrays(glow::LINES, 0, self.detail_sils.vert_count);
            }

            // Pass 5: Filter cutoff scanning plane (`skin.accent`).
            if snap.cutoff_slice_alpha > 0.005 {
                let slice_mv = mat4_mul(&mv_turntable, &mat4_translate(snap.cutoff_x, 0.0, 0.0));
                self.bind_solid(
                    gl,
                    &slice_mv,
                    &proj,
                    0.0,
                    pal.accent,
                    snap.cutoff_slice_alpha,
                    pal.ground,
                    FOG_DENSITY,
                );
                gl.bind_vertex_array(Some(self.cutoff_slice.vao));
                gl.draw_arrays(glow::LINES, 0, self.cutoff_slice.vert_count);
            }

            // Pass 6: Lit hardware LEDs & 3-digit "002" 7-segment display (`skin.accent`).
            if snap.lit_led_alpha > 0.005 {
                gl.depth_func(glow::LESS);
                gl.enable(glow::POLYGON_OFFSET_FILL);
                gl.polygon_offset(-1.5, -1.5);

                self.bind_solid(
                    gl,
                    &mv_model,
                    &proj,
                    0.0,
                    pal.accent,
                    snap.lit_led_alpha,
                    pal.ground,
                    FOG_DENSITY,
                );
                gl.bind_vertex_array(Some(self.lit_led.vao));
                gl.draw_elements(
                    glow::TRIANGLES,
                    self.lit_led.index_count,
                    glow::UNSIGNED_INT,
                    0,
                );

                self.bind_solid(
                    gl,
                    &mv_model,
                    &proj,
                    0.0,
                    pal.accent_soft,
                    snap.lit_seg7_alpha,
                    pal.ground,
                    FOG_DENSITY,
                );
                gl.bind_vertex_array(Some(self.lit_seg7.vao));
                gl.draw_elements(
                    glow::TRIANGLES,
                    self.lit_seg7.index_count,
                    glow::UNSIGNED_INT,
                    0,
                );

                gl.disable(glow::POLYGON_OFFSET_FILL);
                gl.polygon_offset(0.0, 0.0);
            }

            // Pass 7: Dynamic 3D corner-bracket callout box (`skin.accent`).
            if snap.focus_bracket_alpha > 0.01 {
                if focus_size_changed(self.last_focus_size, snap.focus_size) {
                    let verts = build_focus_bracket_vertices(
                        snap.focus_size[0],
                        snap.focus_size[1],
                        snap.focus_size[2],
                    );
                    gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.focus_bracket.vbo));
                    gl.buffer_sub_data_u8_slice(glow::ARRAY_BUFFER, 0, slice_as_bytes(&verts));
                    self.last_focus_size = snap.focus_size;
                }

                let focus_mv = mat4_mul(
                    &mv_model,
                    &mat4_translate(snap.focus_pos[0], snap.focus_pos[1], snap.focus_pos[2]),
                );
                gl.depth_func(glow::LEQUAL);
                self.bind_solid(
                    gl,
                    &focus_mv,
                    &proj,
                    0.0,
                    pal.accent,
                    snap.focus_bracket_alpha,
                    pal.ground,
                    FOG_DENSITY,
                );
                gl.bind_vertex_array(Some(self.focus_bracket.vao));
                gl.draw_arrays(glow::LINES, 0, self.focus_bracket.vert_count);
            }

            // Resolve MSAA offscreen FBO into egui's active draw framebuffer.
            if let Some(ref m) = self.msaa {
                let clip = info.clip_rect_in_pixels();
                if m.scaled {
                    let src_fbo = if let Some(rfbo) = m.resolve_fbo {
                        gl.disable(glow::SCISSOR_TEST);
                        gl.bind_framebuffer(glow::READ_FRAMEBUFFER, Some(m.fbo));
                        gl.bind_framebuffer(glow::DRAW_FRAMEBUFFER, Some(rfbo));
                        gl.blit_framebuffer(
                            0,
                            0,
                            m.width,
                            m.height,
                            0,
                            0,
                            m.width,
                            m.height,
                            glow::COLOR_BUFFER_BIT,
                            glow::NEAREST,
                        );
                        rfbo
                    } else {
                        m.fbo
                    };
                    gl.enable(glow::SCISSOR_TEST);
                    gl.scissor(
                        clip.left_px,
                        clip.from_bottom_px,
                        clip.width_px,
                        clip.height_px,
                    );
                    gl.bind_framebuffer(glow::READ_FRAMEBUFFER, Some(src_fbo));
                    gl.bind_framebuffer(glow::DRAW_FRAMEBUFFER, target_fbo);
                    gl.blit_framebuffer(
                        0,
                        0,
                        m.width,
                        m.height,
                        vp.left_px,
                        vp.from_bottom_px,
                        vp.left_px + w,
                        vp.from_bottom_px + h,
                        glow::COLOR_BUFFER_BIT,
                        glow::LINEAR,
                    );
                } else {
                    gl.enable(glow::SCISSOR_TEST);
                    gl.scissor(
                        clip.left_px,
                        clip.from_bottom_px,
                        clip.width_px,
                        clip.height_px,
                    );
                    gl.bind_framebuffer(glow::READ_FRAMEBUFFER, Some(m.fbo));
                    gl.bind_framebuffer(glow::DRAW_FRAMEBUFFER, target_fbo);
                    gl.blit_framebuffer(
                        0,
                        0,
                        m.width,
                        m.height,
                        vp.left_px,
                        vp.from_bottom_px,
                        vp.left_px + w,
                        vp.from_bottom_px + h,
                        glow::COLOR_BUFFER_BIT,
                        glow::NEAREST,
                    );
                }
                gl.bind_framebuffer(glow::FRAMEBUFFER, target_fbo);
            }

            // Restore clean GL state before returning control to egui_glow.
            gl.depth_mask(false);
            gl.depth_func(glow::LESS);
            gl.disable(glow::DEPTH_TEST);
            gl.disable(glow::POLYGON_OFFSET_FILL);
            gl.disable(glow::PROGRAM_POINT_SIZE);
            gl.bind_vertex_array(None);
            gl.bind_buffer(glow::ARRAY_BUFFER, None);
            gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, None);
            gl.use_program(None);
        }
    }

    #[allow(clippy::too_many_arguments)]
    unsafe fn bind_solid(
        &self,
        gl: &glow::Context,
        mv: &Mat4,
        proj: &Mat4,
        depth_bias: f32,
        color: [f32; 3],
        opacity: f32,
        fog_color: [f32; 3],
        fog_density: f32,
    ) {
        use glow::HasContext as _;
        unsafe {
            gl.use_program(Some(self.solid_prog));
            gl.uniform_matrix_4_f32_slice(self.solid_u.model_view.as_ref(), false, mv);
            gl.uniform_matrix_4_f32_slice(self.solid_u.proj.as_ref(), false, proj);
            gl.uniform_1_f32(self.solid_u.depth_bias.as_ref(), depth_bias);
            gl.uniform_3_f32_slice(self.solid_u.color.as_ref(), &color);
            gl.uniform_1_f32(self.solid_u.opacity.as_ref(), opacity);
            gl.uniform_3_f32_slice(self.solid_u.fog_color.as_ref(), &fog_color);
            gl.uniform_1_f32(self.solid_u.fog_density.as_ref(), fog_density);
        }
    }

    #[allow(clippy::too_many_arguments)]
    unsafe fn bind_sil(
        &self,
        gl: &glow::Context,
        model: &Mat4,
        view: &Mat4,
        proj: &Mat4,
        cam_pos: [f32; 3],
        depth_bias: f32,
        color: [f32; 3],
        opacity: f32,
        fog_color: [f32; 3],
    ) {
        use glow::HasContext as _;
        unsafe {
            gl.use_program(Some(self.sil_prog));
            gl.uniform_matrix_4_f32_slice(self.sil_u.model.as_ref(), false, model);
            gl.uniform_matrix_4_f32_slice(self.sil_u.view.as_ref(), false, view);
            gl.uniform_matrix_4_f32_slice(self.sil_u.proj.as_ref(), false, proj);
            gl.uniform_3_f32_slice(self.sil_u.cam_pos.as_ref(), &cam_pos);
            gl.uniform_1_f32(self.sil_u.depth_bias.as_ref(), depth_bias);
            gl.uniform_3_f32_slice(self.sil_u.color.as_ref(), &color);
            gl.uniform_1_f32(self.sil_u.opacity.as_ref(), opacity);
            gl.uniform_3_f32_slice(self.sil_u.fog_color.as_ref(), &fog_color);
            gl.uniform_1_f32(self.sil_u.fog_density.as_ref(), FOG_DENSITY);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::SUNBOX_SKIN;

    #[test]
    fn sunbox_glb_extracts_all_architectural_layers() {
        let g = shared_geometry();
        // Solid occluder covers steel chassis, wood cheeks, 40 knobs, 43 buttons, rear I/O.
        assert!(g.occluder_indices.len() / 3 > 10_000);
        // Lit hardware accents (23 active status/matrix LEDs + 3-digit "002" 7-seg display).
        assert!(g.lit_led_indices.len() / 3 > 100);
        assert!(g.lit_seg7_indices.len() / 3 > 100);
        // Welded creases + GPU view-dependent silhouettes are all populated.
        assert!(g.primary_creases.len() > 200);
        assert!(g.control_creases.len() > 500);
        assert!(g.detail_creases.len() > 200);
        assert!(g.xray_creases.len() > 100);
        assert!(g.primary_sils.len() > 100);
        assert!(g.control_sils.len() > 2_000);
        assert!(g.detail_sils.len() > 500);
        // Drafting floor & scanning plane.
        assert_eq!(g.floor_dots.len(), 25 * 17);
        assert_eq!(g.cutoff_slice.len(), 10);
    }

    #[test]
    fn skin_palette_adapts_across_sunbox_and_builtin_skins() {
        let sunbox = SkinPalette::from_skin(SUNBOX_SKIN);
        assert!(sunbox.is_light_ground);
        assert!((sunbox.ground[0] - f32::from(SUNBOX_SKIN.ground.r()) / 255.0).abs() < 1e-4);
        assert!((sunbox.accent[0] - f32::from(SUNBOX_SKIN.accent.r()) / 255.0).abs() < 1e-4);

        let studio = SkinPalette::from_skin(Skin::STUDIO);
        assert!(!studio.is_light_ground);
        let blueprint = SkinPalette::from_skin(Skin::BLUEPRINT);
        assert!(!blueprint.is_light_ground);
        let silver = SkinPalette::from_skin(Skin::SILVER);
        assert!(silver.is_light_ground);
    }

    #[test]
    fn all_tabs_have_distinct_views_and_converge() {
        let mut bg = Bg3d::new(true);
        assert!(bg.is_visible());
        assert!(bg.needs_repaint());

        for (idx, &expected) in BgView::ALL.iter().enumerate() {
            assert_eq!(BgView::from_page(idx), expected);
            bg.set_view(expected);
            assert_eq!(bg.view(), expected);
            for _ in 0..240 {
                bg.step(0.016);
            }
            let snap = bg.snapshot(SUNBOX_SKIN);
            let preset = view_preset(expected);
            assert!((snap.cam_pos[0] - preset.cam_pos[0]).abs() < 0.08);
            assert!((snap.look_at[0] - preset.look_at[0]).abs() < 0.08);
            assert!(snap.show_model);
        }

        // Filter cutoff drives the scanning frame smoothly.
        bg.set_view(BgView::Filter);
        bg.set_params(BgParams {
            cutoff: 1.0,
            ..BgParams::default()
        });
        for _ in 0..200 {
            bg.step(0.016);
        }
        let snap = bg.snapshot(SUNBOX_SKIN);
        assert!(snap.cutoff_slice_alpha > 0.15);
        assert!(snap.focus_bracket_alpha > 0.15);
        assert!((snap.cutoff_x - 0.5 * (BOX_W - 0.5)).abs() < 0.05);

        // Disabling stops rendering and repaints immediately.
        bg.set_enabled(false);
        assert!(!bg.is_visible());
        assert!(!bg.needs_repaint());
    }

    #[test]
    fn focus_bracket_has_24_corner_arms() {
        let verts = build_focus_bracket_vertices(2.55, 0.58, 1.18);
        assert_eq!(verts.len(), 48);
        for v in verts {
            assert!(v.0[0].abs() <= 1.2751);
            assert!(v.0[1].abs() <= 0.2901);
            assert!(v.0[2].abs() <= 0.5901);
        }
    }

    #[test]
    fn mat4_identity_and_perspective_are_finite() {
        let p = mat4_perspective(20.0, 1280.0 / 960.0, 0.5, 160.0);
        let v = mat4_look_at([12.5, 13.5, 24.5], [0.0, -0.20, 0.0], [0.0, 1.0, 0.0]);
        let mv = mat4_mul(&v, &MAT4_IDENTITY);
        assert!(p.iter().all(|x| x.is_finite()));
        assert!(mv.iter().all(|x| x.is_finite()));
    }

    #[test]
    fn msaa_target_spec_reduces_fill_rate_on_hidpi() {
        assert_eq!(
            msaa_target_spec(800, 600, 1.0),
            MsaaSpec {
                width: 800,
                height: 600,
                requested_samples: 4,
                scaled: false,
            }
        );
        assert_eq!(
            msaa_target_spec(1600, 1200, 2.0),
            MsaaSpec {
                width: 800,
                height: 600,
                requested_samples: 2,
                scaled: true,
            }
        );
        assert_eq!(
            msaa_target_spec(800, 600, f32::NAN),
            MsaaSpec {
                width: 800,
                height: 600,
                requested_samples: 4,
                scaled: false,
            }
        );
    }

    #[test]
    fn transition_detection_settles_after_convergence() {
        let mut bg = Bg3d::new(true);
        assert!(!bg.is_transitioning());
        bg.set_view(BgView::Routing);
        assert!(bg.is_transitioning());
        for _ in 0..300 {
            bg.step(0.016);
        }
        assert!(!bg.is_transitioning());
    }
}
