//! Complete synth OS v2.02 Single (`64 × u16`) and Multi (`34 × u16`) binary patch
//! encoders/decoders and canonical hardware display tables.
//!
//! Every Single and Multi field packs directly into the exact 16-bit external bus words read
//! by the unmodified PIC17C44 firmware (`0x48E5` Load Single / `0x49AE` Load Multi).

#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_possible_wrap,
    clippy::cast_sign_loss
)]

use serde::{Deserialize, Serialize};

use crate::init_patch;
use crate::params::NUM_CC_PARAMS;

/// All 32 hardware CV destinations targeted by the Velocity & MIDI Controller Matrices
/// (`0x2526`).
pub const CV_DEST_NAMES: [&str; 32] = [
    "00 VC1PI", "01 VC2PI", "02 RC1PI", "03 RC2PI", "04 VC1PW", "05 VC2PW", "06 VC1LV", "07 VC2LV",
    "08 NOILV", "09 RC1LV", "10 RC2LV", "11 E1ATT", "12 E1DEC", "13 E1SUS", "14 E1REL", "15 E2ATT",
    "16 E2DEC", "17 E2SUS", "18 E2REL", "19 CUTOF", "20 POLE1", "21 POLE2", "22 POLE3", "23 POLE4",
    "24 FEAMT", "25 RESON", "26 VEAMT", "27 R1AMT", "28 R2AMT", "29 R3AMT", "30 KYTRC", "31 R4AMT",
];

/// Velocity & Assignable Controller curve labels (`<7:6>` of Dest/Curve byte).
pub const MOD_CURVE_LABELS: [&str; 4] = ["LIN", "LOG", "EXP1", "EXP2"];

/// Key / Voice Allocation Mode labels (`0x6E<3:2>`).
pub const KEY_MODE_LABELS: [&str; 4] = ["PO CYC", "PO FIX", "MO RTR", "MO LEG"];

/// Glide / Portamento Mode labels (`0x6E<1:0>`).
pub const GLIDE_MODE_LABELS: [&str; 4] = ["NORMAL", "FINGER", "AUTO", "GLISS"];

/// RCO Octave Range labels (`0x6E<5:4>` and `<7:6>`).
pub const RCO_OCTAVE_LABELS: [&str; 3] = ["-1 OCT", "0 OCT", "+1 OCT"];

/// Shows an RCO loop range (`0xE6` / `0xE7`) as the panel's two knobs `1..=16`: how many blocks
/// of 16 waves, and how many waves within a block, the oscillator runs through. `01/01` stays on
/// the selected wave; `16/16` plays the whole bank like a sample.
#[must_use]
pub fn loop_range_label(range: i32) -> String {
    format!("{:02}/{:02}", (range >> 4 & 15) + 1, (range & 15) + 1)
}

/// Note lengths to choose from for the clocked LFOs, in MIDI clocks. The OS counts 0 as 256.
pub const LFO_CLOCKS: [u8; 16] = [3, 4, 6, 8, 9, 12, 16, 18, 24, 32, 36, 48, 72, 96, 192, 0];

/// Names `clocks` MIDI clocks (24 to a quarter note; `T` for triplet, `D` for dotted).
#[must_use]
pub fn clocks_label(clocks: u8) -> String {
    let name = match clocks {
        3 => "1/32",
        4 => "1/16 T",
        6 => "1/16",
        8 => "1/8 T",
        9 => "1/16 D",
        12 => "1/8",
        16 => "1/4 T",
        18 => "1/8 D",
        24 => "1/4",
        32 => "1/2 T",
        36 => "1/4 D",
        48 => "1/2",
        72 => "1/2 D",
        96 => "1/1",
        192 => "2/1",
        0 => "256 CLK",
        _ => return format!("{clocks} CLK"),
    };
    name.to_owned()
}

/// Step lengths of the arpeggiator.
pub const ARP_LENGTH_LABELS: [&str; 7] = ["1/32", "1/16", "1/16 D", "1/8", "1/8 D", "1/4", "1/2"];
/// Ways of the arpeggiator through the octaves.
pub const ARP_DIRECTION_LABELS: [&str; 3] = ["UP", "DOWN", "UP/DN"];

/// The arpeggiator, saved with the project. It belongs to no preset, as on the hardware.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct Arpeggiator {
    pub on: bool,
    pub latch: bool,
    pub chord: bool,
    /// Octaves to run through (`1..=4`).
    pub octaves: u8,
    /// Index in [`ARP_LENGTH_LABELS`].
    pub length: u8,
    /// Index in [`ARP_DIRECTION_LABELS`].
    pub direction: u8,
    /// Variation of the way through the octaves (`0..=63`).
    pub scheme: u8,
}

impl Default for Arpeggiator {
    fn default() -> Self {
        Self {
            on: false,
            latch: false,
            chord: false,
            octaves: 1,
            length: 1,
            direction: 0,
            scheme: 0,
        }
    }
}

impl From<Arpeggiator> for sunbox_core::Arpeggiator {
    fn from(arp: Arpeggiator) -> Self {
        Self {
            on: arp.on,
            latch: arp.latch,
            chord: arp.chord,
            octaves: arp.octaves.clamp(1, 4) - 1,
            length: arp.length,
            direction: arp.direction,
            scheme: arp.scheme,
        }
    }
}

/// Voice Output Bus labels (`0xB6`: `0xFF` = MIX, `0..=7` = OUT 1..8; UI index `0..=8`).
pub const OUTPUT_LABELS: [&str; 9] = [
    "MIX", "OUT 1", "OUT 2", "OUT 3", "OUT 4", "OUT 5", "OUT 6", "OUT 7", "OUT 8",
];

/// Descriptive themes for the 8 built-in CC0 1.0 RCO Wave Flash banks.
pub const WAVE_BANK_NAMES: [&str; 8] = [
    "B1 · ANALOG / ADDITIVE",
    "B2 · PPG / FORMANT",
    "B3 · FM / METALLIC",
    "B4 · HARD-SYNC",
    "B5 · ORGAN / REED",
    "B6 · GLASS / BELL",
    "B7 · DIGITAL / GRIT",
    "B8 · SPECTRAL PAD",
];

/// Formats an assignable MIDI controller source value (`0..=130`):
/// `0..=127` -> `"CC 000".."CC 127"`, `128` -> `"AFTER"`, `129` -> `"PITCH"`, `130` -> `"PRESS"`.
#[must_use]
pub fn format_ctrl_source(v: i32) -> String {
    match v.clamp(0, 130) {
        128 => "AFTER".to_owned(),
        129 => "PITCH".to_owned(),
        130 => "PRESS".to_owned(),
        cc => format!("CC {cc:03}"),
    }
}

/// Converts UI controller source index (`0..=130`) to raw hardware byte (`0..=127`, `0x80`, `0x81`, `0x82`).
#[must_use]
pub const fn ctrl_source_to_hw(idx: u8) -> u8 {
    match idx {
        128 => 0x80, // Channel Aftertouch
        129 => 0x81, // Pitch Bend
        130 => 0x82, // Poly Aftertouch
        cc => cc & 0x7F,
    }
}

/// Converts raw hardware controller source byte to UI index (`0..=130`).
#[must_use]
pub const fn ctrl_source_from_hw(hw: u8) -> u8 {
    match hw {
        0x80 => 128,
        0x81 => 129,
        0x82 => 130,
        cc => cc & 0x7F,
    }
}

/// One slot in the 8-slot Velocity Modulation Matrix (`words 0x2D..=0x34`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct VelModSlot {
    /// Signed modulation depth (`-128..=127`).
    pub amount: i8,
    /// Modulation curve (`0=LIN, 1=LOG, 2=EXP1, 3=EXP2`).
    pub curve: u8,
    /// Target CV channel (`0..=31`).
    pub dest: u8,
}

/// One slot in the 4-slot Assignable MIDI Controller Matrix (`words 0x36..=0x39` + `0x04..=0x07` hi).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct CtrlModSlot {
    /// Source index (`0..=127` CC#, `128=AFTER`, `129=PITCH`, `130=PRESS`).
    pub source: u8,
    /// Signed modulation depth (`-128..=127`).
    pub amount: i8,
    /// Modulation curve (`0=LIN, 1=LOG, 2=EXP1, 3=EXP2`).
    pub curve: u8,
    /// Target CV channel (`0..=31`).
    pub dest: u8,
}

/// Deep (non-CC or extended-range) Single patch parameters packed into the 64-word hardware
/// Single Patch.
#[allow(clippy::struct_excessive_bools)]
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct SingleDeepParams {
    pub rco1_fine: i8,
    pub rco2_fine: i8,
    pub rco1_octave: u8,      // 0=-1, 1=0, 2=+1
    pub rco2_octave: u8,      // 0=-1, 1=0, 2=+1
    pub key_mode: u8,         // 0..=3
    pub glide_mode: u8,       // 0..=3
    pub clk_div: u8,          // MIDI clocks, 0 = 256
    pub arp_div: u8,          // LFO speed in BPM, 0..=234 (not in the editor)
    pub rco_loop_start: u8,   // 0..=251
    pub rco_sample_start: u8, // 0..=251
    pub rco_fm: u8,           // 0..=250
    pub rco_fine_loop: u8,    // 0..=255
    pub rco1_loop_range: u8,  // wave-number bits the RCO runs through (0 = one wave)
    pub rco2_loop_range: u8,  // wave-number bits the RCO runs through (0 = one wave)
    pub rco1_wave_full: u8,   // full 0..=251 wave index (extends CC 102's 0..=127)
    pub rco2_wave_full: u8,   // full 0..=251 wave index (extends CC 103's 0..=127)
    pub lfo1_fast: bool,      // 0xC0<4>
    pub lfo1_clk_sync: bool,  // 0xC0<6>
    pub lfo2_fast: bool,      // 0xC1<4>
    pub lfo2_clk_sync: bool,  // 0xC1<6>
    pub pan_stereo: u8,       // 0xE8 (0..=255)
    pub output_no: u8,        // 0=MIX, 1..=8=OUT 1..8
    pub vel_matrix: [VelModSlot; 8],
    pub ctrl_matrix: [CtrlModSlot; 4],
}

impl Default for SingleDeepParams {
    fn default() -> Self {
        Self::from_words(&init_patch::single())
    }
}

impl SingleDeepParams {
    /// Decodes all deep Single patch parameters from a 64-word hardware Single Patch buffer.
    #[must_use]
    pub fn from_words(w: &[u16; 64]) -> Self {
        let w02_lo = (w[0x02] & 0xFF) as u8;
        let lfo1_mode = (w[0x29] & 0xFF) as u8;
        let lfo2_mode = (w[0x29] >> 8) as u8;
        let out_raw = (w[0x35] & 0xFF) as u8;
        let output_no = if out_raw == 0xFF || out_raw > 7 {
            0
        } else {
            out_raw + 1
        };

        let mut vel_matrix = [VelModSlot::default(); 8];
        for (i, slot) in vel_matrix.iter_mut().enumerate() {
            let word = w[0x2D + i];
            // Verified against `SUNOS_202.MID` `0x0D7E..0x0D95` & `0x0E2B`:
            // lo byte (`0xA0+2i`) = signed Amount, hi byte (`0xA1+2i`) = Curve<7:6> | Dest<4:0>.
            let amt = (word & 0xFF) as u8 as i8;
            let dc = (word >> 8) as u8;
            *slot = VelModSlot {
                amount: amt,
                curve: (dc >> 6) & 3,
                dest: dc & 0x1F,
            };
        }

        let mut ctrl_matrix = [CtrlModSlot::default(); 4];
        for (i, slot) in ctrl_matrix.iter_mut().enumerate() {
            let word = w[0x36 + i];
            let src_hw = (word >> 8) as u8;
            let amt = ((word & 0xFF) as u8) as i8;
            let dc = (w[0x04 + i] >> 8) as u8;
            *slot = CtrlModSlot {
                source: ctrl_source_from_hw(src_hw),
                amount: amt,
                curve: (dc >> 6) & 3,
                dest: dc & 0x1F,
            };
        }

        Self {
            rco1_fine: (w[0x00] & 0xFF) as u8 as i8,
            rco2_fine: (w[0x01] & 0xFF) as u8 as i8,
            rco1_octave: ((w02_lo >> 4) & 3).min(2),
            rco2_octave: ((w02_lo >> 6) & 3).min(2),
            key_mode: (w02_lo >> 2) & 3,
            glide_mode: w02_lo & 3,
            clk_div: (w[0x03] >> 8) as u8,
            arp_div: ((w[0x03] & 0xFF) as u8).min(234),
            rco_loop_start: ((w[0x08] >> 8) as u8).min(251),
            rco_sample_start: ((w[0x09] >> 8) as u8).min(251),
            rco_fm: ((w[0x0A] >> 8) as u8).min(250),
            rco_fine_loop: (w[0x0B] >> 8) as u8,
            rco1_loop_range: (w[0x27] >> 8) as u8,
            rco2_loop_range: (w[0x28] >> 8) as u8,
            rco1_wave_full: ((w[0x27] & 0xFF) as u8).min(251),
            rco2_wave_full: ((w[0x28] & 0xFF) as u8).min(251),
            // Verified against `SUNOS_202.MID` `0x5C98` & `0x51C5`: bit 4 = 0 is FAST, bit 4 = 1 is SLOW.
            lfo1_fast: (lfo1_mode & 0x10) == 0,
            lfo1_clk_sync: (lfo1_mode & 0x40) != 0,
            lfo2_fast: (lfo2_mode & 0x10) == 0,
            lfo2_clk_sync: (lfo2_mode & 0x40) != 0,
            pan_stereo: (w[0x35] >> 8) as u8,
            output_no,
            vel_matrix,
            ctrl_matrix,
        }
    }
}

/// Packs all UI state (CC parameters, extra CCs, discrete switches, routing slots, deep
/// parameters, and 12-char name) into an exact 64-word Sunbox Single Patch (`0x8300..0x841F`).
#[allow(
    clippy::too_many_arguments,
    clippy::too_many_lines,
    clippy::fn_params_excessive_bools,
    clippy::many_single_char_names
)]
#[must_use]
pub fn pack_single_words(
    base_words: &[u16; 64],
    cc: &[i32; NUM_CC_PARAMS],
    extra_cc: &[i32; 5],
    vco1_saw: bool,
    vco1_pulse: bool,
    vco2_saw: bool,
    vco2_pulse: bool,
    vco2_sync: bool,
    env1_invert: bool,
    vco1_restart: bool,
    noise_pink: bool,
    vco1_octave: u8,
    vco2_octave: u8,
    pole_lp: [bool; 4],
    filter_4pole: bool,
    lfo1_wave: u8,
    lfo2_wave: u8,
    lfo1_sync: bool,
    lfo2_sync: bool,
    glide_on: bool,
    rco_bank: u8,
    routing_slots: [[u8; 4]; 4],
    deep: &SingleDeepParams,
    name: &str,
) -> [u16; 64] {
    let mut w = *base_words;
    let cc8 = |idx: usize| -> u8 { ((cc[idx].clamp(0, 127) as u8) << 1).min(254) };

    // Words 0x00..0x03
    w[0x00] = (u16::from(vco1_octave.min(4)) << 8) | u16::from(deep.rco1_fine as u8);
    w[0x01] = (u16::from(vco2_octave.min(4)) << 8) | u16::from(deep.rco2_fine as u8);
    let byte_6e = ((deep.rco2_octave.min(2) & 3) << 6)
        | ((deep.rco1_octave.min(2) & 3) << 4)
        | ((deep.key_mode & 3) << 2)
        | (deep.glide_mode & 3);
    w[0x02] = (u16::from(rco_bank & 7) << 8) | u16::from(byte_6e);
    w[0x03] = (u16::from(deep.clk_div) << 8) | u16::from(deep.arp_div.min(234));

    // Words 0x04..0x07: hi = Ctrl 1..4 Dest/Curve, lo = VC1PW, VC2PW, VC1LV, VC2LV
    let ctrl_dc = |i: usize| -> u8 {
        ((deep.ctrl_matrix[i].curve & 3) << 6) | (deep.ctrl_matrix[i].dest & 0x1F)
    };
    w[0x04] = (u16::from(ctrl_dc(0)) << 8) | u16::from(cc8(14));
    w[0x05] = (u16::from(ctrl_dc(1)) << 8) | u16::from(cc8(15));
    w[0x06] = (u16::from(ctrl_dc(2)) << 8) | u16::from(cc8(8));
    w[0x07] = (u16::from(ctrl_dc(3)) << 8) | u16::from(cc8(9));

    // Words 0x08..0x0B: hi = RCO Loop/Start/FM/FineLoop, lo = NOILV, RC1LV, RC2LV, E1ATT
    w[0x08] = (u16::from(deep.rco_loop_start.min(251)) << 8) | u16::from(cc8(12));
    w[0x09] = (u16::from(deep.rco_sample_start.min(251)) << 8) | u16::from(cc8(10));
    w[0x0A] = (u16::from(deep.rco_fm.min(250)) << 8) | u16::from(cc8(11));
    w[0x0B] = (u16::from(deep.rco_fine_loop) << 8) | u16::from(cc8(4));

    // Words 0x0C..0x1F: lo = Envelope, Filter, VCA, Routing Amt, Keytrack
    let set_lo = |word: &mut u16, lo: u8| *word = (*word & 0xFF00) | u16::from(lo);
    set_lo(&mut w[0x0C], cc8(5)); // E1DEC
    set_lo(&mut w[0x0D], cc8(26)); // E1SUS
    set_lo(&mut w[0x0E], cc8(27)); // E1REL
    set_lo(&mut w[0x0F], cc8(28)); // E2ATT
    set_lo(&mut w[0x10], cc8(29)); // E2DEC
    set_lo(&mut w[0x11], cc8(30)); // E2SUS
    set_lo(&mut w[0x12], cc8(6)); // E2REL
    set_lo(&mut w[0x13], cc8(0)); // CUTOF
    set_lo(&mut w[0x14], cc8(21)); // POLE1
    set_lo(&mut w[0x15], cc8(22)); // POLE2
    set_lo(&mut w[0x16], cc8(23)); // POLE3
    set_lo(&mut w[0x17], cc8(24)); // POLE4
    set_lo(&mut w[0x18], cc8(3)); // FEAMT
    set_lo(&mut w[0x19], cc8(1)); // RESON
    set_lo(&mut w[0x1A], cc8(31)); // VEAMT
    set_lo(
        &mut w[0x1B],
        ((extra_cc[0].clamp(0, 127) as u8) << 1).min(254),
    ); // R1AMT
    set_lo(
        &mut w[0x1C],
        ((extra_cc[1].clamp(0, 127) as u8) << 1).min(254),
    ); // R2AMT
    set_lo(
        &mut w[0x1D],
        ((extra_cc[2].clamp(0, 127) as u8) << 1).min(254),
    ); // R3AMT
    set_lo(&mut w[0x1E], cc8(25)); // KYTRC
    set_lo(
        &mut w[0x1F],
        ((extra_cc[3].clamp(0, 127) as u8) << 1).min(254),
    ); // R4AMT

    // Words 0x20..0x24: 10-byte voice digital latches (lo = even 0x42..0x4A, hi = odd 0x43..0x4B)
    let mut l = [0u8; 10];
    // Routing slots: UI encoding 0=Off, 1..=8 = hardware index 0..=7
    let enc_src = |v: u8| -> (u8, bool) {
        if v == 0 || v > 8 {
            (0, true)
        } else {
            (v - 1, false)
        }
    };
    let mut s1 = [0u8; 4];
    let mut s2 = [0u8; 4];
    let mut md = [0u8; 4];
    let mut ds_inv = [7u8; 4];
    let mut r_off = [false; 4];
    let mut s1_off = [false; 4];
    let mut s2_off = [false; 4];
    for i in 0..4 {
        let (a, ao) = enc_src(routing_slots[i][0]);
        let (b, bo) = enc_src(routing_slots[i][1]);
        let (m, mo) = enc_src(routing_slots[i][2]);
        let (d, doff) = enc_src(routing_slots[i][3]);
        s1[i] = a;
        s2[i] = b;
        md[i] = m;
        ds_inv[i] = (!d) & 7;
        s1_off[i] = ao;
        s2_off[i] = bo;
        r_off[i] = doff || mo || (ao && bo);
    }

    // Verified against `SUNOS_202.MID` (`0x65C0..0x666D`, `0x4A8F..0x4C33`, `Init Single` @ `0x2D00`):
    // 0x42 (l[0]): R1 S1<2:0>, R1 S2<5:3>, VCO1 Pulse<6> (0=Saw,1=Pulse), VCO2 Pulse<7> (0=Saw,1=Pulse)
    let vco1_pulse_bit = vco1_pulse && !vco1_saw;
    let vco2_pulse_bit = vco2_pulse && !vco2_saw;
    l[0] = (s1[0] & 7)
        | ((s2[0] & 7) << 3)
        | (u8::from(vco1_pulse_bit) << 6)
        | (u8::from(vco2_pulse_bit) << 7);
    // 0x43 (l[1]): Pole1..4 LP<0..3>, 2-Pole<4> (0 = 4-Pole, 1 = 2-Pole)
    l[1] = u8::from(pole_lp[0])
        | (u8::from(pole_lp[1]) << 1)
        | (u8::from(pole_lp[2]) << 2)
        | (u8::from(pole_lp[3]) << 3)
        | (u8::from(!filter_4pole) << 4);
    // 0x44 (l[2]): R2 S1<2:0>, R2 S2<5:3>
    l[2] = (s1[1] & 7) | ((s2[1] & 7) << 3);
    // 0x45 (l[3]): R3 S1<2:0>, R3 S2<5:3>, VCO2 Hard Sync<6>, Envelope 1 Inverted<7>
    l[3] = (s1[2] & 7)
        | ((s2[2] & 7) << 3)
        | (u8::from(vco2_sync) << 6)
        | (u8::from(env1_invert) << 7);
    // 0x46 (l[4]): R4 S1<2:0>, R4 S2<5:3>, VCO1 Restart<7>
    l[4] = (s1[3] & 7) | ((s2[3] & 7) << 3) | (u8::from(vco1_restart) << 7);
    // 0x47 (l[5]): R1 Mod<2:0>, ~R1 Dest<5:3>, R2 Mod<1:0> in <7:6>
    l[5] = (md[0] & 7) | ((ds_inv[0] & 7) << 3) | ((md[1] & 3) << 6);
    // 0x48 (l[6]): R2 Mod<2> in <0>, ~R2 Dest<3:1>, R3 Mod<6:4>, ~R3 Dest<0> in <7>
    l[6] =
        ((md[1] >> 2) & 1) | ((ds_inv[1] & 7) << 1) | ((md[2] & 7) << 4) | ((ds_inv[2] & 1) << 7);
    // 0x49 (l[7]): ~R3 Dest<2:1> in <1:0>, R4 Mod<4:2>, ~R4 Dest<7:5>
    l[7] = ((ds_inv[2] >> 1) & 3) | ((md[3] & 7) << 2) | ((ds_inv[3] & 7) << 5);
    // 0x4A (l[8]): R1..R4 Off <3:0>, <6:4> set as in Init Single, Noise Colour<7> (1=Pink, 0=White)
    l[8] = 0x70
        | (u8::from(noise_pink) << 7)
        | u8::from(r_off[0])
        | (u8::from(r_off[1]) << 1)
        | (u8::from(r_off[2]) << 2)
        | (u8::from(r_off[3]) << 3);
    // 0x4B (l[9]): R1..R4 Src1/Src2 Off
    l[9] = u8::from(s1_off[0])
        | (u8::from(s2_off[0]) << 1)
        | (u8::from(s1_off[1]) << 2)
        | (u8::from(s2_off[1]) << 3)
        | (u8::from(s1_off[2]) << 4)
        | (u8::from(s2_off[2]) << 5)
        | (u8::from(s1_off[3]) << 6)
        | (u8::from(s2_off[3]) << 7);

    w[0x20] = (u16::from(l[1]) << 8) | u16::from(l[0]);
    w[0x21] = (u16::from(l[3]) << 8) | u16::from(l[2]);
    w[0x22] = (u16::from(l[5]) << 8) | u16::from(l[4]);
    w[0x23] = (u16::from(l[7]) << 8) | u16::from(l[6]);
    w[0x24] = (u16::from(l[9]) << 8) | u16::from(l[8]);

    // Word 0x25: hi = Glide On<7> + Intensity<6:0>, lo = Morph
    let glide_byte = (u8::from(glide_on) << 7) | (cc[18].clamp(0, 127) as u8);
    w[0x25] = (u16::from(glide_byte) << 8) | u16::from(cc8(2));

    // Word 0x26: hi = VCO2 Tune (0..15 = cc>>3), lo = VCO2 Detune (0..254)
    let vco2_semi = (cc[16].clamp(0, 127) as u8) >> 3;
    w[0x26] = (u16::from(vco2_semi) << 8) | u16::from(cc8(17));

    // Words 0x27..0x28: RCO 1 & 2 Loop Range (hi) & Full Wave # (lo: 0..=251)
    w[0x27] = (u16::from(deep.rco1_loop_range) << 8) | u16::from(deep.rco1_wave_full.min(251));
    w[0x28] = (u16::from(deep.rco2_loop_range) << 8) | u16::from(deep.rco2_wave_full.min(251));

    // Word 0x29: hi = LFO2 Mode/Wave (0xC1), lo = LFO1 Mode/Wave (0xC0)
    // Verified against `0x5C98` & `0x51C5`: bit 4 = 0 is FAST, bit 4 = 1 is SLOW.
    let lfo1_m = (lfo1_wave.min(4) & 7)
        | (u8::from(lfo1_sync) << 3)
        | (u8::from(!deep.lfo1_fast) << 4)
        | (u8::from(deep.lfo1_clk_sync) << 6);
    let lfo2_m = (lfo2_wave.min(4) & 7)
        | (u8::from(lfo2_sync) << 3)
        | (u8::from(!deep.lfo2_fast) << 4)
        | (u8::from(deep.lfo2_clk_sync) << 6);
    w[0x29] = (u16::from(lfo2_m) << 8) | u16::from(lfo1_m);

    // Word 0x2A: hi = ~LFO2 Delay, lo = ~LFO1 Delay
    let d1 = !(cc8(33));
    let d2 = !(cc8(35));
    w[0x2A] = (u16::from(d2) << 8) | u16::from(d1);

    // Words 0x2B..0x2C: LFO 1 & 2 16-bit Speed (exact `0x51C5..0x51D2` firmware law)
    let lfo_speed_16 = |val: i32, fast: bool| -> u16 {
        let v = val.clamp(0, 127) as u32;
        if fast {
            (((v >> 3) + 1) * (v * 2)).max(1) as u16
        } else {
            (v + 1) as u16
        }
    };
    w[0x2B] = lfo_speed_16(cc[32], deep.lfo1_fast);
    w[0x2C] = lfo_speed_16(cc[34], deep.lfo2_fast);

    // Words 0x2D..0x34: 8-slot Velocity Mod Matrix (lo = signed amount `0xA0+2i`, hi = curve|dest `0xA1+2i`)
    for i in 0..8 {
        let s = deep.vel_matrix[i];
        let dc = ((s.curve & 3) << 6) | (s.dest & 0x1F);
        w[0x2D + i] = (u16::from(dc) << 8) | u16::from(s.amount as u8);
    }

    // Word 0x35: hi = Pan/Stereo, lo = Output No (0xFF = MIX, 0..7 = Out 1..8)
    let out_hw = if deep.output_no == 0 {
        0xFFu8
    } else {
        (deep.output_no - 1).min(7)
    };
    w[0x35] = (u16::from(deep.pan_stereo) << 8) | u16::from(out_hw);

    // Words 0x36..0x39: 4 Assignable MIDI Controllers
    for i in 0..4 {
        let c = deep.ctrl_matrix[i];
        let src_hw = ctrl_source_to_hw(c.source);
        w[0x36 + i] = (u16::from(src_hw) << 8) | u16::from(c.amount as u8);
    }

    // Words 0x3A..0x3F: 12-char ASCII Patch Name (big-endian per word)
    encode_ascii_name(name, &mut w[0x3A..0x40]);
    w
}

/// Decodes 12 ASCII characters packed big-endian across 6 words.
#[must_use]
pub fn decode_ascii_name(words: &[u16]) -> String {
    let mut s = String::with_capacity(words.len() * 2);
    for &w in words {
        for b in [(w >> 8) as u8, (w & 0xFF) as u8] {
            if (0x20..=0x7E).contains(&b) {
                s.push(b as char);
            } else {
                s.push(' ');
            }
        }
    }
    s.trim_end().to_owned()
}

/// Encodes up to 12 ASCII characters padded with spaces big-endian across 6 words.
pub fn encode_ascii_name(name: &str, out: &mut [u16]) {
    let mut bytes = [b' '; 12];
    for (dst, ch) in bytes.iter_mut().zip(name.chars()) {
        let b = if ch.is_ascii() && (0x20..=0x7E).contains(&(ch as u8)) {
            ch as u8
        } else {
            b' '
        };
        *dst = b;
    }
    for (i, dst) in out.iter_mut().take(6).enumerate() {
        *dst = (u16::from(bytes[i * 2]) << 8) | u16::from(bytes[i * 2 + 1]);
    }
}

/// One of the 8 Parts in a Sunbox Multi Preset.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct MultiPart {
    /// Assigned Single Program (`0..=255`).
    pub single_program: u8,
    /// MIDI Channel (`0..=15` -> Ch 1..16).
    pub midi_channel: u8,
    /// Part Volume (`0..=127`).
    pub volume: u8,
    /// Output routing (`0=MIX, 1..=8=OUT 1..8`).
    pub output: u8,
    /// Voice enabled bit in 8-voice allocation mask (`0x0C` hi).
    pub voice_enabled: bool,
    /// Part Transpose (`-24..=24` semitones).
    pub transpose: i8,
    /// Voice Pan (`0..=127`, `64` = center).
    pub pan: u8,
}

impl Default for MultiPart {
    fn default() -> Self {
        Self {
            single_program: 0,
            midi_channel: 0,
            volume: 127,
            output: 0,
            voice_enabled: true,
            transpose: 0,
            pan: 64,
        }
    }
}

/// Complete 8-Part Multi Preset (`68 bytes` = `34 × u16`, `0xC500 + m * 0x22`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct MultiPatch {
    pub index: u8,
    pub name: String,
    pub parts: [MultiPart; 8],
}

impl Default for MultiPatch {
    fn default() -> Self {
        Self::from_words(0, &init_patch::multi())
    }
}

impl MultiPatch {
    /// Decodes a 34-word hardware Multi Preset (`0xC500 + m * 0x22`).
    #[must_use]
    pub fn from_words(index: u8, m: &[u16; 34]) -> Self {
        let mut parts = [MultiPart::default(); 8];
        let voice_mask = (m[0x0C] >> 8) as u8;
        for (i, part) in parts.iter_mut().enumerate() {
            let prg_word = m[i / 2];
            let single_program = if i % 2 == 0 {
                (prg_word & 0xFF) as u8
            } else {
                (prg_word >> 8) as u8
            };
            let ch_word = m[0x04 + i / 4];
            let midi_channel = ((ch_word >> ((i % 4) * 4)) & 0x0F) as u8;
            let out_word = m[0x06 + i / 4];
            let out_nib = ((out_word >> ((i % 4) * 4)) & 0x0F) as u8;
            let output = if out_nib >= 8 { 0 } else { out_nib + 1 };
            let vol_word = m[0x08 + i / 2];
            let vol8 = if i % 2 == 0 {
                (vol_word & 0xFF) as u8
            } else {
                (vol_word >> 8) as u8
            };
            let tr_word = m[0x0D + i / 2];
            let tr_raw = if i % 2 == 0 {
                (tr_word & 0xFF) as u8 as i8
            } else {
                (tr_word >> 8) as u8 as i8
            };
            let pan_word = m[0x17 + i / 2];
            let pan8 = if i % 2 == 0 {
                (pan_word & 0xFF) as u8
            } else {
                (pan_word >> 8) as u8
            };

            *part = MultiPart {
                single_program,
                midi_channel,
                volume: vol8 >> 1,
                output,
                voice_enabled: (voice_mask & (1 << i)) != 0,
                transpose: tr_raw.clamp(-24, 24),
                pan: pan8 >> 1,
            };
        }
        let name = decode_ascii_name(&m[0x1C..0x22]);
        Self {
            index: index & 0x7F,
            name: if name.is_empty() {
                "Init Multi".to_owned()
            } else {
                name
            },
            parts,
        }
    }

    /// Packs this 8-Part Multi Preset into the exact 34-word hardware Multi binary layout.
    #[must_use]
    pub fn to_words(&self) -> [u16; 34] {
        let mut m = init_patch::multi();
        for i in 0..4 {
            let p0 = self.parts[i * 2].single_program;
            let p1 = self.parts[i * 2 + 1].single_program;
            m[i] = (u16::from(p1) << 8) | u16::from(p0);

            let v0 = (self.parts[i * 2].volume.min(127) << 1) | 1;
            let v1 = (self.parts[i * 2 + 1].volume.min(127) << 1) | 1;
            m[0x08 + i] = (u16::from(v1) << 8) | u16::from(v0);

            let t0 = self.parts[i * 2].transpose.clamp(-24, 24) as u8;
            let t1 = self.parts[i * 2 + 1].transpose.clamp(-24, 24) as u8;
            m[0x0D + i] = (u16::from(t1) << 8) | u16::from(t0);

            let pan0 = self.parts[i * 2].pan.min(127) << 1;
            let pan1 = self.parts[i * 2 + 1].pan.min(127) << 1;
            m[0x17 + i] = (u16::from(pan1) << 8) | u16::from(pan0);
        }
        for w_idx in 0..2 {
            let mut ch_w = 0u16;
            let mut out_w = 0u16;
            for n in 0..4 {
                let p = &self.parts[w_idx * 4 + n];
                ch_w |= u16::from(p.midi_channel & 0x0F) << (n * 4);
                let out_nib = if p.output == 0 {
                    0x0Fu8
                } else {
                    (p.output - 1).min(7)
                };
                out_w |= u16::from(out_nib) << (n * 4);
            }
            m[0x04 + w_idx] = ch_w;
            m[0x06 + w_idx] = out_w;
        }
        let mut mask = 0u8;
        for (i, p) in self.parts.iter().enumerate() {
            if p.voice_enabled {
                mask |= 1 << i;
            }
        }
        m[0x0C] = u16::from(mask) << 8;
        encode_ascii_name(&self.name, &mut m[0x1C..0x22]);
        m
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::PARAM_DEFAULTS;

    #[test]
    fn single_deep_params_roundtrip_all_64_words() {
        let mut deep = SingleDeepParams {
            rco1_fine: -37,
            rco2_fine: 42,
            rco1_octave: 2,
            rco2_octave: 0,
            key_mode: 3,
            glide_mode: 2,
            clk_div: 48,
            arp_div: 144,
            rco_loop_start: 12,
            rco_sample_start: 8,
            rco_fm: 195,
            rco_fine_loop: 77,
            rco1_loop_range: 0x3F,
            rco2_loop_range: 0,
            rco1_wave_full: 211,
            rco2_wave_full: 188,
            lfo1_fast: true,
            lfo1_clk_sync: true,
            lfo2_fast: false,
            lfo2_clk_sync: true,
            pan_stereo: 172,
            output_no: 4,
            ..SingleDeepParams::default()
        };
        deep.vel_matrix[3] = VelModSlot {
            amount: -64,
            curve: 2,
            dest: 19,
        };
        deep.ctrl_matrix[2] = CtrlModSlot {
            source: 128, // AFTER
            amount: 96,
            curve: 3,
            dest: 25,
        };

        let routing = [[1, 3, 5, 5], [2, 0, 7, 6], [0, 0, 0, 0], [4, 8, 6, 8]];
        let words = pack_single_words(
            &init_patch::single(),
            &PARAM_DEFAULTS,
            &[80, 40, 0, 100, 12],
            true,
            false,
            false,
            true,
            true,
            true,
            true,
            false,
            3,
            0,
            [true, false, true, false],
            true,
            4,
            1,
            true,
            false,
            true,
            5,
            routing,
            &deep,
            "Acid Morph01",
        );

        let decoded = SingleDeepParams::from_words(&words);
        assert_eq!(decoded, deep);
        assert_eq!(decode_ascii_name(&words[0x3A..0x40]), "Acid Morph01");
        assert_eq!((words[0x00] >> 8) as u8, 3);
        assert_eq!((words[0x01] >> 8) as u8, 0);
        assert_eq!((words[0x02] >> 8) as u8, 5);
        // Verify VCO 2 hard sync bit (`0x45<6>` -> `words[0x21]` hi bit 6)
        assert_ne!(words[0x21] & 0x4000, 0);
        // Envelope 1 inverted (`0x45<7>`) and White noise (`0x4A<7>` = 0)
        assert_ne!(words[0x21] & 0x8000, 0);
        // VCO 1 Restart (`0x46<7>`)
        assert_ne!(words[0x22] & 0x0080, 0);
        assert_eq!(words[0x24] & 0x0080, 0);
        // Verify Pole 1..4 LP/HP (`0x43<3:0>` = `0b0101` = 5) + 4-pole (`0x43<4>` = 0)
        assert_eq!((words[0x20] >> 8) as u8 & 0x1F, 0x05);
    }

    #[test]
    fn multi_patch_roundtrips_34_words() {
        let mut mp = MultiPatch {
            name: "Live Set 01".to_owned(),
            ..MultiPatch::default()
        };
        mp.parts[0].single_program = 19;
        mp.parts[0].midi_channel = 3;
        mp.parts[0].volume = 100;
        mp.parts[0].output = 2;
        mp.parts[0].transpose = -12;
        mp.parts[0].pan = 32;
        mp.parts[7].voice_enabled = false;
        mp.parts[7].single_program = 200;
        mp.parts[7].output = 0; // MIX

        let words = mp.to_words();
        let back = MultiPatch::from_words(0, &words);
        assert_eq!(back.name, "Live Set 01");
        assert_eq!(back.parts[0].single_program, 19);
        assert_eq!(back.parts[0].midi_channel, 3);
        assert_eq!(back.parts[0].volume, 100);
        assert_eq!(back.parts[0].output, 2);
        assert_eq!(back.parts[0].transpose, -12);
        assert_eq!(back.parts[0].pan, 32);
        assert!(!back.parts[7].voice_enabled);
        assert_eq!(back.parts[7].single_program, 200);
        assert_eq!(back.parts[7].output, 0);
    }
}
