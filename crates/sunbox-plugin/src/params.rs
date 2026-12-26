//! DAW-automatable parameters and `#[persist]` project state for Sunbox.
//!
//! Except for the saturator's, every exposed parameter maps 1:1 to a verified synth OS v2.02 MIDI CC,
//! so host automation and UI edits always travel through the running PIC17C44 firmware's real
//! MIDI USART RX handler (`0x5D07..=0x5D86`) and update the emulated hardware CV muxes and DSP.

use std::sync::{Arc, Mutex};

use nih_plug::prelude::*;
use nih_plug_egui::EguiState;
use serde::{Deserialize, Serialize};

use crate::banks;
use crate::init_patch;
use crate::patch_model::{Arpeggiator, MultiPatch, SingleDeepParams, pack_single_words};
use crate::saturation::SaturationParams;
use crate::scale;

/// Complete DAW-persisted patch state (`#[persist = "patch"]`) so DAW project save/reload
/// preserves active program index, name, discrete voice switches, deep Single parameters,
/// Multi mode/8-part setup, and every edited parameter.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
#[allow(clippy::struct_excessive_bools)]
pub struct PersistedPatch {
    /// The bank of the library that is in the synth's memory.
    pub bank: Option<banks::Id>,
    /// Active Single program index (`0..=255`).
    pub program: u8,
    /// Human-readable 12-char patch name.
    pub name: String,
    /// Full 64-word Single patch buffer (`0x8300..0x831F`, `0x8400..0x841F`). Empty in a new
    /// patch made before an OS was known; see [`Self::adopt_init_patch`].
    pub words: Vec<u16>,
    /// Discrete voice switches sent via CC 88.
    pub vco1_saw: bool,
    pub vco1_pulse: bool,
    pub vco2_saw: bool,
    pub vco2_pulse: bool,
    pub vco2_sync: bool,
    /// Envelope 1 Polarity button (`0x45<7>`).
    pub env1_invert: bool,
    /// VCO 1 Restart button (`0x46<7>`).
    pub vco1_restart: bool,
    /// Noise Colour button (`0x4A<7>`): pink (`true`) or white.
    pub noise_pink: bool,
    /// Below [`SWITCH_REV`] in states saved before some of these switches existed; see [`Self::upgrade`].
    #[serde(default)]
    pub switch_rev: u8,
    pub vco1_octave: u8,
    pub vco2_octave: u8,
    pub pole_lp: [bool; 4],
    pub filter_4pole: bool,
    pub lfo1_wave: u8,
    pub lfo2_wave: u8,
    pub lfo1_sync: bool,
    pub lfo2_sync: bool,
    pub glide_on: bool,
    pub rco_bank: u8,
    /// Active routing element configs `[src1, src2, mod, dest]` (`0..=8`).
    pub routing_slots: [[u8; 4]; 4],
    /// Deep (non-CC & extended) Single parameters packed into the 64-word patch buffer.
    pub deep: SingleDeepParams,
    /// Single (`false`) vs 8-Part Multi (`true`) mode.
    pub multi_mode: bool,
    /// Active 8-Part Multi preset (`0..=127`).
    pub multi: MultiPatch,
}

impl Default for PersistedPatch {
    fn default() -> Self {
        Self {
            bank: None,
            program: 0,
            name: "Init Single".to_owned(),
            words: if init_patch::is_known() {
                init_patch::single().to_vec()
            } else {
                Vec::new()
            },
            vco1_saw: true,
            vco1_pulse: false,
            vco2_saw: true,
            vco2_pulse: false,
            vco2_sync: false,
            env1_invert: false,
            vco1_restart: false,
            noise_pink: true,
            switch_rev: SWITCH_REV,
            vco1_octave: 1,
            vco2_octave: 1,
            pole_lp: [true; 4],
            filter_4pole: true,
            lfo1_wave: 0,
            lfo2_wave: 0,
            lfo1_sync: false,
            lfo2_sync: false,
            glide_on: false,
            rco_bank: 0,
            routing_slots: [[0; 4]; 4],
            deep: SingleDeepParams::default(),
            multi_mode: false,
            multi: MultiPatch::default(),
        }
    }
}

/// Words holding the 10 voice latch bytes (`0x42..=0x4B`).
const LATCH_FIRST: usize = 0x20;
const LATCH_LAST: usize = 0x24;
/// Latch bits that no editor control represents, per word from [`LATCH_FIRST`].
const LATCH_UNMODELED_BITS: [u16; 5] = [0xE000, 0x00C0, 0x0040, 0x0000, 0x0070];

/// Current [`PersistedPatch::switch_rev`].
const SWITCH_REV: u8 = 3;

impl PersistedPatch {
    /// Starts a patch that was made without an OS from the OS's own initial patches, once there
    /// is one. Returns whether it did.
    pub fn adopt_init_patch(&mut self) -> bool {
        let adopt = self.words.is_empty() && init_patch::is_known();
        if adopt {
            *self = Self::default();
        }
        adopt
    }

    /// Fills in the switches that older saved states lack from the patch words they contain.
    pub fn upgrade(&mut self) {
        if self.switch_rev >= SWITCH_REV {
            return;
        }
        let mut stored = Self::default();
        stored.unpack_from_words(&self.words_array());
        self.deep.rco1_loop_range = stored.deep.rco1_loop_range;
        self.deep.rco2_loop_range = stored.deep.rco2_loop_range;
        if self.switch_rev < 2 {
            self.vco1_restart = stored.vco1_restart;
        }
        if self.switch_rev == 0 {
            self.env1_invert = stored.env1_invert;
            self.noise_pink = stored.noise_pink;
        }
        if self.vco1_saw == self.vco1_pulse {
            // Older versions offered both waveforms at once; the hardware has one or the other.
            self.vco1_saw = stored.vco1_saw;
            self.vco1_pulse = stored.vco1_pulse;
        }
        self.switch_rev = SWITCH_REV;
    }

    #[must_use]
    pub fn words_array(&self) -> [u16; 64] {
        let mut out = init_patch::single();
        for (dst, &src) in out.iter_mut().zip(self.words.iter()) {
            *dst = src;
        }
        out
    }

    /// Re-packs `self.words` from all current CC values, discrete switches, routing slots,
    /// deep parameters, and 12-char name, returning the exact 64-word hardware Single Patch.
    ///
    /// The editor models most values with 7 bits while patches hold 8 to 16, so everything that
    /// was not edited since `self.words` was loaded keeps its original bits.
    pub fn pack_words(&mut self, cc: &[i32; NUM_CC_PARAMS], extra_cc: &[i32; 5]) -> [u16; 64] {
        let base = self.words_array();
        let mut packed = self.encode_fields(&base, cc, extra_cc);

        let mut unedited = Self::default();
        unedited.unpack_from_words(&base);
        let (base_cc, base_extra) = crate::engine::extract_ccs_from_words(&base);
        let renamed = self.name != unedited.name;
        let unedited = unedited.encode_fields(&base, &base_cc, &base_extra);

        for (i, word) in packed.iter_mut().enumerate() {
            match i {
                LATCH_FIRST..=LATCH_LAST => {}
                // The name is kept or replaced as a whole: a blank one shows as another name,
                // whose letters are not in `base`.
                0x3A..=0x3F => {
                    if !renamed {
                        *word = base[i];
                    }
                }
                // 16-bit LFO speeds
                0x2B | 0x2C => {
                    if *word == unedited[i] {
                        *word = base[i];
                    }
                }
                _ => {
                    for mask in [0x00FF, 0xFF00] {
                        if (*word ^ unedited[i]) & mask == 0 {
                            *word = (*word & !mask) | (base[i] & mask);
                        }
                    }
                }
            }
        }
        // Routing fields span the latch bytes, so these words are kept or replaced together.
        let latches = LATCH_FIRST..=LATCH_LAST;
        if packed[latches.clone()] == unedited[latches.clone()] {
            packed[latches.clone()].copy_from_slice(&base[latches]);
        } else {
            for (i, unmodeled) in latches.zip(LATCH_UNMODELED_BITS) {
                packed[i] = (packed[i] & !unmodeled) | (base[i] & unmodeled);
            }
        }

        if !self.words.is_empty() || init_patch::is_known() {
            self.words = packed.to_vec();
        }
        packed
    }

    fn encode_fields(
        &self,
        base: &[u16; 64],
        cc: &[i32; NUM_CC_PARAMS],
        extra_cc: &[i32; 5],
    ) -> [u16; 64] {
        pack_single_words(
            base,
            cc,
            extra_cc,
            self.vco1_saw,
            self.vco1_pulse,
            self.vco2_saw,
            self.vco2_pulse,
            self.vco2_sync,
            self.env1_invert,
            self.vco1_restart,
            self.noise_pink,
            self.vco1_octave,
            self.vco2_octave,
            self.pole_lp,
            self.filter_4pole,
            self.lfo1_wave,
            self.lfo2_wave,
            self.lfo1_sync,
            self.lfo2_sync,
            self.glide_on,
            self.rco_bank,
            self.routing_slots,
            &self.deep,
            &self.name,
        )
    }

    /// Populates discrete switches, routing slots, deep parameters, and name from a 64-word
    /// hardware Single Patch (`0x8300..0x841F`).
    #[allow(clippy::cast_possible_truncation)]
    pub fn unpack_from_words(&mut self, words: &[u16; 64]) {
        self.words = words.to_vec();
        self.deep = SingleDeepParams::from_words(words);
        self.vco1_octave = ((words[0x00] >> 8) as u8).min(4);
        self.vco2_octave = ((words[0x01] >> 8) as u8).min(4);
        self.rco_bank = ((words[0x02] >> 8) as u8) & 7;

        let l = [
            (words[0x20] & 0xFF) as u8,
            (words[0x20] >> 8) as u8,
            (words[0x21] & 0xFF) as u8,
            (words[0x21] >> 8) as u8,
            (words[0x22] & 0xFF) as u8,
            (words[0x22] >> 8) as u8,
            (words[0x23] & 0xFF) as u8,
            (words[0x23] >> 8) as u8,
            (words[0x24] & 0xFF) as u8,
            (words[0x24] >> 8) as u8,
        ];
        // Verified against `SUNOS_202.MID` (`0x65C0..0x666D`, `0x4A8F..0x4C33`, `Init Single`):
        // - l[0]<6>: VCO 1 Pulse (0=Saw, 1=Pulse); l[3]<7>: Envelope 1 Inverted
        // - l[0]<7>: VCO 2 Pulse (0=Saw, 1=Pulse); l[3]<6>: VCO 2 Hard Sync
        // - l[1]<4>: Filter 2-Pole (0=4-Pole, 1=2-Pole); l[8]<7>: Noise Colour (0=White, 1=Pink)
        self.vco1_saw = (l[0] & 0x40) == 0;
        self.vco1_pulse = (l[0] & 0x40) != 0;
        self.env1_invert = (l[3] & 0x80) != 0;
        self.vco1_restart = (l[4] & 0x80) != 0;
        self.noise_pink = (l[8] & 0x80) != 0;
        self.switch_rev = SWITCH_REV;
        self.vco2_saw = (l[0] & 0x80) == 0;
        self.vco2_pulse = (l[0] & 0x80) != 0;
        self.vco2_sync = (l[3] & 0x40) != 0;
        self.pole_lp = [
            (l[1] & 0x01) != 0,
            (l[1] & 0x02) != 0,
            (l[1] & 0x04) != 0,
            (l[1] & 0x08) != 0,
        ];
        self.filter_4pole = (l[1] & 0x10) == 0;

        // Decode 4 Routing Elements from latches 0x42..0x4B
        let dec = |val: u8, off: bool| -> u8 { if off { 0 } else { (val & 7) + 1 } };
        let r_off = [
            (l[8] & 0x01) != 0,
            (l[8] & 0x02) != 0,
            (l[8] & 0x04) != 0,
            (l[8] & 0x08) != 0,
        ];
        let mods = [
            l[5] & 7,
            ((l[5] >> 6) & 3) | ((l[6] & 1) << 2),
            (l[6] >> 4) & 7,
            (l[7] >> 2) & 7,
        ];
        let dests = [
            (!l[5] >> 3) & 7,
            (!l[6] >> 1) & 7,
            ((!l[6] >> 7) & 1) | (((!l[7]) & 3) << 1),
            (!l[7] >> 5) & 7,
        ];
        let srcs = [
            (
                l[0] & 7,
                (l[0] >> 3) & 7,
                (l[9] & 0x01) != 0,
                (l[9] & 0x02) != 0,
            ),
            (
                l[2] & 7,
                (l[2] >> 3) & 7,
                (l[9] & 0x04) != 0,
                (l[9] & 0x08) != 0,
            ),
            (
                l[3] & 7,
                (l[3] >> 3) & 7,
                (l[9] & 0x10) != 0,
                (l[9] & 0x20) != 0,
            ),
            (
                l[4] & 7,
                (l[4] >> 3) & 7,
                (l[9] & 0x40) != 0,
                (l[9] & 0x80) != 0,
            ),
        ];
        for i in 0..4 {
            let (s1, s2, s1o, s2o) = srcs[i];
            self.routing_slots[i] = [
                dec(s1, s1o),
                dec(s2, s2o),
                dec(mods[i], r_off[i]),
                dec(dests[i], r_off[i]),
            ];
        }

        self.glide_on = (words[0x25] & 0x8000) != 0;
        let lfo1_m = (words[0x29] & 0xFF) as u8;
        let lfo2_m = (words[0x29] >> 8) as u8;
        self.lfo1_wave = (lfo1_m & 7).min(4);
        self.lfo1_sync = (lfo1_m & 8) != 0;
        self.lfo2_wave = (lfo2_m & 7).min(4);
        self.lfo2_sync = (lfo2_m & 8) != 0;

        let decoded_name = crate::patch_model::decode_ascii_name(&words[0x3A..0x40]);
        self.name = if decoded_name.is_empty() {
            "Init Single".to_owned()
        } else {
            decoded_name
        };
    }
}

/// Number of CC-mapped DAW-automatable parameters synced every audio block.
pub const NUM_CC_PARAMS: usize = 36;

/// Master encoder index (`0..8`) mapped to `HOME` encoders `E1..E8`.
pub const HOME_ENCODERS: [(&str, &str, usize); 8] = [
    ("E1", "CUTOFF", 0),
    ("E2", "RESO", 1),
    ("E3", "MORPH", 2),
    ("E4", "ENV AMT", 3),
    ("E5", "ATTACK", 4),
    ("E6", "DECAY", 5),
    ("E7", "RELEASE", 6),
    ("E8", "VOLUME", 7),
];

/// Verified Sunbox MIDI CC number for each parameter slot `0..NUM_CC_PARAMS`.
pub const PARAM_CC: [u8; NUM_CC_PARAMS] = [
    14,  // 0: E1 Filter Cutoff (CUTOF)
    15,  // 1: E2 Filter Resonance (RESON)
    61,  // 2: E3 Filter Morph A<->B
    52,  // 3: E4 Filter Env 1 Amount (FEAMT)
    44,  // 4: E5 Env 1 Attack (E1ATT)
    45,  // 5: E6 Env 1 Decay (E1DEC)
    51,  // 6: E7 Env 2 Release (E2REL)
    7,   // 7: E8 Master Volume
    21,  // 8: VCO 1 Level
    22,  // 9: VCO 2 Level
    23,  // 10: RCO 1 Level
    24,  // 11: RCO 2 Level
    20,  // 12: Noise Level
    13,  // 13: External Input Level
    26,  // 14: VCO 1 Pulse Width
    25,  // 15: VCO 2 Pulse Width
    27,  // 16: VCO 2 Tune (Semitones)
    28,  // 17: VCO 2 Detune (Cents)
    5,   // 18: Glide Intensity
    102, // 19: RCO 1 Wave Number
    103, // 20: RCO 2 Wave Number
    55,  // 21: Filter Pole 1 Cutoff
    56,  // 22: Filter Pole 2 Cutoff
    57,  // 23: Filter Pole 3 Cutoff
    58,  // 24: Filter Pole 4 Cutoff
    53,  // 25: Filter Keyboard Track
    46,  // 26: Env 1 Sustain
    47,  // 27: Env 1 Release
    48,  // 28: Env 2 Attack
    49,  // 29: Env 2 Decay
    50,  // 30: Env 2 Sustain
    54,  // 31: VCA Env 2 Amount
    29,  // 32: LFO 1 Speed
    59,  // 33: LFO 1 Delay
    30,  // 34: LFO 2 Speed
    60,  // 35: LFO 2 Delay
];

/// MIDI CC numbers of the 5 extra routing & pan parameters (`extra_cc_params`).
pub const EXTRA_PARAM_CC: [u8; 5] = [40, 41, 42, 43, 10];

/// Default (`Init Single`) 7-bit MIDI CC values, the knobs' positions in a new patch.
pub const PARAM_DEFAULTS: [i32; NUM_CC_PARAMS] = [
    72,  // 0: Cutoff (0x90 >> 1)
    0,   // 1: Resonance
    0,   // 2: Morph
    40,  // 3: Filter Env 1 Amt (0x50 >> 1)
    0,   // 4: Env 1 Attack
    64,  // 5: Env 1 Decay (0x80 >> 1)
    0,   // 6: Env 2 Release
    127, // 7: Master Volume
    127, // 8: VCO 1 Level
    127, // 9: VCO 2 Level
    127, // 10: RCO 1 Level
    127, // 11: RCO 2 Level
    0,   // 12: Noise Level
    0,   // 13: Ext In Level
    58,  // 14: VCO 1 PW (0x74 >> 1)
    58,  // 15: VCO 2 PW (0x74 >> 1)
    0,   // 16: VCO 2 Tune
    0,   // 17: VCO 2 Detune
    0,   // 18: Glide Intensity
    2,   // 19: RCO 1 Wave
    2,   // 20: RCO 2 Wave
    0,   // 21: Pole 1
    0,   // 22: Pole 2
    0,   // 23: Pole 3
    0,   // 24: Pole 4
    64,  // 25: Key Track
    64,  // 26: Env 1 Sustain
    0,   // 27: Env 1 Release
    0,   // 28: Env 2 Attack
    127, // 29: Env 2 Decay
    127, // 30: Env 2 Sustain
    127, // 31: VCA Env 2 Amt
    32,  // 32: LFO 1 Speed
    0,   // 33: LFO 1 Delay
    32,  // 34: LFO 2 Speed
    0,   // 35: LFO 2 Delay
];

#[derive(Params)]
pub struct SunboxParams {
    /// Persisted editor window size (defaults to `800 × 600` = `0.625×` of `1280 × 960`).
    #[persist = "editor-state"]
    pub editor_state: Arc<EguiState>,

    /// Persisted full patch buffer & discrete switches saved with the DAW project.
    #[persist = "patch"]
    pub persisted_patch: Mutex<PersistedPatch>,
    #[persist = "arpeggiator"]
    pub arpeggiator: Mutex<Arpeggiator>,

    // --- HOME Master Performance Encoders E1..E8 ---
    #[id = "cutoff"]
    pub cutoff: IntParam,
    #[id = "resonance"]
    pub resonance: IntParam,
    #[id = "morph"]
    pub morph: IntParam,
    #[id = "filter_env_amt"]
    pub filter_env_amt: IntParam,
    #[id = "env1_attack"]
    pub env1_attack: IntParam,
    #[id = "env1_decay"]
    pub env1_decay: IntParam,
    #[id = "env2_release"]
    pub env2_release: IntParam,
    #[id = "master_vol"]
    pub master_vol: IntParam,

    // --- VCO / Mixer ---
    #[id = "vco1_level"]
    pub vco1_level: IntParam,
    #[id = "vco2_level"]
    pub vco2_level: IntParam,
    #[id = "rco1_level"]
    pub rco1_level: IntParam,
    #[id = "rco2_level"]
    pub rco2_level: IntParam,
    #[id = "noise_level"]
    pub noise_level: IntParam,
    #[id = "ext_in_level"]
    pub ext_in_level: IntParam,
    #[id = "vco1_pw"]
    pub vco1_pw: IntParam,
    #[id = "vco2_pw"]
    pub vco2_pw: IntParam,
    #[id = "vco2_tune"]
    pub vco2_tune: IntParam,
    #[id = "vco2_detune"]
    pub vco2_detune: IntParam,
    #[id = "glide_intensity"]
    pub glide_intensity: IntParam,

    // --- RCO ---
    #[id = "rco1_wave"]
    pub rco1_wave: IntParam,
    #[id = "rco2_wave"]
    pub rco2_wave: IntParam,

    // --- Filter Poles & Keytrack ---
    #[id = "pole1"]
    pub pole1: IntParam,
    #[id = "pole2"]
    pub pole2: IntParam,
    #[id = "pole3"]
    pub pole3: IntParam,
    #[id = "pole4"]
    pub pole4: IntParam,
    #[id = "filter_keytrack"]
    pub filter_keytrack: IntParam,

    // --- Envelopes & LFOs ---
    #[id = "env1_sustain"]
    pub env1_sustain: IntParam,
    #[id = "env1_release"]
    pub env1_release: IntParam,
    #[id = "env2_attack"]
    pub env2_attack: IntParam,
    #[id = "env2_decay"]
    pub env2_decay: IntParam,
    #[id = "env2_sustain"]
    pub env2_sustain: IntParam,
    #[id = "vca_env_amt"]
    pub vca_env_amt: IntParam,
    #[id = "lfo1_speed"]
    pub lfo1_speed: IntParam,
    // The two `lfo*_depth` ids predate the discovery that these knobs set a delay; changing them
    // would drop the values from saved projects.
    #[id = "lfo1_depth"]
    pub lfo1_delay: IntParam,
    #[id = "lfo2_speed"]
    pub lfo2_speed: IntParam,
    #[id = "lfo2_depth"]
    pub lfo2_delay: IntParam,

    // --- Routing Element Amounts (CC 40..43) & Pan LFO (CC 10) ---
    #[id = "r1_amt"]
    pub r1_amt: IntParam,
    #[id = "r2_amt"]
    pub r2_amt: IntParam,
    #[id = "r3_amt"]
    pub r3_amt: IntParam,
    #[id = "r4_amt"]
    pub r4_amt: IntParam,
    #[id = "pan_lfo_rate"]
    pub pan_lfo_rate: IntParam,

    /// Behind the synth, so no MIDI and no preset reaches it.
    #[nested(group = "Saturation")]
    pub saturation: SaturationParams,
}

fn cc_param(name: &str, default: i32) -> IntParam {
    IntParam::new(name, default, IntRange::Linear { min: 0, max: 127 })
}

impl Default for SunboxParams {
    fn default() -> Self {
        let (w, h) = scale::size_for(scale::DEFAULT_SCALE);
        Self {
            editor_state: EguiState::from_size(w, h),
            persisted_patch: Mutex::new(PersistedPatch::default()),
            arpeggiator: Mutex::new(Arpeggiator::default()),

            cutoff: cc_param("Filter Cutoff", PARAM_DEFAULTS[0]),
            resonance: cc_param("Filter Resonance", PARAM_DEFAULTS[1]),
            morph: cc_param("Filter Morph", PARAM_DEFAULTS[2]),
            filter_env_amt: cc_param("Filter Env 1 Amt", PARAM_DEFAULTS[3]),
            env1_attack: cc_param("Env 1 Attack", PARAM_DEFAULTS[4]),
            env1_decay: cc_param("Env 1 Decay", PARAM_DEFAULTS[5]),
            env2_release: cc_param("Env 2 Release", PARAM_DEFAULTS[6]),
            master_vol: cc_param("Master Volume", PARAM_DEFAULTS[7]),

            vco1_level: cc_param("VCO 1 Level", PARAM_DEFAULTS[8]),
            vco2_level: cc_param("VCO 2 Level", PARAM_DEFAULTS[9]),
            rco1_level: cc_param("RCO 1 Level", PARAM_DEFAULTS[10]),
            rco2_level: cc_param("RCO 2 Level", PARAM_DEFAULTS[11]),
            noise_level: cc_param("Noise Level", PARAM_DEFAULTS[12]),
            ext_in_level: cc_param("Ext In Level", PARAM_DEFAULTS[13]),
            vco1_pw: cc_param("VCO 1 Pulse Width", PARAM_DEFAULTS[14]),
            vco2_pw: cc_param("VCO 2 Pulse Width", PARAM_DEFAULTS[15]),
            vco2_tune: cc_param("VCO 2 Tune", PARAM_DEFAULTS[16]),
            vco2_detune: cc_param("VCO 2 Detune", PARAM_DEFAULTS[17]),
            glide_intensity: cc_param("Glide Intensity", PARAM_DEFAULTS[18]),

            rco1_wave: cc_param("RCO 1 Wave", PARAM_DEFAULTS[19]),
            rco2_wave: cc_param("RCO 2 Wave", PARAM_DEFAULTS[20]),

            pole1: cc_param("Filter Pole 1", PARAM_DEFAULTS[21]),
            pole2: cc_param("Filter Pole 2", PARAM_DEFAULTS[22]),
            pole3: cc_param("Filter Pole 3", PARAM_DEFAULTS[23]),
            pole4: cc_param("Filter Pole 4", PARAM_DEFAULTS[24]),
            filter_keytrack: cc_param("Filter Key Track", PARAM_DEFAULTS[25]),

            env1_sustain: cc_param("Env 1 Sustain", PARAM_DEFAULTS[26]),
            env1_release: cc_param("Env 1 Release", PARAM_DEFAULTS[27]),
            env2_attack: cc_param("Env 2 Attack", PARAM_DEFAULTS[28]),
            env2_decay: cc_param("Env 2 Decay", PARAM_DEFAULTS[29]),
            env2_sustain: cc_param("Env 2 Sustain", PARAM_DEFAULTS[30]),
            vca_env_amt: cc_param("VCA Env 2 Amt", PARAM_DEFAULTS[31]),
            lfo1_speed: cc_param("LFO 1 Speed", PARAM_DEFAULTS[32]),
            lfo1_delay: cc_param("LFO 1 Delay", PARAM_DEFAULTS[33]),
            lfo2_speed: cc_param("LFO 2 Speed", PARAM_DEFAULTS[34]),
            lfo2_delay: cc_param("LFO 2 Delay", PARAM_DEFAULTS[35]),

            r1_amt: cc_param("Routing 1 Amount", 0),
            r2_amt: cc_param("Routing 2 Amount", 0),
            r3_amt: cc_param("Routing 3 Amount", 0),
            r4_amt: cc_param("Routing 4 Amount", 0),
            pan_lfo_rate: cc_param("Pan LFO Rate", 0),

            saturation: SaturationParams::default(),
        }
    }
}

impl SunboxParams {
    /// Returns a reference to the `IntParam` for indexed CC slot `0..NUM_CC_PARAMS`.
    #[must_use]
    pub fn cc_slot(&self, index: usize) -> &IntParam {
        match index {
            0 => &self.cutoff,
            1 => &self.resonance,
            2 => &self.morph,
            3 => &self.filter_env_amt,
            4 => &self.env1_attack,
            5 => &self.env1_decay,
            6 => &self.env2_release,
            7 => &self.master_vol,
            8 => &self.vco1_level,
            9 => &self.vco2_level,
            10 => &self.rco1_level,
            11 => &self.rco2_level,
            12 => &self.noise_level,
            13 => &self.ext_in_level,
            14 => &self.vco1_pw,
            15 => &self.vco2_pw,
            16 => &self.vco2_tune,
            17 => &self.vco2_detune,
            18 => &self.glide_intensity,
            19 => &self.rco1_wave,
            20 => &self.rco2_wave,
            21 => &self.pole1,
            22 => &self.pole2,
            23 => &self.pole3,
            24 => &self.pole4,
            25 => &self.filter_keytrack,
            26 => &self.env1_sustain,
            27 => &self.env1_release,
            28 => &self.env2_attack,
            29 => &self.env2_decay,
            30 => &self.env2_sustain,
            31 => &self.vca_env_amt,
            32 => &self.lfo1_speed,
            33 => &self.lfo1_delay,
            34 => &self.lfo2_speed,
            _ => &self.lfo2_delay,
        }
    }

    /// Snapshots all 36 primary CC parameter values into a plain array (allocation-free).
    #[must_use]
    pub fn snapshot_cc_values(&self) -> [i32; NUM_CC_PARAMS] {
        let mut out = [0i32; NUM_CC_PARAMS];
        for (i, slot) in out.iter_mut().enumerate() {
            *slot = self.cc_slot(i).value();
        }
        out
    }

    /// Extra 5 CC-mapped routing & pan params `(cc, &IntParam)`.
    #[must_use]
    pub fn extra_cc_params(&self) -> [(u8, &IntParam); 5] {
        [
            (EXTRA_PARAM_CC[0], &self.r1_amt),
            (EXTRA_PARAM_CC[1], &self.r2_amt),
            (EXTRA_PARAM_CC[2], &self.r3_amt),
            (EXTRA_PARAM_CC[3], &self.r4_amt),
            (EXTRA_PARAM_CC[4], &self.pan_lfo_rate),
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::engine::extract_ccs_from_words;
    use crate::os_files::decode_preset_file;

    #[test]
    fn the_saturator_has_parameters_of_its_own() {
        let params = SunboxParams::default();
        let ids: Vec<String> = params.param_map().into_iter().map(|(id, ..)| id).collect();
        let unique: std::collections::HashSet<_> = ids.iter().collect();
        assert_eq!(unique.len(), ids.len());
        let saturator: Vec<_> = ids.iter().filter(|id| id.starts_with("sat_")).collect();
        assert_eq!(saturator.len(), 3 + 2 * 7);
        // Projects and automation refer to these.
        for id in [
            "sat_on",
            "sat_mid_side",
            "sat_knee",
            "sat_drive",
            "sat_side_output",
        ] {
            assert!(
                ids.iter().any(|other| other == id),
                "{id} is missing: {saturator:?}"
            );
        }
        assert_eq!(ids.len(), NUM_CC_PARAMS + 5 + saturator.len());
    }

    fn repack(
        words: &[u16; 64],
        edit: impl FnOnce(&mut PersistedPatch, &mut [i32; NUM_CC_PARAMS]),
    ) -> [u16; 64] {
        let mut patch = PersistedPatch::default();
        patch.unpack_from_words(words);
        let (mut cc, extra) = extract_ccs_from_words(words);
        edit(&mut patch, &mut cc);
        patch.pack_words(&cc, &extra)
    }

    #[test]
    fn a_patch_without_a_name_can_be_given_any() {
        let mut nameless = init_patch::single();
        nameless[0x3A..].fill(0);
        let (cc, extra) = crate::engine::extract_ccs_from_words(&nameless);
        let mut patch = PersistedPatch::default();
        patch.unpack_from_words(&nameless);
        assert_eq!(patch.pack_words(&cc, &extra), nameless, "unedited");
        // Shares letters with the name shown for it.
        "Another".clone_into(&mut patch.name);
        let words = patch.pack_words(&cc, &extra);
        assert_eq!(
            crate::patch_model::decode_ascii_name(&words[0x3A..]),
            "Another"
        );
    }

    #[test]
    #[allow(clippy::cast_possible_truncation)]
    fn repacking_an_unedited_patch_keeps_every_bit() {
        for seed in 0..500u16 {
            let words: [u16; 64] = std::array::from_fn(|i| {
                (seed ^ (i as u16) << 7).wrapping_mul(0x9E37).rotate_left(5)
            });
            assert_eq!(repack(&words, |_, _| {}), words, "seed {seed}");
        }
    }

    #[test]
    fn envelope_polarity_and_noise_colour_edit_only_their_own_bits() {
        let words = init_patch::single();
        let inverted = repack(&words, |p, _| p.env1_invert = true);
        assert_eq!(inverted[0x21] ^ words[0x21], 0x8000);
        let restart = repack(&words, |p, _| p.vco1_restart = true);
        // The high byte holds an unused routing's destination, which the encoder normalises.
        assert_eq!((restart[0x22] ^ words[0x22]) & 0x00FF, 0x0080);
        let white = repack(&words, |p, _| p.noise_pink = false);
        assert_eq!(white[0x24] ^ words[0x24], 0x0080);
    }

    #[test]
    fn states_saved_before_the_new_switches_take_them_from_their_words() {
        let mut words = init_patch::single();
        words[0x21] |= 0x8000;
        words[0x22] |= 0x0080;
        words[0x24] &= !0x0080;
        words[0x27] = 0x3F05;
        let mut old = PersistedPatch::default();
        old.unpack_from_words(&words);
        old.vco1_pulse = true; // the former "saw + pulse" setting
        let mut json = serde_json::to_value(&old).unwrap();
        for key in ["env1_invert", "vco1_restart", "noise_pink", "switch_rev"] {
            json.as_object_mut().unwrap().remove(key);
        }
        // Older versions kept only whether the RCO loop range was zero, as "reverse".
        let deep = json["deep"].as_object_mut().unwrap();
        deep.remove("rco1_loop_range");
        deep.insert("rco1_reverse".to_owned(), true.into());
        let mut loaded: PersistedPatch = serde_json::from_value(json).unwrap();
        loaded.upgrade();
        assert!(loaded.env1_invert && loaded.vco1_restart && !loaded.noise_pink);
        assert!(loaded.vco1_saw && !loaded.vco1_pulse);
        assert_eq!(loaded.deep.rco1_loop_range, 0x3F);
    }

    #[test]
    fn a_patch_made_without_an_os_takes_the_initial_patch_of_the_first_one() {
        let mut patch = PersistedPatch {
            words: Vec::new(),
            deep: SingleDeepParams::from_words(&[0; 64]),
            ..PersistedPatch::default()
        };
        patch.pack_words(&PARAM_DEFAULTS, &[0; 5]);
        if init_patch::is_known() {
            let mut fresh = PersistedPatch {
                words: Vec::new(),
                ..PersistedPatch::default()
            };
            assert!(fresh.adopt_init_patch());
            assert_eq!(fresh, PersistedPatch::default());
            assert!(!fresh.adopt_init_patch(), "only once");
        } else {
            assert!(patch.words.is_empty(), "still waiting for an OS");
            assert!(!patch.adopt_init_patch());
        }
    }

    #[test]
    fn a_new_patch_is_the_initial_patch_of_the_os() {
        if !init_patch::is_known() {
            eprintln!("skipping: no local SUNOS_202.MID");
            return;
        }
        // What the plugin assumes before an OS is known has to agree with the OS.
        let words = init_patch::single();
        let mut unpacked = PersistedPatch::default();
        unpacked.unpack_from_words(&words);
        assert_eq!(unpacked, PersistedPatch::default());
        let (cc, extra) = crate::engine::extract_ccs_from_words(&words);
        assert_eq!(repack(&words, |_, _| {}), words);
        let differing: Vec<_> = (0..NUM_CC_PARAMS)
            .filter(|&i| cc[i] != PARAM_DEFAULTS[i])
            .collect();
        // The two LFO speed knobs start a little faster than the OS's patch.
        assert_eq!((differing, extra), (vec![32, 34], [0; 5]));
        let multi = init_patch::multi();
        assert_eq!(MultiPatch::from_words(0, &multi).to_words(), multi);
    }

    #[test]
    fn repacking_changes_only_the_edited_values() {
        let mut words = [0xFFFF; 64];
        words[0x20..0x25].copy_from_slice(&[0x2F00, 0x40C7, 0x0000, 0x0000, 0xFF7F]);
        let cutoff = repack(&words, |_, cc| cc[0] = 10);
        let mut expected = words;
        expected[0x13] = 0xFF14;
        assert_eq!(cutoff, expected);

        // Routing 1 switched on with destination 0, whose bits look like the encoder's "off".
        let routed = repack(&words, |p, _| p.routing_slots[0] = [1, 0, 1, 1]);
        assert_eq!(
            routed[0x22] >> 8 & 0x38,
            0x38,
            "destination must be written"
        );
        assert_eq!(routed[0x24] & 1, 0, "routing must be on");
        assert_eq!(
            routed[0x20] & 0xE000,
            0x2000,
            "unmodeled latch bits must survive"
        );
    }

    #[test]
    fn factory_presets_survive_repacking_bit_for_bit() {
        let Ok(file) = std::fs::read("../../private-os/presets/Sun20FactPresets.mid") else {
            eprintln!("skipping: no local Sun20FactPresets.mid");
            return;
        };
        let found = decode_preset_file(&file).expect("factory presets decode");
        let [bank] = &found.banks[..] else {
            panic!("factory presets must decode as one bank");
        };
        assert_eq!((bank.singles.len(), bank.multis.len()), (256, 128));
        for (i, words) in bank.singles.iter().enumerate() {
            assert_eq!(repack(words, |_, _| {}), *words, "preset {}", i + 1);
        }
    }
}
