//! Sunbox 16-Bit External Bus, FRAM/SRAM/NVRAM, MMIO & Peripheral Bridge.
//!
//! Connects the Microchip PIC17C44 external 64K × 16-bit bus (`0x0000..=0xFFFF`) to:
//! - System FRAM (`0x0000..=0x7FFF`, OS + BIOS + tables + embedded TMS320C25 firmware)
//! - System SRAM & NVRAM (`0x8100..=0xFFFF`: calibration, live CV buffer, edit buffer,
//!   256 Single presets, 128 Multi presets, ISR save area, global settings)
//! - TMS320C25 Shared Program SRAM (`0x4000..=0x43FF` when `0x8003 == 0x05`)
//! - 8-Bank External RCO Wave Flash (`WaveFlash`, when `0x8003 & 7 == 6`)
//! - 8 Discrete Analog Voice Cards (`0x8040..=0x807F`, CB-SPMP VCO 1 & 2)
//! - Global 12-Ch Analog CV Mux (`0x8002`: Voice 0..7 Pan, Master Vol, Ext In, Contrast)
//! - Front-Panel Slave MCU (`0x8000`: `"SunSyn Panel 1.0"` boot handshake + `0x81` idle)
//! - HD44780 2×24 Character LCD (`0x8006..=0x8007`)
//! - `PORTB<3>` 1-Wire Serial Dual-LFO Co-Processor (`LfoCoProc`)

use std::collections::VecDeque;

use crate::cc0_rom::WaveFlash;
use crate::lfo::LfoCoProc;
use crate::loader::FRAM_WORDS;
use crate::tms320c25::{DSP_SRAM_WORDS, Tms320c25};
use crate::voice::{AnalogVoice, FilterBank, NUM_VOICES};

const PANEL_BANNER: &[u8; 16] = b"SunSyn Panel 1.0";

/// Emulated HD44780 2×24 character LCD state.
#[derive(Debug, Clone)]
pub struct Hd44780Lcd {
    /// Two rows × 24 columns of ASCII characters (space-initialized).
    pub chars: [u8; 48],
    ddram_addr: u8,
    prev_e: bool,
    rs: bool,
}

impl Default for Hd44780Lcd {
    fn default() -> Self {
        Self {
            chars: [b' '; 48],
            ddram_addr: 0,
            prev_e: false,
            rs: false,
        }
    }
}

impl Hd44780Lcd {
    /// Returns the two 24-character LCD lines as trimmed strings.
    #[must_use]
    pub fn lines(&self) -> [String; 2] {
        let row0: String = self.chars[0..24]
            .iter()
            .map(|&b| {
                if (0x20..=0x7E).contains(&b) {
                    b as char
                } else {
                    ' '
                }
            })
            .collect();
        let row1: String = self.chars[24..48]
            .iter()
            .map(|&b| {
                if (0x20..=0x7E).contains(&b) {
                    b as char
                } else {
                    ' '
                }
            })
            .collect();
        [row0, row1]
    }

    fn write_port(&mut self, hi_8006: u8, lo_8007: u8) {
        // Verified from PIC17C44 0x0C3B..=0x0C58:
        // - 0x8006 hi (`0x55`) bits <2:0> = LCD data bits 2..0
        // - 0x8007 lo (`0x54`) bits <4:0> = LCD data bits 7..3
        // - 0x8007 lo bit <5> = RS (0 = command, 1 = char data)
        // - 0x8007 lo bit <6> = E strobe (falling edge 1 -> 0 latches byte)
        let e = (lo_8007 & 0x40) != 0;
        let rs = (lo_8007 & 0x20) != 0;
        let data = ((lo_8007 & 0x1F) << 3) | (hi_8006 & 0x07);
        self.rs = rs;
        if self.prev_e && !e {
            self.latch(rs, data);
        }
        self.prev_e = e;
    }

    fn latch(&mut self, rs: bool, data: u8) {
        if rs {
            let pos = if self.ddram_addr < 24 {
                usize::from(self.ddram_addr)
            } else if (0x40..0x58).contains(&self.ddram_addr) {
                24 + usize::from(self.ddram_addr - 0x40)
            } else {
                48
            };
            if pos < 48 {
                self.chars[pos] = data;
            }
            self.ddram_addr = self.ddram_addr.wrapping_add(1) & 0x7F;
        } else {
            match data {
                0x01 => {
                    self.chars = [b' '; 48];
                    self.ddram_addr = 0;
                }
                0x02 => self.ddram_addr = 0,
                0x80.. => self.ddram_addr = data & 0x7F,
                _ => {}
            }
        }
    }
}

/// Front-panel slave controller (`0x8000`) state machine.
#[derive(Debug, Clone, Default)]
struct PanelSlave {
    rx_fifo: VecDeque<u8>,
    expect_idx_for_91: bool,
    pub handshake_chars_sent: u8,
}

impl PanelSlave {
    fn write_byte(&mut self, byte: u8) {
        if self.expect_idx_for_91 {
            self.expect_idx_for_91 = false;
            let idx = usize::from(byte & 0x0F);
            self.rx_fifo.push_back(0x91u8.wrapping_add(idx as u8));
            self.rx_fifo.push_back(PANEL_BANNER[idx]);
            if idx == 15 {
                self.handshake_chars_sent = 16;
            }
        } else if byte == 0x91 {
            self.expect_idx_for_91 = true;
        }
    }

    fn read_byte(&mut self) -> u8 {
        self.rx_fifo.pop_front().unwrap_or(0x81)
    }
}

/// Complete Sunbox external 16-bit bus and hardware peripherals.
#[derive(Clone)]
pub struct SunboxBus {
    /// 32K × 16-bit System FRAM (`0x0000..=0x7FFF`).
    pub fram: Box<[u16; FRAM_WORDS]>,
    /// 32K × 16-bit System SRAM & Battery-Backed NVRAM (`0x8000..=0xFFFF`).
    pub sram: Box<[u16; 0x8000]>,
    /// Emulated TI TMS320C25 RCO DSP core.
    pub dsp: Tms320c25,
    /// 8-Bank external RCO Wave Flash (CC0 1.0 default or user-loaded).
    pub wave_flash: WaveFlash,
    /// `PORTB<3>` 1-wire serial dual-LFO co-processor.
    pub lfo: LfoCoProc,
    /// 8 Discrete Analog Voice Cards (each with 2× CB-SPMP VCOs).
    pub voices: [AnalogVoice; NUM_VOICES],
    /// Solver of the voice cards' filters and VCAs.
    pub filters: FilterBank,
    /// Bitmask of voices (`bit v = 1`) that are active (gated, releasing, or routing-enabled).
    pub active_voice_mask: u8,
    /// HD44780 2×24 character LCD.
    pub lcd: Hd44780Lcd,
    /// External bus / bank select latch (`0x8003`).
    pub bank_sel: u8,
    /// System control latch (`0x8001`): `hi = 0x4E`, `lo = 0xE9`.
    pub sys_ctrl: u16,
    /// Global voice/sync control latch (`0x8004`).
    pub global_ctrl: u16,
    /// Smoothed Master Volume (`0x8002` ch 8, `0..=255`).
    pub master_vol: u8,
    /// External Input Level (`0x8002` ch 9, `0..=255`).
    pub ext_in_level: u8,
    /// Master Volume Target (`0x8002` ch 10, `0..=255`).
    pub master_vol_target: u8,
    /// LCD Contrast (`0x8002` ch 11, `0..=255`).
    pub lcd_contrast: u8,
    /// Last `0x8006` / `0x8007` writes for LCD decode.
    lcd_ctrl_latch: u8,
    lcd_data_latch: u8,
    /// Front-panel slave MCU (`0x8000`).
    panel: PanelSlave,
    /// Previous `PORTB` value (edge detection for `<3>` LFO serial and `<5>` DSP `/RESET`).
    prev_portb: u8,
    /// Previous `PORTA` value (edge detection for `<2>` DSP `INT3`).
    prev_porta: u8,
    /// Diagnostic count of external bus writes to voice cards / global mux.
    pub mmio_writes: u64,
}

impl SunboxBus {
    /// Creates a new hardware bus with CC0 1.0 Wave Flash and 8 analog voices at `sample_rate_hz`.
    #[must_use]
    pub fn new(sample_rate_hz: f64) -> Self {
        let voices = std::array::from_fn(|i| AnalogVoice::new(i, sample_rate_hz));
        Self {
            fram: crate::boxed_words(0xFFFF),
            sram: crate::boxed_words(0x0000),
            dsp: Tms320c25::new(),
            wave_flash: WaveFlash::generate_cc0(),
            lfo: LfoCoProc::new(),
            filters: FilterBank::new(&voices),
            voices,
            active_voice_mask: 0,
            lcd: Hd44780Lcd::default(),
            bank_sel: 0x07,
            sys_ctrl: 0xFF80, // bit 7 high (INT1 idle), bit 6 low (FRAM write-protected)
            global_ctrl: 0,
            master_vol: 0xFF,
            ext_in_level: 0,
            master_vol_target: 0xFF,
            lcd_contrast: 0x80,
            lcd_ctrl_latch: 0,
            lcd_data_latch: 0,
            panel: PanelSlave::default(),
            prev_portb: 0xFF,
            prev_porta: 0x00,
            mmio_writes: 0,
        }
    }

    /// Updates sample rate across all 8 analog voice cards.
    pub fn set_sample_rate(&mut self, sample_rate_hz: f64) {
        for v in &mut self.voices {
            v.set_host_sample_rate(sample_rate_hz);
        }
    }

    /// Updates master A4 reference tuning (Hz, default `440.0`) across all 8 voice cards.
    pub fn set_tuning_hz(&mut self, a4_hz: f64) {
        let scale = a4_hz.clamp(415.0, 466.0) / 440.0;
        for v in &mut self.voices {
            v.set_tuning_scale(scale);
        }
    }

    /// Allows or forbids fast modulation on all 8 voice cards.
    pub fn set_fast_modulation(&mut self, on: bool) {
        for v in &mut self.voices {
            v.set_fast_modulation(on);
        }
    }

    /// Returns whether the front-panel `"SunSyn Panel 1.0"` boot handshake completed.
    #[must_use]
    pub const fn panel_handshake_done(&self) -> bool {
        self.panel.handshake_chars_sent >= 16
    }

    /// Seeds factory-clean NVRAM (`0xFFF0..=0xFFFF` globals, `0x8100..=0x81FF` unit VCO
    /// calibration from firmware's own `0x2006..=0x200F` table, 256 Single slots from
    /// firmware's `Init Single` at `0x2D00..=0x2D3F`, and 128 Multi slots from `Init Multi`
    /// at `0x2E40..=0x2E61`).
    pub fn seed_factory_nvram(&mut self) {
        self.sram.fill(0);

        // 1. Per-Voice Calibration Table (`0x8100..=0x81FF`, 8 × 32 words).
        // Seed octave range CVs from the firmware's own nominal LUT at 0x2006..=0x200F
        // (byte-swapped to match `0x64a5..=0x64ae`: lo=MSB, hi=LSB).
        for v in 0..NUM_VOICES {
            let base = 0x0100 + v * 0x20;
            for oct in 0..5 {
                let raw_val = self.fram[0x2006 + oct * 2];
                let swapped = raw_val.swap_bytes();
                self.sram[base + oct * 2] = swapped; // VCO 1 oct `oct`
                self.sram[base + oct * 2 + 1] = swapped; // VCO 2 oct `oct`
            }
            // Slopes (+0x14, +0x15) and signed CV offsets remain 0 (exact nominal 1V/oct).
        }

        // 2. Copy firmware's `Init Single` (`0x2D00..=0x2D3F`) into all 256 Single preset slots
        // (`0x8500..=0xC4FF`, SRAM offset `0x0500..=0x44FF`), plus populate preset slots 1..3
        // with distinct templates from the firmware (`0x2D40`, `0x2D80`, `0x2DC0`)!
        for p in 0..256usize {
            let src = match p {
                1 => 0x2D40,
                2 => 0x2D80,
                3 => 0x2DC0,
                _ => 0x2D00,
            };
            let dst = 0x0500 + p * 0x40;
            self.sram[dst..dst + 0x40].copy_from_slice(&self.fram[src..src + 0x40]);
        }

        // 3. Copy firmware's `Init Multi` (`0x2E40..=0x2E61`) into all 128 Multi slots
        // (`0xC500..=0xD5FF`, SRAM offset `0x4500..=0x55FF`).
        for m in 0..128usize {
            let dst = 0x4500 + m * 0x22;
            self.sram[dst..dst + 0x22].copy_from_slice(&self.fram[0x2E40..0x2E62]);
        }

        // 4. Global System Settings (`0xFFF0..=0xFFF9`, SRAM offset `0x7FF0..=0x7FF9`).
        // Verified against `0x40D7..=0x40FD` (`Load Global NVRAM`):
        // - 0xFFF0: hi=TxCh(0), lo=RxCh(0)
        // - 0xFFF1: hi=MIDI Enable 0x5C (0xFF = all enabled: PrgCh/Pitch/After/FixCC/Vol/Porta/SysEx/LocCC), lo=0x30(0)
        // - 0xFFF2: hi=mode 0x22 (0 = Single mode), lo=ExtIn(0)
        // - 0xFFF3: hi=MasterVol 0x7F (0xFF = max), lo=Contrast 0x80 (0x80)
        // - 0xFFF4: hi=MultiPrg(0), lo=SinglePrg(0)
        // - 0xFFF5..0xFFF8: 0
        // - 0xFFF9: lo=PitchBendRange Bank1 0xCF (2 semitones)
        self.sram[0x7FF0] = 0x0000;
        self.sram[0x7FF1] = 0xFF00;
        self.sram[0x7FF2] = 0x0000;
        self.sram[0x7FF3] = 0xFF80;
        self.sram[0x7FF4] = 0x0000;
        self.sram[0x7FF5] = 0x0000;
        self.sram[0x7FF6] = 0x0000;
        self.sram[0x7FF7] = 0x0000;
        self.sram[0x7FF8] = 0x0000;
        self.sram[0x7FF9] = 0x0002;
    }

    /// Instruction fetch from PIC17C44 program bus (`0x0000..=0xFFFF`).
    #[inline(always)]
    #[must_use]
    pub fn fetch_instruction(&self, pc: u16) -> u16 {
        if (pc & 0x8000) == 0 {
            self.fram[usize::from(pc)]
        } else {
            self.sram[usize::from(pc & 0x7FFF)]
        }
    }

    /// Data read via `TABLRD` from external 16-bit bus (`0x0000..=0xFFFF`).
    /// Hot path handles FRAM and SRAM/NVRAM inline; rare MMIO/DSP/Flash paths are outlined.
    #[inline(always)]
    pub fn read_word(&mut self, addr: u16) -> u16 {
        let bank_lo = self.bank_sel & 0x07;
        if bank_lo != 0x06 {
            if addr >= 0x8008 {
                return self.sram[usize::from(addr & 0x7FFF)];
            }
            if addr < 0x8000 && self.bank_sel != 0x05 {
                return self.fram[usize::from(addr)];
            }
        }
        self.read_word_cold(addr)
    }

    #[cold]
    #[inline(never)]
    fn read_word_cold(&mut self, addr: u16) -> u16 {
        // When Wave Flash mode (`0x8003<2:0> == 6`) AND `PORTB<6> == 0` (Flash strobe active),
        // the bus addresses the external Wave Flash directly (used during JEDEC erase poll 0x0233!).
        if (self.bank_sel & 0x07) == 0x06 && (self.prev_portb & 0x40) == 0 {
            let bank = (self.bank_sel >> 3) & 7;
            return self.wave_flash.read(bank, self.flash_addr(addr));
        }
        let a = usize::from(addr);
        if a < FRAM_WORDS {
            // Bank 0x05 maps TMS320C25 shared SRAM at 0x4000..=0x43FF.
            if self.bank_sel == 0x05 && (0x4000..0x4000 + DSP_SRAM_WORDS).contains(&a) {
                return self.dsp.prog_ram[a - 0x4000];
            }
            if (self.bank_sel & 0x07) == 0x06 {
                let bank = (self.bank_sel >> 3) & 7;
                return self.wave_flash.read(bank, self.flash_addr(addr));
            }
            return self.fram[a];
        }

        match addr {
            0x8000 => u16::from(self.panel.read_byte()),
            0x8001 => self.sys_ctrl,
            0x8003 => u16::from(self.bank_sel),
            0x8004 => self.global_ctrl,
            _ => self.sram[a - FRAM_WORDS],
        }
    }

    /// Wave Flash address for PIC bus address `addr`: the chip's A13 line comes from `0x8003<6>`.
    /// The OS always sets A13 on its own pointer (`0x026F`) and picks latch `0x06` or `0x46`.
    #[inline]
    fn flash_addr(&self, addr: u16) -> u16 {
        (addr & !0x2000) | (u16::from(self.bank_sel & 0x40) << 7)
    }

    /// Data write via `TABLWT` to external 16-bit bus (`0x0000..=0xFFFF`).
    /// Hot path handles plain SRAM/NVRAM writes inline; MMIO/DSP/Flash paths are outlined.
    #[inline(always)]
    pub fn write_word(&mut self, addr: u16, word: u16) {
        if addr >= 0x8080 && (self.bank_sel & 0x07) != 0x06 {
            self.sram[usize::from(addr & 0x7FFF)] = word;
            return;
        }
        self.write_word_cold(addr, word);
    }

    #[cold]
    #[inline(never)]
    fn write_word_cold(&mut self, addr: u16, word: u16) {
        let flash_addr = self.flash_addr(addr);
        // When Wave Flash mode (`0x8003<2:0> == 6`) AND `PORTB<6> == 0` (Flash /WE active),
        // writes go directly to external Wave Flash (including sector erase 0x30 at 0x0228!).
        if (self.bank_sel & 0x07) == 0x06 && (self.prev_portb & 0x40) == 0 {
            let bank = (self.bank_sel >> 3) & 7;
            self.wave_flash.write(bank, flash_addr, word);
            return;
        }
        let a = usize::from(addr);
        if a < FRAM_WORDS {
            // Bank 0x05: TMS320C25 Shared Program SRAM (`0x4000..=0x43FF`).
            if self.bank_sel == 0x05 && (0x4000..0x4000 + DSP_SRAM_WORDS).contains(&a) {
                self.dsp.write_prog(a - 0x4000, word);
                return;
            }
            // Bank 0x06 / 0x46: External RCO Wave Flash programming.
            if (self.bank_sel & 0x07) == 0x06 {
                let bank = (self.bank_sel >> 3) & 7;
                self.wave_flash.write(bank, flash_addr, word);
                return;
            }
            // Normal FRAM write (gated by `0x8001` lo<6> `/WE` enable).
            if (self.sys_ctrl & 0x0040) != 0 {
                self.fram[a] = word;
            }
            return;
        }

        self.sram[a - FRAM_WORDS] = word;
        match addr {
            0x8000 => {
                self.panel.write_byte((word & 0xFF) as u8);
            }
            0x8001 => {
                let prev_lo = (self.sys_ctrl & 0xFF) as u8;
                let new_lo = (word & 0xFF) as u8;
                self.sys_ctrl = word;
                // Falling edge on `0x8001` lo<7> (`0xE9<7>`) triggers TMS320C25 `INT1`!
                if (prev_lo & 0x80) != 0 && (new_lo & 0x80) == 0 {
                    self.dsp.trigger_int1();
                }
            }
            0x8002 => {
                self.mmio_writes = self.mmio_writes.wrapping_add(1);
                let hi = (word >> 8) as u8;
                let lo = (word & 0xFF) as u8;
                let ch = usize::from((hi >> 3) & 7);
                let bank0_strobe = (hi & 0xC0) == 0x80; // bit7=1, bit6=0 -> ch 0..7 (Voice Pan)
                let bank1_strobe = (hi & 0xC0) == 0x40; // bit7=0, bit6=1 -> ch 8..11 (Global)
                if bank0_strobe {
                    self.voices[ch].pan_cv = lo;
                } else if bank1_strobe {
                    match ch {
                        0 => self.master_vol = lo,
                        1 => self.ext_in_level = lo,
                        2 => self.master_vol_target = lo,
                        3 => self.lcd_contrast = lo,
                        _ => {}
                    }
                }
            }
            0x8003 => {
                self.bank_sel = (word & 0xFF) as u8;
            }
            0x8004 => {
                self.global_ctrl = word;
            }
            0x8006 => {
                self.lcd_ctrl_latch = (word >> 8) as u8;
            }
            0x8007 => {
                self.lcd_data_latch = (word & 0xFF) as u8;
                self.lcd
                    .write_port(self.lcd_ctrl_latch, self.lcd_data_latch);
            }
            0x8040..=0x807F => {
                self.mmio_writes = self.mmio_writes.wrapping_add(1);
                let offset = usize::from(addr - 0x8040);
                let voice_idx = (offset >> 3) & 7;
                let reg = offset & 7;
                if self.voices[voice_idx].write_mmio(reg, word) {
                    self.active_voice_mask |= 1u8 << voice_idx;
                }
            }
            _ => {}
        }
    }

    /// Handles PIC17C44 `PORTA` output writes (`PORTA<2>` rising edge pulses TMS320C25 `INT3`).
    #[inline]
    pub fn on_porta_write(&mut self, val: u8) {
        if (self.prev_porta & 0x04) == 0 && (val & 0x04) != 0 {
            self.dsp.trigger_int3();
        }
        self.prev_porta = val;
    }

    /// Handles PIC17C44 `PORTB` output writes (`<3>` LFO 1-wire serial, `<5>` DSP `/RESET`).
    #[inline]
    pub fn on_portb_write(&mut self, cycle: u64, val: u8) {
        let prev = self.prev_portb;
        self.prev_portb = val;

        // Notify LFO 1-wire serial RX on any PORTB<3> edge OR any low write while idle
        // (since `0x0DC4` leaves PORTB<3> low after a `0` LSB, the next `BCF PORTB, 3`
        // start pulse has `prev<3> == 0 && val<3> == 0`).
        if ((prev ^ val) & 0x08) != 0 || ((val & 0x08) == 0 && self.lfo.is_serial_idle()) {
            self.lfo.on_portb3_write(cycle, (val & 0x08) != 0);
        }

        let prev_run = (prev & 0x20) != 0;
        let now_run = (val & 0x20) != 0;
        if !now_run {
            self.dsp.held_in_reset = true;
        } else if !prev_run && now_run {
            self.dsp.reset();
        }
    }

    /// Reads PIC17C44 `PORTB` input pins (`<7>` = DSP HOLDA/ready = 1, `<1:0>` = idle high).
    #[inline]
    #[must_use]
    pub const fn read_portb_inputs(&self) -> u8 {
        // Bit 7 (DSP Ready) = 1; bits 1:0 = 1 (normal run, no card fault).
        0x83
    }
}
