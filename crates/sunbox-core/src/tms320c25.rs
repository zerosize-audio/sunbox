//! Pure-Silicon Texas Instruments TMS320C25 RCO Wavetable / FM DSP Core.
//!
//! Executes the unmodified 759-word TMS320C25 firmware downloaded by the PIC17C44 from
//! FRAM `0x3000..=0x33FF` into shared program SRAM (`0x0000..=0x03FF`).
//!
//! Hardware interfaces:
//! - Shared Program SRAM (`0x0000..=0x03FF`): written by PIC17C44 when `0x8003 == 0x05`.
//! - External Data Memory (`0x0400..=0xFFFF`): reads active bank (`pa0 & 7`) of [`WaveFlash`].
//! - `PA0`: Wave Flash Bank select (`0..=7`).
//! - `PA1`: 16-channel demuxed RCO audio DAC (reads internal RAM `0x0340..=0x034F`).
//! - `/RESET` (`PORTB<5>` rising edge `0 -> 1`): resets PC to `0x0000`.
//! - `INT1` (`0x8001` lo<7> pulse): sets `IFR<0>` to reload 16 RCO frequencies (`0x02A0..=0x02AF`).
//! - `INT3` (`PORTA<2>` pulse): sets `IFR<2>` to reset RCO phase accumulators for voice `prog[0x02F5]`.

use crate::cc0_rom::WaveFlash;

/// Native RCO DSP loop sample rate (Hz), verified against PIC17C44's 12-TET pitch table
/// (`0x2026..=0x2092`, where A4 = 69 -> `0x0CBC = 3260` -> exact `220.00 Hz` at 16' unison).
pub const RCO_NATIVE_RATE_HZ: f64 = 35_381.4;

/// Size of the shared PIC ↔ TMS320C25 program SRAM in 16-bit words.
pub const DSP_SRAM_WORDS: usize = 0x0400;

/// Compact pre-decoded opcode tag for dense jump-table dispatch in [`Tms320c25::run_one_frame`].
#[derive(Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
enum OpTag {
    Add,
    Sub,
    Lac,
    Lar,
    Mpy,
    Lt,
    Zalh,
    Zals,
    Adds,
    Subs,
    Addh,
    Or,
    And,
    Xor,
    Mar,
    Sacl,
    Sach,
    Sar,
    Spl,
    Sph,
    Bit,
    Lark,
    Ldpk,
    Lack,
    Addk,
    Subk,
    CePac,
    CeApac,
    CeZac,
    CeRol,
    CeRor,
    CeRet,
    Lrlk,
    Lalk,
    Adlk,
    Sblk,
    Andk,
    Ork,
    Xork,
    Out,
    Branch,
    Call,
    Bc,
    Bnc,
    Bgz,
    Blez,
    Blz,
    Bgez,
    Bnz,
    Bz,
    BncF7,
    Banz,
    Cold,
}

/// Pre-decoded 8-byte instruction entry stored alongside `prog_ram`.
#[derive(Clone, Copy)]
struct DecodedOp {
    tag: OpTag,
    /// Shift amount, AR index, PA port, or bit shift (`15 - bit`).
    arg: u8,
    /// Low 8 bits of opcode (direct/indirect addressing mode or imm8).
    op_lo: u8,
    /// Unused padding byte for natural 8-byte alignment.
    _pad: u8,
    /// Pre-fetched 2nd instruction word (`target` / `imm16`) or `op & 0x01FF` for `LDPK`.
    imm16: u16,
    /// Original 16-bit opcode word (for cold path).
    raw_op: u16,
}

impl DecodedOp {
    const EMPTY: Self = Self {
        tag: OpTag::Cold,
        arg: 0,
        op_lo: 0,
        _pad: 0,
        imm16: 0,
        raw_op: 0,
    };
}

/// Decodes `prog_ram[addr]` (plus its following word if 2-word) into a [`DecodedOp`].
#[inline]
fn decode_word(prog_ram: &[u16; DSP_SRAM_WORDS], addr: usize) -> DecodedOp {
    let op = prog_ram[addr];
    let next_w = prog_ram[(addr + 1) & (DSP_SRAM_WORDS - 1)];
    let hi = (op >> 8) as u8;
    let lo = (op & 0xFF) as u8;

    let (tag, arg, imm16) = match hi {
        0x00..=0x0F => (OpTag::Add, hi & 0x0F, 0),
        0x10..=0x1F => (OpTag::Sub, hi & 0x0F, 0),
        0x20..=0x2F => (OpTag::Lac, hi & 0x0F, 0),
        0x30..=0x37 => (OpTag::Lar, hi & 7, 0),
        0x38 => (OpTag::Mpy, 0, 0),
        0x3C => (OpTag::Lt, 0, 0),
        0x40 => (OpTag::Zalh, 0, 0),
        0x41 => (OpTag::Zals, 0, 0),
        0x42 => (OpTag::Adds, 0, 0),
        0x44 => (OpTag::Subs, 0, 0),
        0x48 => (OpTag::Addh, 0, 0),
        0x4C => (OpTag::Xor, 0, 0),
        0x4D => (OpTag::Or, 0, 0),
        0x4E => (OpTag::And, 0, 0),
        0x55 => (OpTag::Mar, 0, 0),
        0x5E => (OpTag::Bc, 0, next_w),
        0x5F => (OpTag::Bnc, 0, next_w),
        0x60..=0x67 => (OpTag::Sacl, hi & 7, 0),
        0x68..=0x6F => (OpTag::Sach, hi & 7, 0),
        0x70..=0x77 => (OpTag::Sar, hi & 7, 0),
        0x7C => (OpTag::Spl, 0, 0),
        0x7D => (OpTag::Sph, 0, 0),
        0x90..=0x9F => (OpTag::Bit, 15 - (hi & 0x0F), 0),
        0xC0..=0xC7 => (OpTag::Lark, hi & 7, u16::from(lo)),
        0xC8..=0xC9 => (OpTag::Ldpk, 0, op & 0x01FF),
        0xCA => (OpTag::Lack, 0, u16::from(lo)),
        0xCC => (OpTag::Addk, 0, u16::from(lo)),
        0xCD => (OpTag::Subk, 0, u16::from(lo)),
        0xCE => match lo {
            0x14 => (OpTag::CePac, 0, 0),
            0x15 => (OpTag::CeApac, 0, 0),
            0x1C => (OpTag::CeZac, 0, 0),
            0x20 => (OpTag::CeRol, 0, 0),
            0x21 => (OpTag::CeRor, 0, 0),
            0x26 => (OpTag::CeRet, 0, 0),
            _ => (OpTag::Cold, 0, next_w),
        },
        0xD0..=0xDF => {
            let sh = hi & 0x0F;
            match lo {
                0x00 => (OpTag::Lrlk, hi & 7, next_w),
                0x01 => (OpTag::Lalk, sh, next_w),
                0x02 => (OpTag::Adlk, sh, next_w),
                0x03 => (OpTag::Sblk, sh, next_w),
                0x04 => (OpTag::Andk, sh, next_w),
                0x05 => (OpTag::Ork, sh, next_w),
                0x06 => (OpTag::Xork, sh, next_w),
                _ => (OpTag::Cold, 0, next_w),
            }
        }
        0xE0..=0xEF => (OpTag::Out, hi & 0x0F, 0),
        0xF1 => (OpTag::Bgz, 0, next_w),
        0xF2 => (OpTag::Blez, 0, next_w),
        0xF3 => (OpTag::Blz, 0, next_w),
        0xF4 => (OpTag::Bgez, 0, next_w),
        0xF5 => (OpTag::Bnz, 0, next_w),
        0xF6 => (OpTag::Bz, 0, next_w),
        0xF7 => (OpTag::BncF7, 0, next_w),
        0xFB => (OpTag::Banz, 0, next_w),
        0xFE => (OpTag::Call, 0, next_w),
        0xFF => (OpTag::Branch, 0, next_w),
        _ => (OpTag::Cold, 0, next_w),
    };

    DecodedOp {
        tag,
        arg,
        op_lo: lo,
        _pad: 0,
        imm16,
        raw_op: op,
    }
}

/// Emulated Texas Instruments TMS320C25 DSP core.
#[derive(Clone)]
pub struct Tms320c25 {
    /// Shared program SRAM (`0x0000..=0x03FF`, mapped at PIC `0x4000..=0x43FF` when `0x8003 == 0x05`).
    pub prog_ram: [u16; DSP_SRAM_WORDS],
    /// Pre-decoded instruction cache synchronized on every `write_prog`.
    decoded: [DecodedOp; DSP_SRAM_WORDS],
    /// On-chip data RAM (`0x0000..=0x03FF`: B2 `0x0060..0x007F`, B0 `0x0200..0x02FF`, B1 `0x0300..0x03FF`).
    pub data_ram: [u16; 0x0400],
    /// Program Counter.
    pub pc: u16,
    /// 32-bit Accumulator (`ACC`).
    pub acc: u32,
    /// 32-bit Product Register (`P`).
    pub preg: i32,
    /// 16-bit Temporary Multiply Register (`T`).
    pub treg: i16,
    /// 8 Auxiliary Registers (`AR0..AR7`).
    pub ar: [u16; 8],
    /// Current Auxiliary Register Pointer (`0..7`).
    pub arp: u8,
    /// Previous Auxiliary Register Pointer (`ARB`).
    pub arb: u8,
    /// Data Page Pointer (`0..511`, 9 bits).
    pub dp: u16,
    /// Interrupt Mask Register (`mem[0x0004]`).
    pub imr: u16,
    /// Interrupt Flag Register (bit 0 = INT1, bit 1 = INT2, bit 2 = INT3).
    pub ifr: u16,
    /// Carry flag (`ST1<9>`).
    pub carry: bool,
    /// Sign-extension mode (`ST1<10>`).
    pub sxm: bool,
    /// Overflow mode (`ST0<12>`).
    pub ovm: bool,
    /// Product shift mode (`ST1<1:0>`: 0=none, 1=<<1, 2=<<4, 3=>>6).
    pub pm: u8,
    /// Interrupt disable mask (`ST0<9>`: 1=disabled, 0=enabled).
    pub intm: bool,
    /// External flag pin `XF` (`ST1<4>`).
    pub xf: bool,
    /// B0 configuration (`ST1<2>`: 0=data, 1=program).
    pub cnf: bool,
    /// Test/Control flag (`ST1<11>`).
    pub tc: bool,
    /// 8-level hardware stack.
    stack: [u16; 8],
    sp: usize,
    /// Repeat counter (`RPTC`) for `RPTK` / `RPT`.
    rptc: u16,
    /// True while held in reset (`PORTB<5> == 0`).
    pub held_in_reset: bool,
    /// Latched Wave Flash bank (`PA0 & 7`).
    pub wave_bank: u8,
    /// Latched `PA3` control word.
    pub pa3: u16,
    /// Latest 16-channel RCO DAC outputs (`2*v` = Voice `v` RCO 1, `2*v + 1` = Voice `v` RCO 2)
    /// normalized to `[-1.0, +1.0]`.
    pub dac_out: [f32; 16],
    /// Previous sample for linear interpolation to host rate.
    pub dac_prev: [f32; 16],
    /// Total executed instructions (telemetry).
    pub instr_count: u64,
    /// Total completed 16-channel audio frames (telemetry).
    pub frame_count: u64,
}

impl Default for Tms320c25 {
    fn default() -> Self {
        Self::new()
    }
}

impl Tms320c25 {
    /// Creates a new TMS320C25 core held in reset until the PIC17C44 uploads firmware and
    /// releases `PORTB<5>`.
    #[must_use]
    pub fn new() -> Self {
        Self {
            prog_ram: [0; DSP_SRAM_WORDS],
            decoded: [DecodedOp::EMPTY; DSP_SRAM_WORDS],
            data_ram: [0; 0x0400],
            pc: 0,
            acc: 0,
            preg: 0,
            treg: 0,
            ar: [0; 8],
            arp: 0,
            arb: 0,
            dp: 0,
            imr: 0,
            ifr: 0,
            carry: true,
            sxm: true,
            ovm: false,
            pm: 0,
            intm: true,
            xf: false,
            cnf: false,
            tc: false,
            stack: [0; 8],
            sp: 0,
            rptc: 0,
            held_in_reset: true,
            wave_bank: 0,
            pa3: 0,
            dac_out: [0.0; 16],
            dac_prev: [0.0; 16],
            instr_count: 0,
            frame_count: 0,
        }
    }

    /// Writes a 16-bit word into shared program SRAM (`0x0000..=0x03FF`) and keeps the
    /// pre-decoded instruction cache synchronized in O(1).
    #[inline]
    pub fn write_prog(&mut self, addr: usize, word: u16) {
        let idx = addr & (DSP_SRAM_WORDS - 1);
        self.prog_ram[idx] = word;
        self.decoded[idx] = decode_word(&self.prog_ram, idx);
        let prev = idx.wrapping_sub(1) & (DSP_SRAM_WORDS - 1);
        self.decoded[prev] = decode_word(&self.prog_ram, prev);
    }

    /// Resets the DSP core to `PC = 0x0000` (triggered on `PORTB<5>` `0 -> 1` transition),
    /// preserving shared program SRAM (`prog_ram`).
    pub fn reset(&mut self) {
        for i in 0..DSP_SRAM_WORDS {
            self.decoded[i] = decode_word(&self.prog_ram, i);
        }
        self.pc = 0x0000;
        self.acc = 0;
        self.preg = 0;
        self.treg = 0;
        self.ar = [0; 8];
        self.arp = 0;
        self.arb = 0;
        self.dp = 0;
        self.imr = 0;
        self.ifr = 0;
        self.carry = true;
        self.sxm = true;
        self.ovm = false;
        self.pm = 0;
        self.intm = true;
        self.xf = false;
        self.cnf = false;
        self.tc = false;
        self.sp = 0;
        self.rptc = 0;
        self.held_in_reset = false;
    }

    /// Asserts `INT1` (reloads RCO frequency increments `0x02A0..=0x02AF -> 0x0300..=0x030F`).
    #[inline(always)]
    pub fn trigger_int1(&mut self) {
        self.ifr |= 0x0001;
    }

    /// Asserts `INT3` (resets phase accumulators for voice `prog_ram[0x02F5]`).
    #[inline(always)]
    pub fn trigger_int3(&mut self) {
        self.ifr |= 0x0004;
    }

    /// Advances the emulated TMS320C25 until one complete 16-channel synthesis loop finishes
    /// (`B 0x0046` at `0x0170`), updating `dac_prev` and `dac_out`.
    pub fn run_one_frame(&mut self, wave_flash: &WaveFlash) {
        if self.held_in_reset {
            return;
        }
        self.dac_prev = self.dac_out;

        // Hoist hot architectural registers into locals for the tight inner synthesis loop.
        let mut pc = self.pc;
        let mut acc = self.acc;
        let mut preg = self.preg;
        let mut treg = self.treg;
        let mut dp = self.dp;
        let mut arp = self.arp & 7;
        let mut arb = self.arb;
        let mut carry = self.carry;
        let mut sxm = self.sxm;
        let mut pm = self.pm;
        let mut ar = self.ar;
        let mut bank_slice = wave_flash.bank_slice(self.wave_bank);
        let mut executed = 0u64;

        macro_rules! resolve_ea {
            ($op_lo:expr) => {{
                let lo = $op_lo;
                if (lo & 0x80) == 0 {
                    (dp << 7) | u16::from(lo)
                } else {
                    let cur = usize::from(arp);
                    let ea = ar[cur];
                    let mode = (lo >> 4) & 7;
                    match mode {
                        0 => {}
                        1 => ar[cur] = ea.wrapping_sub(1),
                        2 => ar[cur] = ea.wrapping_add(1),
                        5 => ar[cur] = ea.wrapping_sub(ar[0]),
                        6 => ar[cur] = ea.wrapping_add(ar[0]),
                        _ => {}
                    }
                    if (lo & 0x08) != 0 {
                        arb = arp;
                        arp = lo & 7;
                    }
                    ea
                }
            }};
        }

        macro_rules! read_data {
            ($ea:expr) => {{
                let ea = $ea;
                if ea < 0x0400 {
                    self.data_ram[usize::from(ea)]
                } else {
                    bank_slice[usize::from(ea)]
                }
            }};
        }

        macro_rules! write_data {
            ($ea:expr, $val:expr) => {{
                let ea = $ea;
                let v = $val;
                if ea < 0x0400 {
                    self.data_ram[usize::from(ea)] = v;
                    if ea == 0x0004 {
                        self.imr = v;
                    }
                }
            }};
        }

        macro_rules! extend_shift {
            ($val:expr, $sh:expr) => {{
                let base: u32 = if sxm {
                    i32::from($val as i16) as u32
                } else {
                    u32::from($val)
                };
                base.wrapping_shl(u32::from($sh))
            }};
        }

        macro_rules! shifted_preg {
            () => {{
                match pm & 3 {
                    0 => preg,
                    1 => preg.wrapping_shl(1),
                    2 => preg.wrapping_shl(4),
                    _ => preg >> 6,
                }
            }};
        }

        // Budget generous enough for boot init + full 16-channel synthesis loop + ISRs.
        let mut finished = false;
        for _ in 0..800 {
            if self.ifr != 0 && !self.intm && self.rptc == 0 && (self.ifr & self.imr) != 0 {
                self.pc = pc;
                self.service_interrupt_cold();
                pc = self.pc;
                continue;
            }

            let prev_pc = pc;
            let ins = self.decoded[usize::from(pc & (DSP_SRAM_WORDS as u16 - 1))];
            pc = pc.wrapping_add(1);
            executed += 1;

            match ins.tag {
                OpTag::Add => {
                    let ea = resolve_ea!(ins.op_lo);
                    let v = read_data!(ea);
                    let (res, c) = acc.overflowing_add(extend_shift!(v, ins.arg));
                    acc = res;
                    carry = c;
                }
                OpTag::Sub => {
                    let ea = resolve_ea!(ins.op_lo);
                    let v = read_data!(ea);
                    let (res, b) = acc.overflowing_sub(extend_shift!(v, ins.arg));
                    acc = res;
                    carry = !b;
                }
                OpTag::Lac => {
                    let ea = resolve_ea!(ins.op_lo);
                    let v = read_data!(ea);
                    acc = extend_shift!(v, ins.arg);
                }
                OpTag::Lar => {
                    let ea = resolve_ea!(ins.op_lo);
                    ar[usize::from(ins.arg)] = read_data!(ea);
                }
                OpTag::Mpy => {
                    let ea = resolve_ea!(ins.op_lo);
                    let v = read_data!(ea) as i16;
                    preg = i32::from(treg) * i32::from(v);
                }
                OpTag::Lt => {
                    let ea = resolve_ea!(ins.op_lo);
                    treg = read_data!(ea) as i16;
                }
                OpTag::Zalh => {
                    let ea = resolve_ea!(ins.op_lo);
                    acc = u32::from(read_data!(ea)) << 16;
                }
                OpTag::Zals => {
                    let ea = resolve_ea!(ins.op_lo);
                    acc = u32::from(read_data!(ea));
                }
                OpTag::Adds => {
                    let ea = resolve_ea!(ins.op_lo);
                    let (res, c) = acc.overflowing_add(u32::from(read_data!(ea)));
                    acc = res;
                    carry = c;
                }
                OpTag::Subs => {
                    let ea = resolve_ea!(ins.op_lo);
                    let (res, b) = acc.overflowing_sub(u32::from(read_data!(ea)));
                    acc = res;
                    carry = !b;
                }
                OpTag::Addh => {
                    let ea = resolve_ea!(ins.op_lo);
                    let (res, c) = acc.overflowing_add(u32::from(read_data!(ea)) << 16);
                    acc = res;
                    carry = c;
                }
                OpTag::Or => {
                    let ea = resolve_ea!(ins.op_lo);
                    acc |= u32::from(read_data!(ea));
                }
                OpTag::And => {
                    let ea = resolve_ea!(ins.op_lo);
                    // TI TMS320C25 `AND dma` (0x4E): ACC(31..16) = 0, ACC(15..0) &= data[ea].
                    acc = (acc & 0xFFFF) & u32::from(read_data!(ea));
                }
                OpTag::Xor => {
                    let ea = resolve_ea!(ins.op_lo);
                    acc ^= u32::from(read_data!(ea));
                }
                OpTag::Mar => {
                    if (ins.op_lo & 0x80) != 0 {
                        let _ = resolve_ea!(ins.op_lo);
                    }
                }
                OpTag::Sacl => {
                    let ea = resolve_ea!(ins.op_lo);
                    let v = (acc.wrapping_shl(u32::from(ins.arg)) & 0xFFFF) as u16;
                    write_data!(ea, v);
                }
                OpTag::Sach => {
                    let ea = resolve_ea!(ins.op_lo);
                    let v = (acc.wrapping_shl(u32::from(ins.arg)) >> 16) as u16;
                    write_data!(ea, v);
                }
                OpTag::Sar => {
                    let ea = resolve_ea!(ins.op_lo);
                    write_data!(ea, ar[usize::from(ins.arg)]);
                }
                OpTag::Spl => {
                    let ea = resolve_ea!(ins.op_lo);
                    write_data!(ea, (shifted_preg!() as u32 & 0xFFFF) as u16);
                }
                OpTag::Sph => {
                    let ea = resolve_ea!(ins.op_lo);
                    write_data!(ea, ((shifted_preg!() as u32) >> 16) as u16);
                }
                OpTag::Bit => {
                    let ea = resolve_ea!(ins.op_lo);
                    let v = read_data!(ea);
                    self.tc = (v & (1u16 << ins.arg)) != 0;
                }
                OpTag::Lark => {
                    ar[usize::from(ins.arg)] = ins.imm16;
                }
                OpTag::Ldpk => {
                    dp = ins.imm16;
                }
                OpTag::Lack => {
                    acc = u32::from(ins.imm16);
                }
                OpTag::Addk => {
                    let (res, c) = acc.overflowing_add(u32::from(ins.imm16));
                    acc = res;
                    carry = c;
                }
                OpTag::Subk => {
                    let (res, b) = acc.overflowing_sub(u32::from(ins.imm16));
                    acc = res;
                    carry = !b;
                }
                OpTag::CePac => {
                    acc = shifted_preg!() as u32;
                }
                OpTag::CeApac => {
                    let (res, c) = acc.overflowing_add(shifted_preg!() as u32);
                    acc = res;
                    carry = c;
                }
                OpTag::CeZac => {
                    acc = 0;
                }
                OpTag::CeRol => {
                    let msb = (acc & 0x8000_0000) != 0;
                    acc = (acc << 1) | u32::from(carry);
                    carry = msb;
                }
                OpTag::CeRor => {
                    let lsb = (acc & 1) != 0;
                    acc = (acc >> 1) | (u32::from(carry) << 31);
                    carry = lsb;
                }
                OpTag::CeRet => {
                    pc = self.pop();
                }
                OpTag::Lrlk => {
                    pc = pc.wrapping_add(1);
                    ar[usize::from(ins.arg)] = ins.imm16;
                }
                OpTag::Lalk => {
                    pc = pc.wrapping_add(1);
                    acc = extend_shift!(ins.imm16, ins.arg);
                }
                OpTag::Adlk => {
                    pc = pc.wrapping_add(1);
                    let (res, c) = acc.overflowing_add(extend_shift!(ins.imm16, ins.arg));
                    acc = res;
                    carry = c;
                }
                OpTag::Sblk => {
                    pc = pc.wrapping_add(1);
                    let (res, b) = acc.overflowing_sub(extend_shift!(ins.imm16, ins.arg));
                    acc = res;
                    carry = !b;
                }
                OpTag::Andk => {
                    pc = pc.wrapping_add(1);
                    acc &= u32::from(ins.imm16).wrapping_shl(u32::from(ins.arg));
                }
                OpTag::Ork => {
                    pc = pc.wrapping_add(1);
                    acc |= u32::from(ins.imm16).wrapping_shl(u32::from(ins.arg));
                }
                OpTag::Xork => {
                    pc = pc.wrapping_add(1);
                    acc ^= u32::from(ins.imm16).wrapping_shl(u32::from(ins.arg));
                }
                OpTag::Out => {
                    let ea = resolve_ea!(ins.op_lo);
                    let v = read_data!(ea);
                    match ins.arg {
                        0 => {
                            let new_bank = (v & 7) as u8;
                            if new_bank != self.wave_bank {
                                self.wave_bank = new_bank;
                                bank_slice = wave_flash.bank_slice(new_bank);
                            }
                        }
                        3 => self.pa3 = v,
                        _ => {} // PA1 16-ch DAC mux captured at frame end from 0x0340..=0x034F
                    }
                }
                OpTag::Branch => {
                    let _ = resolve_ea!(ins.op_lo);
                    pc = ins.imm16;
                    // Main synthesis loop wraps from 0x0170 (`B 0x0046`) back to 0x0046.
                    if prev_pc == 0x0170 && pc == 0x0046 {
                        finished = true;
                        break;
                    }
                }
                OpTag::Call => {
                    pc = pc.wrapping_add(1);
                    let _ = resolve_ea!(ins.op_lo);
                    self.push(pc);
                    pc = ins.imm16;
                }
                OpTag::Bc => {
                    pc = pc.wrapping_add(1);
                    let _ = resolve_ea!(ins.op_lo);
                    if carry {
                        pc = ins.imm16;
                    }
                }
                OpTag::Bnc | OpTag::BncF7 => {
                    pc = pc.wrapping_add(1);
                    let _ = resolve_ea!(ins.op_lo);
                    if !carry {
                        pc = ins.imm16;
                    }
                }
                OpTag::Bgz => {
                    pc = pc.wrapping_add(1);
                    let _ = resolve_ea!(ins.op_lo);
                    if (acc as i32) > 0 {
                        pc = ins.imm16;
                    }
                }
                OpTag::Blez => {
                    pc = pc.wrapping_add(1);
                    let _ = resolve_ea!(ins.op_lo);
                    if (acc as i32) <= 0 {
                        pc = ins.imm16;
                    }
                }
                OpTag::Blz => {
                    pc = pc.wrapping_add(1);
                    let _ = resolve_ea!(ins.op_lo);
                    if (acc as i32) < 0 {
                        pc = ins.imm16;
                    }
                }
                OpTag::Bgez => {
                    pc = pc.wrapping_add(1);
                    let _ = resolve_ea!(ins.op_lo);
                    if (acc as i32) >= 0 {
                        pc = ins.imm16;
                    }
                }
                OpTag::Bnz => {
                    pc = pc.wrapping_add(1);
                    let _ = resolve_ea!(ins.op_lo);
                    if acc != 0 {
                        pc = ins.imm16;
                    }
                }
                OpTag::Bz => {
                    pc = pc.wrapping_add(1);
                    let _ = resolve_ea!(ins.op_lo);
                    if acc == 0 {
                        pc = ins.imm16;
                    }
                }
                OpTag::Banz => {
                    pc = pc.wrapping_add(1);
                    let cur_ar = ar[usize::from(arp)];
                    let _ = resolve_ea!(ins.op_lo);
                    if cur_ar != 0 {
                        pc = ins.imm16;
                    }
                }
                OpTag::Cold => {
                    // Spill locals, execute rare opcode out-of-line, then reload locals.
                    self.pc = pc;
                    self.acc = acc;
                    self.preg = preg;
                    self.treg = treg;
                    self.dp = dp;
                    self.arp = arp;
                    self.arb = arb;
                    self.carry = carry;
                    self.sxm = sxm;
                    self.pm = pm;
                    self.ar = ar;
                    self.exec_cold_op(ins.raw_op, wave_flash);
                    pc = self.pc;
                    acc = self.acc;
                    preg = self.preg;
                    treg = self.treg;
                    dp = self.dp;
                    arp = self.arp & 7;
                    arb = self.arb;
                    carry = self.carry;
                    sxm = self.sxm;
                    pm = self.pm;
                    ar = self.ar;
                }
            }
        }

        // Write back register state.
        self.pc = pc;
        self.acc = acc;
        self.preg = preg;
        self.treg = treg;
        self.dp = dp;
        self.arp = arp;
        self.arb = arb;
        self.carry = carry;
        self.sxm = sxm;
        self.pm = pm;
        self.ar = ar;
        self.instr_count = self.instr_count.wrapping_add(executed);

        if finished {
            // Capture all 16 DAC channels computed by the DSP (`0x0340..=0x034F`).
            for i in 0..16 {
                let s = self.data_ram[0x0340 + i] as i16;
                self.dac_out[i] = f32::from(s) * (1.0 / 32_768.0);
            }
            self.frame_count = self.frame_count.wrapping_add(1);
        }
    }

    #[cold]
    #[inline(never)]
    fn service_interrupt_cold(&mut self) {
        let pending = self.ifr & self.imr;
        if (pending & 0x0001) != 0 {
            self.ifr &= !0x0001;
            self.intm = true;
            self.push(self.pc);
            self.pc = 0x0002; // INT1 vector
        } else if (pending & 0x0002) != 0 {
            self.ifr &= !0x0002;
            self.intm = true;
            self.push(self.pc);
            self.pc = 0x0004; // INT2 vector
        } else if (pending & 0x0004) != 0 {
            self.ifr &= !0x0004;
            self.intm = true;
            self.push(self.pc);
            self.pc = 0x0006; // INT3 vector
        }
    }

    #[cold]
    #[inline(never)]
    fn exec_cold_op(&mut self, op: u16, wave_flash: &WaveFlash) {
        let hi = (op >> 8) as u8;
        let lo = (op & 0xFF) as u8;
        match hi {
            // LST dma (0x50)
            0x50 => {
                let ea = self.resolve_ea(op);
                let v = self.read_data(ea, wave_flash);
                self.unpack_st0(v);
            }
            // LST1 dma (0x51)
            0x51 => {
                let ea = self.resolve_ea(op);
                let v = self.read_data(ea, wave_flash);
                self.unpack_st1(v);
            }
            // LDP dma (0x52)
            0x52 => {
                let ea = self.resolve_ea(op);
                self.dp = self.read_data(ea, wave_flash) & 0x01FF;
            }
            // TBLR dma (0x58)
            0x58 => {
                let count = self.rptc + 1;
                self.rptc = 0;
                let mut paddr = (self.acc & 0xFFFF) as u16;
                for _ in 0..count {
                    let ea = self.resolve_ea(op);
                    let w = self.read_prog(paddr);
                    self.write_data(ea, w);
                    paddr = paddr.wrapping_add(1);
                }
            }
            // SST dma (0x78) — always stores to Page 0!
            0x78 => {
                let ea = if (op & 0x0080) == 0 {
                    op & 0x007F
                } else {
                    self.resolve_ea(op)
                };
                let v = self.pack_st0();
                self.write_data(ea, v);
            }
            // SST1 dma (0x79) — always stores to Page 0!
            0x79 => {
                let ea = if (op & 0x0080) == 0 {
                    op & 0x007F
                } else {
                    self.resolve_ea(op)
                };
                let v = self.pack_st1();
                self.write_data(ea, v);
            }
            // RPTK imm8 (0xCB)
            0xCB => {
                self.rptc = u16::from(lo);
            }
            // Extended 0xCE instructions (rare control/flag/stack ops)
            0xCE => match lo {
                0x00 => self.intm = false, // EINT
                0x01 => self.intm = true,  // DINT
                0x02 => self.ovm = false,  // ROVM
                0x03 => self.ovm = true,   // SOVM
                0x04 => self.cnf = false,  // CNFD
                0x05 => self.cnf = true,   // CNFP
                0x06 => self.sxm = false,  // RSXM
                0x07 => self.sxm = true,   // SSXM
                0x08..=0x0B => self.pm = lo & 3,
                0x0C => self.xf = false,
                0x0D => self.xf = true,
                0x0E | 0x0F | 0x36 | 0x37 => {}
                0x25 => self.push((self.acc & 0xFFFF) as u16),
                0x27 => self.acc = u32::from(self.pop()),
                0x30 => self.carry = false,
                0x31 => self.carry = true,
                _ => panic!(
                    "TMS320C25 unimplemented 0xCE opcode: 0x{op:04X} at PC=0x{:04X}",
                    self.pc.wrapping_sub(1)
                ),
            },
            // BLKP pma, dma (0xFC)
            0xFC => {
                let mut pma = self.read_prog(self.pc);
                self.pc = self.pc.wrapping_add(1);
                let count = self.rptc + 1;
                self.rptc = 0;
                for _ in 0..count {
                    let ea = self.resolve_ea(op);
                    let w = self.read_prog(pma);
                    self.write_data(ea, w);
                    pma = pma.wrapping_add(1);
                }
            }
            0xF0..=0xFA => {
                // Other rare conditional branches (no-op taken=false)
                let _target = self.read_prog(self.pc);
                self.pc = self.pc.wrapping_add(1);
                let _ = self.resolve_ea(op);
            }
            _ => panic!(
                "TMS320C25 unimplemented opcode 0x{op:04X} at PC=0x{:04X}",
                self.pc.wrapping_sub(1)
            ),
        }
    }

    #[inline(always)]
    fn read_prog(&self, addr: u16) -> u16 {
        let idx = usize::from(addr);
        if idx < DSP_SRAM_WORDS {
            self.prog_ram[idx]
        } else {
            0
        }
    }

    #[inline(always)]
    fn read_data(&self, addr: u16, wave_flash: &WaveFlash) -> u16 {
        if addr < 0x0400 {
            self.data_ram[usize::from(addr)]
        } else {
            wave_flash.read(self.wave_bank, addr)
        }
    }

    #[inline(always)]
    fn write_data(&mut self, addr: u16, val: u16) {
        if (addr as usize) < self.data_ram.len() {
            self.data_ram[usize::from(addr)] = val;
            if addr == 0x0004 {
                self.imr = val;
            }
        }
    }

    #[inline]
    fn pack_st0(&self) -> u16 {
        ((u16::from(self.arp) & 7) << 13)
            | (u16::from(self.ovm) << 12)
            | (u16::from(self.intm) << 9)
            | (self.dp & 0x01FF)
    }

    #[inline]
    fn unpack_st0(&mut self, val: u16) {
        self.arp = ((val >> 13) & 7) as u8;
        self.ovm = (val & (1 << 12)) != 0;
        self.intm = (val & (1 << 9)) != 0;
        self.dp = val & 0x01FF;
    }

    #[inline]
    fn pack_st1(&self) -> u16 {
        ((u16::from(self.arb) & 7) << 13)
            | (u16::from(self.cnf) << 12)
            | (u16::from(self.tc) << 11)
            | (u16::from(self.sxm) << 10)
            | (u16::from(self.carry) << 9)
            | (u16::from(self.xf) << 4)
            | u16::from(self.pm & 3)
    }

    #[inline]
    fn unpack_st1(&mut self, val: u16) {
        self.arb = ((val >> 13) & 7) as u8;
        self.cnf = (val & (1 << 12)) != 0;
        self.tc = (val & (1 << 11)) != 0;
        self.sxm = (val & (1 << 10)) != 0;
        self.carry = (val & (1 << 9)) != 0;
        self.xf = (val & (1 << 4)) != 0;
        self.pm = (val & 3) as u8;
    }

    #[inline(always)]
    fn push(&mut self, val: u16) {
        self.stack[self.sp & 7] = val;
        self.sp = (self.sp + 1) & 7;
    }

    #[inline(always)]
    fn pop(&mut self) -> u16 {
        self.sp = self.sp.wrapping_sub(1) & 7;
        self.stack[self.sp]
    }

    /// Resolves direct or indirect data memory address (and applies AR post-mod & ARP update).
    #[inline]
    fn resolve_ea(&mut self, op: u16) -> u16 {
        if (op & 0x0080) == 0 {
            (self.dp << 7) | (op & 0x007F)
        } else {
            let cur_arp = usize::from(self.arp & 7);
            let ea = self.ar[cur_arp];
            let mode = (op >> 4) & 7;
            match mode {
                1 => self.ar[cur_arp] = ea.wrapping_sub(1),
                2 => self.ar[cur_arp] = ea.wrapping_add(1),
                5 => self.ar[cur_arp] = ea.wrapping_sub(self.ar[0]),
                6 => self.ar[cur_arp] = ea.wrapping_add(self.ar[0]),
                _ => {}
            }
            if (op & 0x0008) != 0 {
                self.arb = self.arp;
                self.arp = (op & 7) as u8;
            }
            ea
        }
    }

    #[inline]
    fn extend_shift(&self, val: u16, shift: u8) -> u32 {
        let base: u32 = if self.sxm {
            i32::from(val as i16) as u32
        } else {
            u32::from(val)
        };
        base.wrapping_shl(u32::from(shift))
    }

    #[inline]
    fn shifted_preg(&self) -> i32 {
        match self.pm & 3 {
            0 => self.preg,
            1 => self.preg.wrapping_shl(1),
            2 => self.preg.wrapping_shl(4),
            _ => self.preg >> 6,
        }
    }

    /// Executes one TMS320C25 instruction (single-step diagnostic / test entry point).
    pub fn step(&mut self, wave_flash: &WaveFlash) {
        if self.ifr != 0 && !self.intm && self.rptc == 0 && (self.ifr & self.imr) != 0 {
            self.service_interrupt_cold();
            return;
        }
        let op = self.read_prog(self.pc);
        let ins = decode_word(
            &self.prog_ram,
            usize::from(self.pc & (DSP_SRAM_WORDS as u16 - 1)),
        );
        self.pc = self.pc.wrapping_add(1);
        self.instr_count = self.instr_count.wrapping_add(1);

        match ins.tag {
            OpTag::Add => {
                let ea = self.resolve_ea(op);
                let v = self.read_data(ea, wave_flash);
                let (res, c) = self.acc.overflowing_add(self.extend_shift(v, ins.arg));
                self.acc = res;
                self.carry = c;
            }
            OpTag::Sub => {
                let ea = self.resolve_ea(op);
                let v = self.read_data(ea, wave_flash);
                let (res, b) = self.acc.overflowing_sub(self.extend_shift(v, ins.arg));
                self.acc = res;
                self.carry = !b;
            }
            OpTag::Lac => {
                let ea = self.resolve_ea(op);
                let v = self.read_data(ea, wave_flash);
                self.acc = self.extend_shift(v, ins.arg);
            }
            OpTag::Lar => {
                let ea = self.resolve_ea(op);
                self.ar[usize::from(ins.arg)] = self.read_data(ea, wave_flash);
            }
            OpTag::Mpy => {
                let ea = self.resolve_ea(op);
                let v = self.read_data(ea, wave_flash) as i16;
                self.preg = i32::from(self.treg) * i32::from(v);
            }
            OpTag::Lt => {
                let ea = self.resolve_ea(op);
                self.treg = self.read_data(ea, wave_flash) as i16;
            }
            OpTag::Zalh => {
                let ea = self.resolve_ea(op);
                self.acc = u32::from(self.read_data(ea, wave_flash)) << 16;
            }
            OpTag::Zals => {
                let ea = self.resolve_ea(op);
                self.acc = u32::from(self.read_data(ea, wave_flash));
            }
            OpTag::Adds => {
                let ea = self.resolve_ea(op);
                let (res, c) = self
                    .acc
                    .overflowing_add(u32::from(self.read_data(ea, wave_flash)));
                self.acc = res;
                self.carry = c;
            }
            OpTag::Subs => {
                let ea = self.resolve_ea(op);
                let (res, b) = self
                    .acc
                    .overflowing_sub(u32::from(self.read_data(ea, wave_flash)));
                self.acc = res;
                self.carry = !b;
            }
            OpTag::Addh => {
                let ea = self.resolve_ea(op);
                let (res, c) = self
                    .acc
                    .overflowing_add(u32::from(self.read_data(ea, wave_flash)) << 16);
                self.acc = res;
                self.carry = c;
            }
            OpTag::Or => {
                let ea = self.resolve_ea(op);
                self.acc |= u32::from(self.read_data(ea, wave_flash));
            }
            OpTag::And => {
                let ea = self.resolve_ea(op);
                self.acc = (self.acc & 0xFFFF) & u32::from(self.read_data(ea, wave_flash));
            }
            OpTag::Xor => {
                let ea = self.resolve_ea(op);
                self.acc ^= u32::from(self.read_data(ea, wave_flash));
            }
            OpTag::Mar => {
                if (op & 0x0080) != 0 {
                    let _ = self.resolve_ea(op);
                }
            }
            OpTag::Sacl => {
                let ea = self.resolve_ea(op);
                let v = (self.acc.wrapping_shl(u32::from(ins.arg)) & 0xFFFF) as u16;
                self.write_data(ea, v);
            }
            OpTag::Sach => {
                let ea = self.resolve_ea(op);
                let v = (self.acc.wrapping_shl(u32::from(ins.arg)) >> 16) as u16;
                self.write_data(ea, v);
            }
            OpTag::Sar => {
                let ea = self.resolve_ea(op);
                self.write_data(ea, self.ar[usize::from(ins.arg)]);
            }
            OpTag::Spl => {
                let ea = self.resolve_ea(op);
                self.write_data(ea, (self.shifted_preg() as u32 & 0xFFFF) as u16);
            }
            OpTag::Sph => {
                let ea = self.resolve_ea(op);
                self.write_data(ea, ((self.shifted_preg() as u32) >> 16) as u16);
            }
            OpTag::Bit => {
                let ea = self.resolve_ea(op);
                let v = self.read_data(ea, wave_flash);
                self.tc = (v & (1u16 << ins.arg)) != 0;
            }
            OpTag::Lark => self.ar[usize::from(ins.arg)] = ins.imm16,
            OpTag::Ldpk => self.dp = ins.imm16,
            OpTag::Lack => self.acc = u32::from(ins.imm16),
            OpTag::Addk => {
                let (res, c) = self.acc.overflowing_add(u32::from(ins.imm16));
                self.acc = res;
                self.carry = c;
            }
            OpTag::Subk => {
                let (res, b) = self.acc.overflowing_sub(u32::from(ins.imm16));
                self.acc = res;
                self.carry = !b;
            }
            OpTag::CePac => self.acc = self.shifted_preg() as u32,
            OpTag::CeApac => {
                let (res, c) = self.acc.overflowing_add(self.shifted_preg() as u32);
                self.acc = res;
                self.carry = c;
            }
            OpTag::CeZac => self.acc = 0,
            OpTag::CeRol => {
                let msb = (self.acc & 0x8000_0000) != 0;
                self.acc = (self.acc << 1) | u32::from(self.carry);
                self.carry = msb;
            }
            OpTag::CeRor => {
                let lsb = (self.acc & 1) != 0;
                self.acc = (self.acc >> 1) | (u32::from(self.carry) << 31);
                self.carry = lsb;
            }
            OpTag::CeRet => self.pc = self.pop(),
            OpTag::Lrlk => {
                self.pc = self.pc.wrapping_add(1);
                self.ar[usize::from(ins.arg)] = ins.imm16;
            }
            OpTag::Lalk => {
                self.pc = self.pc.wrapping_add(1);
                self.acc = self.extend_shift(ins.imm16, ins.arg);
            }
            OpTag::Adlk => {
                self.pc = self.pc.wrapping_add(1);
                let (res, c) = self
                    .acc
                    .overflowing_add(self.extend_shift(ins.imm16, ins.arg));
                self.acc = res;
                self.carry = c;
            }
            OpTag::Sblk => {
                self.pc = self.pc.wrapping_add(1);
                let (res, b) = self
                    .acc
                    .overflowing_sub(self.extend_shift(ins.imm16, ins.arg));
                self.acc = res;
                self.carry = !b;
            }
            OpTag::Andk => {
                self.pc = self.pc.wrapping_add(1);
                self.acc &= u32::from(ins.imm16).wrapping_shl(u32::from(ins.arg));
            }
            OpTag::Ork => {
                self.pc = self.pc.wrapping_add(1);
                self.acc |= u32::from(ins.imm16).wrapping_shl(u32::from(ins.arg));
            }
            OpTag::Xork => {
                self.pc = self.pc.wrapping_add(1);
                self.acc ^= u32::from(ins.imm16).wrapping_shl(u32::from(ins.arg));
            }
            OpTag::Out => {
                let ea = self.resolve_ea(op);
                let v = self.read_data(ea, wave_flash);
                match ins.arg {
                    0 => self.wave_bank = (v & 7) as u8,
                    3 => self.pa3 = v,
                    _ => {} // PA1 captured at frame end
                }
            }
            OpTag::Branch => {
                let _ = self.resolve_ea(op);
                self.pc = ins.imm16;
            }
            OpTag::Call => {
                self.pc = self.pc.wrapping_add(1);
                let _ = self.resolve_ea(op);
                self.push(self.pc);
                self.pc = ins.imm16;
            }
            OpTag::Bc => {
                self.pc = self.pc.wrapping_add(1);
                let _ = self.resolve_ea(op);
                if self.carry {
                    self.pc = ins.imm16;
                }
            }
            OpTag::Bnc | OpTag::BncF7 => {
                self.pc = self.pc.wrapping_add(1);
                let _ = self.resolve_ea(op);
                if !self.carry {
                    self.pc = ins.imm16;
                }
            }
            OpTag::Bgz => {
                self.pc = self.pc.wrapping_add(1);
                let _ = self.resolve_ea(op);
                if (self.acc as i32) > 0 {
                    self.pc = ins.imm16;
                }
            }
            OpTag::Blez => {
                self.pc = self.pc.wrapping_add(1);
                let _ = self.resolve_ea(op);
                if (self.acc as i32) <= 0 {
                    self.pc = ins.imm16;
                }
            }
            OpTag::Blz => {
                self.pc = self.pc.wrapping_add(1);
                let _ = self.resolve_ea(op);
                if (self.acc as i32) < 0 {
                    self.pc = ins.imm16;
                }
            }
            OpTag::Bgez => {
                self.pc = self.pc.wrapping_add(1);
                let _ = self.resolve_ea(op);
                if (self.acc as i32) >= 0 {
                    self.pc = ins.imm16;
                }
            }
            OpTag::Bnz => {
                self.pc = self.pc.wrapping_add(1);
                let _ = self.resolve_ea(op);
                if self.acc != 0 {
                    self.pc = ins.imm16;
                }
            }
            OpTag::Bz => {
                self.pc = self.pc.wrapping_add(1);
                let _ = self.resolve_ea(op);
                if self.acc == 0 {
                    self.pc = ins.imm16;
                }
            }
            OpTag::Banz => {
                self.pc = self.pc.wrapping_add(1);
                let cur_ar = self.ar[usize::from(self.arp & 7)];
                let _ = self.resolve_ea(op);
                if cur_ar != 0 {
                    self.pc = ins.imm16;
                }
            }
            OpTag::Cold => self.exec_cold_op(op, wave_flash),
        }
    }
}
