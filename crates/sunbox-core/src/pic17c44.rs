//! Cycle-Accurate Microchip PIC17C44 CPU Core (`F_osc = 16.000 MHz`, `F_cyc = 4.000 MHz`).
//!
//! Executes the unmodified Sunbox BIOS v1.00 + OS v2.02 directly from external FRAM:
//! - All 58 PIC17C44 16-bit instructions with exact `ALUSTA` (`C`, `DC`, `Z`, `OV`, `FS0..3`),
//!   `CPUSTA` (`GLINTD`), `INTSTA`, `BSR` (SFR banks 0..3, GPR banks 0..1), 16-level hardware
//!   stack, `INDF0/FSR0` & `INDF1/FSR1` auto-inc/dec, `PRODH:PRODL`, `TBLPTR`/`TABLAT`.
//! - Hardware timers: `TMR0` (16-bit + prescaler -> vector `0x0010`), `TMR1:TMR2` (16-bit
//!   cascaded against `PR2:PR1` -> `PIR<4>` = 100 Hz OS tick), `TMR3` + `CA1` capture.
//! - Hardware USART (`SPBRG=7` -> 31,250 bps MIDI RX/TX FIFO -> `PIR<0>` RCIF / `PIR<1>` TXIF).

use std::collections::VecDeque;

use crate::bus::SunboxBus;

/// PIC17C44 instruction clock (`F_osc / 4 = 16.000 MHz / 4 = 4.000 MHz`).
pub const PIC_FCYC_HZ: f64 = 4_000_000.0;

/// Cycles per MIDI byte at 31,250 bps (10 bits/byte: 1 start + 8 data + 1 stop -> 320 µs = 1,280 cycles).
const MIDI_BYTE_CYCLES: u64 = 1_280;

/// Cycle-accurate Microchip PIC17C44 microcontroller core.
#[derive(Clone)]
pub struct Pic17c44 {
    /// Program Counter (`0x0000..=0xFFFF`).
    pub pc: u16,
    /// Working Register (`WREG`, `0x0A`).
    pub wreg: u8,
    /// `PCLATH` (`0x03`).
    pub pclath: u8,
    /// `ALUSTA` (`0x04`): `<0>=C, <1>=DC, <2>=Z, <3>=OV, <5:4>=FS1:0, <7:6>=FS3:2`.
    pub alusta: u8,
    /// `T0STA` (`0x05`).
    pub t0sta: u8,
    /// `CPUSTA` (`0x06`): `<4>=GLINTD`, `<3>=TO`, `<2>=PD`.
    pub cpusta: u8,
    /// `INTSTA` (`0x07`): `<7:4>=PEIF,T0CKIF,T0IF,INTIF`, `<3:0>=PEIE,T0CKIE,T0IE,INTIE`.
    pub intsta: u8,
    /// `FSR0` (`0x01`) and `FSR1` (`0x09`).
    pub fsr0: u8,
    pub fsr1: u8,
    /// `TMR0` 16-bit counter (`TMR0H:TMR0L`, `0x0C:0x0B`).
    pub tmr0: u16,
    tmr0_prescale_cnt: u16,
    /// Table pointer (`TBLPTRH:TBLPTRL`, `0x0E:0x0D`) and 16-bit table latch (`TABLAT`).
    pub tblptr: u16,
    pub tablat: u16,
    /// Bank Select Register (`BSR`, `0x0F`): `<3:0>` = SFR bank, `<7:4>` = GPR bank.
    pub bsr: u8,
    /// Hardware 8×8 multiplier product (`PRODH:PRODL`, `0x19:0x18`).
    pub prod: u16,

    /// Unbanked GPR `0x1A..=0x1F` (6 bytes, shared across all GPR banks!).
    pub unbanked_gpr: [u8; 6],
    /// Banked GPR `0x20..=0xFF` × 2 banks (Bank 0 & Bank 1; 224 bytes each).
    pub gpr: [[u8; 0xE0]; 2],

    // Bank 0 SFRs (`0x10..=0x17`)
    pub porta: u8,
    pub ddrb: u8,
    pub portb_latch: u8,
    pub rcsta: u8,
    pub rcreg: u8,
    pub txsta: u8,
    pub txreg: u8,
    pub spbrg: u8,

    // Bank 1 SFRs (`0x10..=0x17`)
    pub ddrc: u8,
    pub portc: u8,
    pub ddrd: u8,
    pub portd: u8,
    pub ddre: u8,
    pub porte: u8,
    pub pir: u8,
    pub pie: u8,

    // Bank 2 SFRs (`0x10..=0x17`)
    pub tmr1: u8,
    pub tmr2: u8,
    pub tmr3: u16,
    pub pr1: u8,
    pub pr2: u8,
    pub ca1: u16,

    // Bank 3 SFRs (`0x10..=0x17`)
    pub pw1dcl: u8,
    pub pw2dcl: u8,
    pub pw1dch: u8,
    pub pw2dch: u8,
    pub ca2: u16,
    pub tcon1: u8,
    pub tcon2: u8,

    /// 16-level hardware return stack.
    stack: [u16; 16],
    sp: usize,

    /// Incoming MIDI byte queue (paced into `RCREG` at 31,250 bps).
    midi_rx_queue: VecDeque<u8>,
    /// Next cycle at which a queued MIDI byte can arrive in `RCREG`.
    next_midi_rx_cycle: u64,
    /// Outgoing MIDI bytes transmitted by firmware via `TXREG`.
    pub midi_tx_queue: VecDeque<u8>,

    /// Total executed `F_cyc` (4 MHz) cycles.
    pub cycles: u64,
    /// Cycle count up to which hardware timers/USART/LFO have been synchronized.
    synced_cycle: u64,
    /// Earliest future cycle at which a timer overflow, MIDI RX byte, LFO edge, or IRQ can occur.
    next_event_cycle: u64,
    /// Total executed instructions.
    pub instructions: u64,
}

impl Default for Pic17c44 {
    fn default() -> Self {
        Self::new()
    }
}

impl Pic17c44 {
    /// Constructs a freshly reset PIC17C44 core at PC `0x0000`.
    #[must_use]
    pub fn new() -> Self {
        let mut cpu = Self {
            pc: 0,
            wreg: 0,
            pclath: 0,
            alusta: 0xF0, // FS3:0 = 1111 (no auto inc/dec by default)
            t0sta: 0,
            cpusta: 0x3C, // GLINTD = 1 on reset, STKAV=1, TO=1, PD=1
            intsta: 0,
            fsr0: 0,
            fsr1: 0,
            tmr0: 0,
            tmr0_prescale_cnt: 0,
            tblptr: 0,
            tablat: 0,
            bsr: 0,
            prod: 0,
            unbanked_gpr: [0; 6],
            gpr: [[0; 0xE0]; 2],
            porta: 0,
            ddrb: 0xFF,
            portb_latch: 0xFF,
            rcsta: 0,
            rcreg: 0,
            txsta: 0x02, // TRMT = 1
            txreg: 0,
            spbrg: 0,
            ddrc: 0xFF,
            portc: 0,
            ddrd: 0xFF,
            portd: 0,
            ddre: 0x07,
            porte: 0,
            pir: 0x02, // TXIF = 1 (TX buffer empty)
            pie: 0,
            tmr1: 0,
            tmr2: 0,
            tmr3: 0,
            pr1: 0xFF,
            pr2: 0xFF,
            ca1: 0,
            pw1dcl: 0,
            pw2dcl: 0,
            pw1dch: 0,
            pw2dch: 0,
            ca2: 0,
            tcon1: 0,
            tcon2: 0,
            stack: [0; 16],
            sp: 0,
            midi_rx_queue: VecDeque::with_capacity(256),
            next_midi_rx_cycle: 0,
            midi_tx_queue: VecDeque::with_capacity(64),
            cycles: 0,
            synced_cycle: 0,
            next_event_cycle: 0,
            instructions: 0,
        };
        cpu.reset();
        cpu
    }

    /// Resets CPU registers and PC to `0x0000`.
    pub fn reset(&mut self) {
        self.pc = 0x0000;
        self.wreg = 0;
        self.pclath = 0;
        self.alusta = 0xF0;
        self.t0sta = 0;
        self.cpusta = 0x3C; // GLINTD = 1
        self.intsta = 0;
        self.fsr0 = 0;
        self.fsr1 = 0;
        self.tmr0 = 0;
        self.tmr0_prescale_cnt = 0;
        self.tblptr = 0;
        self.tablat = 0;
        self.bsr = 0;
        self.prod = 0;
        self.unbanked_gpr.fill(0);
        self.gpr[0].fill(0);
        self.gpr[1].fill(0);
        self.porta = 0;
        self.ddrb = 0xFF;
        self.portb_latch = 0xFF;
        self.rcsta = 0;
        self.rcreg = 0;
        self.txsta = 0x02;
        self.txreg = 0;
        self.spbrg = 0;
        self.pir = 0x02;
        self.pie = 0;
        self.tmr1 = 0;
        self.tmr2 = 0;
        self.tmr3 = 0;
        self.pr1 = 0xFF;
        self.pr2 = 0xFF;
        self.ca1 = 0;
        self.tcon1 = 0;
        self.tcon2 = 0;
        self.sp = 0;
        self.midi_rx_queue.clear();
        self.midi_tx_queue.clear();
        self.next_midi_rx_cycle = 0;
        self.cycles = 0;
        self.synced_cycle = 0;
        self.next_event_cycle = 0;
        self.instructions = 0;
    }

    /// Enqueues MIDI bytes into the USART RX queue (delivered at 31,250 bps).
    pub fn enqueue_midi(&mut self, bytes: &[u8]) {
        self.midi_rx_queue.extend(bytes);
        if !self.midi_rx_queue.is_empty() && (self.rcsta & 0x90) == 0x90 && (self.pir & 0x01) == 0 {
            self.next_event_cycle = self
                .next_event_cycle
                .min(self.next_midi_rx_cycle.max(self.cycles));
        }
    }

    /// Returns whether the OS v2.02 has booted past BIOS (`0x37<0> == 1`).
    #[inline]
    #[must_use]
    pub const fn os_active(&self) -> bool {
        (self.gpr[0][0x37 - 0x20] & 0x01) != 0
    }

    /// Returns count of pending unread MIDI RX bytes in the USART FIFO.
    #[inline]
    #[must_use]
    pub fn pending_midi_rx(&self) -> usize {
        self.midi_rx_queue.len()
    }

    /// Whether `byte` is among the MIDI bytes that wait to be received.
    pub(crate) fn is_midi_pending(&self, byte: u8) -> bool {
        self.midi_rx_queue.contains(&byte)
    }

    #[inline]
    fn push_stack(&mut self, addr: u16) {
        self.stack[self.sp & 15] = addr;
        self.sp = (self.sp + 1) & 15;
    }

    /// Calls the firmware routine at `addr`, which returns to where the CPU is now.
    pub(crate) fn call(&mut self, addr: u16) {
        self.push_stack(self.pc);
        self.pc = addr;
    }

    #[inline]
    fn pop_stack(&mut self) -> u16 {
        self.sp = self.sp.wrapping_sub(1) & 15;
        self.stack[self.sp]
    }

    /// Applies `ALUSTA<5:4>` (for `FSR0`) or `ALUSTA<7:6>` (for `FSR1`) post-inc/dec on indirect access.
    #[inline]
    fn post_modify_fsr(&mut self, which: usize) {
        let mode = if which == 0 {
            (self.alusta >> 4) & 3
        } else {
            (self.alusta >> 6) & 3
        };
        let fsr = if which == 0 {
            &mut self.fsr0
        } else {
            &mut self.fsr1
        };
        match mode {
            0 => *fsr = fsr.wrapping_sub(1),
            1 => *fsr = fsr.wrapping_add(1),
            _ => {}
        }
    }

    /// Reads file register `f` (`0x00..=0xFF`). Hot path handles GPRs `0x20..=0xFF` inline.
    #[inline(always)]
    fn read_reg(&mut self, f: u8, bus: &mut SunboxBus) -> u8 {
        if f >= 0x20 {
            return self.gpr[usize::from((self.bsr >> 4) & 1)][usize::from(f - 0x20)];
        }
        self.read_reg_low(f, bus)
    }

    #[inline]
    fn read_reg_low(&mut self, f: u8, bus: &mut SunboxBus) -> u8 {
        match f {
            0x00 => {
                let target = self.fsr0;
                self.post_modify_fsr(0);
                if target >= 0x20 {
                    self.gpr[usize::from((self.bsr >> 4) & 1)][usize::from(target - 0x20)]
                } else if target == 0x00 || target == 0x08 {
                    0
                } else {
                    self.read_reg_direct_low(target, bus)
                }
            }
            0x08 => {
                let target = self.fsr1;
                self.post_modify_fsr(1);
                if target >= 0x20 {
                    self.gpr[usize::from((self.bsr >> 4) & 1)][usize::from(target - 0x20)]
                } else if target == 0x00 || target == 0x08 {
                    0
                } else {
                    self.read_reg_direct_low(target, bus)
                }
            }
            _ => self.read_reg_direct_low(f, bus),
        }
    }

    #[inline]
    fn read_reg_direct_low(&mut self, f: u8, bus: &mut SunboxBus) -> u8 {
        match f {
            0x00 | 0x08 => 0,
            0x01 => self.fsr0,
            0x02 => {
                // Reading PCL latches current PC<15:8> into PCLATH on PIC17C44.
                self.pclath = (self.pc >> 8) as u8;
                (self.pc & 0xFF) as u8
            }
            0x03 => self.pclath,
            0x04 => self.alusta,
            0x05 => self.t0sta,
            0x06 => self.cpusta,
            0x07 => self.intsta,
            0x09 => self.fsr1,
            0x0A => self.wreg,
            0x0B => {
                self.sync_peripherals(bus);
                (self.tmr0 & 0xFF) as u8
            }
            0x0C => {
                self.sync_peripherals(bus);
                (self.tmr0 >> 8) as u8
            }
            0x0D => (self.tblptr & 0xFF) as u8,
            0x0E => (self.tblptr >> 8) as u8,
            0x0F => self.bsr,
            0x10..=0x17 => self.read_sfr_banked(f, bus),
            0x18 => (self.prod & 0xFF) as u8,
            0x19 => (self.prod >> 8) as u8,
            _ => self.unbanked_gpr[usize::from(f - 0x1A)],
        }
    }

    #[cold]
    #[inline(never)]
    fn read_sfr_banked(&mut self, f: u8, bus: &mut SunboxBus) -> u8 {
        let bank = self.bsr & 0x0F;
        match (bank, f) {
            (0, 0x10) => self.porta,
            (0, 0x11) => self.ddrb,
            (0, 0x12) => {
                let inputs = bus.read_portb_inputs();
                (self.portb_latch & !self.ddrb) | (inputs & self.ddrb)
            }
            (0, 0x13) => self.rcsta,
            (0, 0x14) => {
                // Reading RCREG clears PIR<0> (RCIF).
                self.pir &= !0x01;
                self.recompute_next_event(bus);
                self.rcreg
            }
            (0, 0x15) => self.txsta | 0x02,
            (0, 0x16) => self.txreg,
            (0, 0x17) => self.spbrg,

            (1, 0x10) => self.ddrc,
            (1, 0x11) => self.portc,
            (1, 0x12) => self.ddrd,
            (1, 0x13) => self.portd,
            (1, 0x14) => self.ddre,
            (1, 0x15) => self.porte,
            (1, 0x16) => self.pir,
            (1, 0x17) => self.pie,

            (2, 0x10) => {
                self.sync_peripherals(bus);
                self.tmr1
            }
            (2, 0x11) => {
                self.sync_peripherals(bus);
                self.tmr2
            }
            (2, 0x12) => {
                self.sync_peripherals(bus);
                (self.tmr3 & 0xFF) as u8
            }
            (2, 0x13) => {
                self.sync_peripherals(bus);
                (self.tmr3 >> 8) as u8
            }
            (2, 0x14) => self.pr1,
            (2, 0x15) => self.pr2,
            (2, 0x16) => (self.ca1 & 0xFF) as u8,
            (2, 0x17) => (self.ca1 >> 8) as u8,

            (3, 0x10) => self.pw1dcl,
            (3, 0x11) => self.pw2dcl,
            (3, 0x12) => self.pw1dch,
            (3, 0x13) => self.pw2dch,
            (3, 0x14) => (self.ca2 & 0xFF) as u8,
            (3, 0x15) => (self.ca2 >> 8) as u8,
            (3, 0x16) => self.tcon1,
            (3, 0x17) => self.tcon2,
            _ => 0,
        }
    }

    /// Writes file register `f` (`0x00..=0xFF`). Returns `true` if `PC` was modified (`PCL`).
    /// Hot path handles GPRs `0x20..=0xFF` inline.
    #[inline(always)]
    fn write_reg(&mut self, f: u8, val: u8, bus: &mut SunboxBus) -> bool {
        if f >= 0x20 {
            self.gpr[usize::from((self.bsr >> 4) & 1)][usize::from(f - 0x20)] = val;
            return false;
        }
        self.write_reg_low(f, val, bus)
    }

    #[inline]
    fn write_reg_low(&mut self, f: u8, val: u8, bus: &mut SunboxBus) -> bool {
        match f {
            0x00 => {
                let target = self.fsr0;
                self.post_modify_fsr(0);
                if target >= 0x20 {
                    self.gpr[usize::from((self.bsr >> 4) & 1)][usize::from(target - 0x20)] = val;
                    false
                } else if target == 0x00 || target == 0x08 {
                    false
                } else {
                    self.write_reg_direct_low(target, val, bus)
                }
            }
            0x08 => {
                let target = self.fsr1;
                self.post_modify_fsr(1);
                if target >= 0x20 {
                    self.gpr[usize::from((self.bsr >> 4) & 1)][usize::from(target - 0x20)] = val;
                    false
                } else if target == 0x00 || target == 0x08 {
                    false
                } else {
                    self.write_reg_direct_low(target, val, bus)
                }
            }
            _ => self.write_reg_direct_low(f, val, bus),
        }
    }

    /// Read-modify-write helper for instructions targeting `INDF0`/`INDF1` so `FSR` is only
    /// post-modified ONCE per instruction (exact PIC17C44 hardware behavior!).
    #[inline(always)]
    fn rmw_reg(
        &mut self,
        f: u8,
        bus: &mut SunboxBus,
        op: impl FnOnce(&mut Self, u8) -> u8,
    ) -> bool {
        if f >= 0x20 {
            let bank = usize::from((self.bsr >> 4) & 1);
            let idx = usize::from(f - 0x20);
            let cur = self.gpr[bank][idx];
            let next = op(self, cur);
            self.gpr[bank][idx] = next;
            return false;
        }
        self.rmw_reg_low(f, bus, op)
    }

    #[inline]
    fn rmw_reg_low(
        &mut self,
        f: u8,
        bus: &mut SunboxBus,
        op: impl FnOnce(&mut Self, u8) -> u8,
    ) -> bool {
        match f {
            0x00 => {
                let target = self.fsr0;
                let pc_mod = if target >= 0x20 {
                    let bank = usize::from((self.bsr >> 4) & 1);
                    let idx = usize::from(target - 0x20);
                    let cur = self.gpr[bank][idx];
                    let next = op(self, cur);
                    self.gpr[bank][idx] = next;
                    false
                } else if target == 0x00 || target == 0x08 {
                    let _ = op(self, 0);
                    false
                } else {
                    let cur = self.read_reg_direct_low(target, bus);
                    let next = op(self, cur);
                    self.write_reg_direct_low(target, next, bus)
                };
                self.post_modify_fsr(0);
                pc_mod
            }
            0x08 => {
                let target = self.fsr1;
                let pc_mod = if target >= 0x20 {
                    let bank = usize::from((self.bsr >> 4) & 1);
                    let idx = usize::from(target - 0x20);
                    let cur = self.gpr[bank][idx];
                    let next = op(self, cur);
                    self.gpr[bank][idx] = next;
                    false
                } else if target == 0x00 || target == 0x08 {
                    let _ = op(self, 0);
                    false
                } else {
                    let cur = self.read_reg_direct_low(target, bus);
                    let next = op(self, cur);
                    self.write_reg_direct_low(target, next, bus)
                };
                self.post_modify_fsr(1);
                pc_mod
            }
            _ => {
                let cur = self.read_reg_direct_low(f, bus);
                let next = op(self, cur);
                self.write_reg_direct_low(f, next, bus)
            }
        }
    }

    #[inline]
    fn write_reg_direct_low(&mut self, f: u8, val: u8, bus: &mut SunboxBus) -> bool {
        match f {
            0x00 | 0x08 => false,
            0x01 => {
                self.fsr0 = val;
                false
            }
            0x02 => {
                self.pc = (u16::from(self.pclath) << 8) | u16::from(val);
                true
            }
            0x03 => {
                self.pclath = val;
                false
            }
            0x04 => {
                self.alusta = val;
                false
            }
            0x05 => {
                self.sync_peripherals(bus);
                self.t0sta = val;
                self.recompute_next_event(bus);
                false
            }
            0x06 => {
                // Only writable bits (GLINTD bit 4); keep STKAV/TO/PD intact.
                self.cpusta = (self.cpusta & !0x10) | (val & 0x10);
                if (val & 0x10) == 0 {
                    self.recompute_next_event(bus);
                }
                false
            }
            0x07 => {
                // Lower 4 bits are IE enables; upper 4 bits are IF flags (clearable by software).
                self.intsta = val;
                self.recompute_next_event(bus);
                false
            }
            0x09 => {
                self.fsr1 = val;
                false
            }
            0x0A => {
                self.wreg = val;
                false
            }
            0x0B => {
                self.sync_peripherals(bus);
                self.tmr0 = (self.tmr0 & 0xFF00) | u16::from(val);
                self.recompute_next_event(bus);
                false
            }
            0x0C => {
                self.sync_peripherals(bus);
                self.tmr0 = (self.tmr0 & 0x00FF) | (u16::from(val) << 8);
                self.recompute_next_event(bus);
                false
            }
            0x0D => {
                self.tblptr = (self.tblptr & 0xFF00) | u16::from(val);
                false
            }
            0x0E => {
                self.tblptr = (self.tblptr & 0x00FF) | (u16::from(val) << 8);
                false
            }
            0x0F => {
                self.bsr = val;
                false
            }
            0x10..=0x17 => {
                self.write_sfr_banked(f, val, bus);
                false
            }
            0x18 => {
                self.prod = (self.prod & 0xFF00) | u16::from(val);
                false
            }
            0x19 => {
                self.prod = (self.prod & 0x00FF) | (u16::from(val) << 8);
                false
            }
            _ => {
                self.unbanked_gpr[usize::from(f - 0x1A)] = val;
                false
            }
        }
    }

    #[cold]
    #[inline(never)]
    fn write_sfr_banked(&mut self, f: u8, val: u8, bus: &mut SunboxBus) {
        let bank = self.bsr & 0x0F;
        match (bank, f) {
            (0, 0x10) => {
                self.porta = val;
                bus.on_porta_write(val);
            }
            (0, 0x11) => self.ddrb = val,
            (0, 0x12) => {
                self.portb_latch = val;
                bus.on_portb_write(self.cycles, val);
                self.recompute_next_event(bus);
            }
            (0, 0x13) => {
                self.rcsta = val;
                if (val & 0x10) == 0 {
                    // Clearing CREN clears OERR (bit 1).
                    self.rcsta &= !0x02;
                }
                self.recompute_next_event(bus);
            }
            (0, 0x15) => {
                self.txsta = (val & !0x02) | 0x02;
                if (val & 0x20) != 0 {
                    self.pir |= 0x02; // TXIF set when TXEN=1 and TX buffer empty
                    self.recompute_next_event(bus);
                }
            }
            (0, 0x16) => {
                self.txreg = val;
                if (self.txsta & 0x20) != 0 {
                    if self.midi_tx_queue.len() < 256 {
                        self.midi_tx_queue.push_back(val);
                    }
                    self.pir |= 0x02; // Ready immediately for next TX byte
                    self.recompute_next_event(bus);
                }
            }
            (0, 0x17) => self.spbrg = val,

            (1, 0x10) => self.ddrc = val,
            (1, 0x11) => self.portc = val,
            (1, 0x12) => self.ddrd = val,
            (1, 0x13) => self.portd = val,
            (1, 0x14) => self.ddre = val,
            (1, 0x15) => self.porte = val,
            (1, 0x16) => {
                // RCIF (bit 0) and TXIF (bit 1) are hardware-controlled status flags.
                self.pir = (self.pir & 0x03) | (val & !0x03);
                self.recompute_next_event(bus);
            }
            (1, 0x17) => {
                self.pie = val;
                self.recompute_next_event(bus);
            }

            (2, 0x10) => {
                self.sync_peripherals(bus);
                self.tmr1 = val;
                self.recompute_next_event(bus);
            }
            (2, 0x11) => {
                self.sync_peripherals(bus);
                self.tmr2 = val;
                self.recompute_next_event(bus);
            }
            (2, 0x12) => {
                self.sync_peripherals(bus);
                self.tmr3 = (self.tmr3 & 0xFF00) | u16::from(val);
            }
            (2, 0x13) => {
                self.sync_peripherals(bus);
                self.tmr3 = (self.tmr3 & 0x00FF) | (u16::from(val) << 8);
            }
            (2, 0x14) => {
                self.sync_peripherals(bus);
                self.pr1 = val;
                self.recompute_next_event(bus);
            }
            (2, 0x15) => {
                self.sync_peripherals(bus);
                self.pr2 = val;
                self.recompute_next_event(bus);
            }
            (2, 0x16) => self.ca1 = (self.ca1 & 0xFF00) | u16::from(val),
            (2, 0x17) => self.ca1 = (self.ca1 & 0x00FF) | (u16::from(val) << 8),

            (3, 0x10) => self.pw1dcl = val,
            (3, 0x11) => self.pw2dcl = val,
            (3, 0x12) => self.pw1dch = val,
            (3, 0x13) => self.pw2dch = val,
            (3, 0x14) => self.ca2 = (self.ca2 & 0xFF00) | u16::from(val),
            (3, 0x15) => self.ca2 = (self.ca2 & 0x00FF) | (u16::from(val) << 8),
            (3, 0x16) => {
                self.sync_peripherals(bus);
                self.tcon1 = val;
                self.recompute_next_event(bus);
            }
            (3, 0x17) => {
                self.sync_peripherals(bus);
                self.tcon2 = val;
                self.recompute_next_event(bus);
            }
            _ => {}
        }
    }

    #[inline]
    fn set_z(&mut self, val: u8) {
        if val == 0 {
            self.alusta |= 0x04;
        } else {
            self.alusta &= !0x04;
        }
    }

    #[inline]
    fn set_c(&mut self, c: bool) {
        if c {
            self.alusta |= 0x01;
        } else {
            self.alusta &= !0x01;
        }
    }

    #[inline]
    fn get_c(&self) -> u8 {
        self.alusta & 1
    }

    #[inline]
    fn update_add_flags(&mut self, a: u8, b: u8, carry_in: u8) -> u8 {
        let sum16 = u16::from(a) + u16::from(b) + u16::from(carry_in);
        let res = (sum16 & 0xFF) as u8;
        let c = sum16 > 0xFF;
        let dc = ((a & 0x0F) + (b & 0x0F) + carry_in) > 0x0F;
        let ov = (((a ^ res) & (b ^ res)) & 0x80) != 0;
        let z = res == 0;
        self.alusta = (self.alusta & 0xF0)
            | u8::from(c)
            | (u8::from(dc) << 1)
            | (u8::from(z) << 2)
            | (u8::from(ov) << 3);
        res
    }

    #[inline]
    fn update_sub_flags(&mut self, a: u8, b: u8, borrow_in: u8) -> u8 {
        // PIC17C44: C=1 means NO borrow (a >= b + borrow_in), DC=1 means no half-borrow.
        let diff = i16::from(a) - i16::from(b) - i16::from(borrow_in);
        let res = (diff & 0xFF) as u8;
        let c = diff >= 0;
        let dc = (i16::from(a & 0x0F) - i16::from(b & 0x0F) - i16::from(borrow_in)) >= 0;
        let ov = (((a ^ b) & (a ^ res)) & 0x80) != 0;
        let z = res == 0;
        self.alusta = (self.alusta & 0xF0)
            | u8::from(c)
            | (u8::from(dc) << 1)
            | (u8::from(z) << 2)
            | (u8::from(ov) << 3);
        res
    }

    /// Recomputes `next_event_cycle`: the earliest cycle at which any timer overflow,
    /// queued MIDI RX byte, active LFO serial bit, or pending unmasked interrupt can occur.
    #[inline]
    fn recompute_next_event(&mut self, bus: &SunboxBus) {
        let mut next = u64::MAX;

        // 1. TMR1:TMR2 overflow cycle
        if (self.tcon2 & 0x01) != 0 {
            if (self.tcon1 & 0x08) != 0 {
                let period = u64::from((u16::from(self.pr2) << 8) | u16::from(self.pr1));
                if period > 0 {
                    let cur = u64::from((u16::from(self.tmr2) << 8) | u16::from(self.tmr1));
                    let rem = if cur < period { period - cur } else { 1 };
                    next = next.min(self.synced_cycle.saturating_add(rem));
                }
            } else {
                let pr1 = u64::from(self.pr1).max(1);
                let cur = u64::from(self.tmr1);
                let rem = if cur < pr1 { pr1 - cur } else { 1 };
                next = next.min(self.synced_cycle.saturating_add(rem));
            }
        }

        // 2. TMR0 overflow cycle
        if let Some(shift) = self.tmr0_prescale_shift() {
            let ticks_to_ovf = 0x1_0000u64 - u64::from(self.tmr0);
            let rem = (ticks_to_ovf << shift)
                .saturating_sub(u64::from(self.tmr0_prescale_cnt))
                .max(1);
            next = next.min(self.synced_cycle.saturating_add(rem));
        }

        // 3. USART MIDI RX delivery cycle
        if !self.midi_rx_queue.is_empty() && (self.rcsta & 0x90) == 0x90 && (self.pir & 0x01) == 0 {
            next = next.min(self.next_midi_rx_cycle.max(self.synced_cycle));
        }

        // 4. LFO 1-wire serial sample cycle
        next = next.min(bus.lfo.next_serial_cycle());

        // 5. Pending unmasked interrupt must fire immediately
        if (self.cpusta & 0x10) == 0
            && ((self.intsta & 0x22) == 0x22
                || ((self.intsta & 0x08) != 0 && (self.pir & self.pie) != 0))
        {
            next = self.synced_cycle;
        }

        self.next_event_cycle = next;
    }

    /// `TMR0` prescaler shift (`T0STA<4:1>`, 1:1 to 1:256) when the timer counts instruction
    /// cycles (`T0CS`, `T0STA<5> == 1`); `None` when it counts the unconnected `T0CKI` pin.
    ///
    /// The OS writes `T0STA = 0xAA` (1:32). Its tempo table (`0x2307`/`0x240D`) confirms this:
    /// `count * BPM = 937,500 = 60 * 4 MHz / (32 * 8 ticks per beat)`.
    #[inline]
    fn tmr0_prescale_shift(&self) -> Option<u32> {
        ((self.t0sta & 0x20) != 0).then(|| u32::from(((self.t0sta >> 1) & 0x0F).min(8)))
    }

    /// Synchronizes hardware timers (`TMR0`, `TMR1:TMR2`, `TMR3`), USART RX, and LFO serial
    /// up to `self.cycles` in one exact batch, then recomputes `next_event_cycle`.
    #[inline]
    fn sync_peripherals(&mut self, bus: &mut SunboxBus) {
        let delta = self.cycles.wrapping_sub(self.synced_cycle);
        self.synced_cycle = self.cycles;

        if delta > 0 {
            // 1. TMR1:TMR2 (16-bit cascaded when TCON1<3> == 1, enabled when TCON2<0> == 1).
            if (self.tcon2 & 0x01) != 0 {
                if (self.tcon1 & 0x08) != 0 {
                    // 16-bit cascaded mode: PR2:PR1 period (`0x9C40 = 40,000` -> 100.0 Hz!).
                    let period = u64::from((u16::from(self.pr2) << 8) | u16::from(self.pr1));
                    let mut cur =
                        u64::from((u16::from(self.tmr2) << 8) | u16::from(self.tmr1)) + delta;
                    if period > 0 && cur >= period {
                        cur -= period;
                        if cur >= period {
                            cur %= period;
                        }
                        self.pir |= 0x10; // TMR2IF (bit 4)
                    }
                    self.tmr1 = (cur & 0xFF) as u8;
                    self.tmr2 = ((cur >> 8) & 0xFF) as u8;
                } else {
                    let pr1 = u64::from(self.pr1).max(1);
                    let mut next1 = u64::from(self.tmr1) + delta;
                    if next1 >= pr1 {
                        next1 %= pr1;
                        self.pir |= 0x08; // TMR1IF
                    }
                    self.tmr1 = next1 as u8;
                }
            }

            // 2. TMR3 (16-bit free-running when TCON2<2> == 1).
            if (self.tcon2 & 0x04) != 0 {
                self.tmr3 = self.tmr3.wrapping_add(delta as u16);
            }

            // 3. TMR0 (16-bit with power-of-two prescaler, internal clock only).
            if let Some(shift) = self.tmr0_prescale_shift() {
                let total = u64::from(self.tmr0_prescale_cnt) + delta;
                let ticks = total >> shift;
                self.tmr0_prescale_cnt = (total & ((1u64 << shift) - 1)) as u16;
                if ticks > 0 {
                    let sum = u64::from(self.tmr0) + ticks;
                    if sum >= 0x1_0000 {
                        self.intsta |= 0x20; // T0IF (bit 5)
                    }
                    self.tmr0 = (sum & 0xFFFF) as u16;
                }
            }
        }

        // 4. USART MIDI RX delivery at 31,250 bps (only when SPEN=1 & CREN=1 & RCIF==0).
        if (self.rcsta & 0x90) == 0x90
            && (self.pir & 0x01) == 0
            && self.cycles >= self.next_midi_rx_cycle
            && let Some(byte) = self.midi_rx_queue.pop_front()
        {
            self.rcreg = byte;
            self.pir |= 0x01; // RCIF (bit 0)
            self.next_midi_rx_cycle = self.cycles + MIDI_BYTE_CYCLES;
        }

        // 5. Advance 1-wire LFO serial receiver only when actively decoding a frame.
        if !bus.lfo.is_serial_idle() {
            bus.lfo.advance_serial(self.cycles);
        }

        self.recompute_next_event(bus);
    }

    /// Checks and dispatches pending unmasked interrupts. Returns cycles consumed (0 or 2).
    #[inline]
    fn service_interrupts(&mut self) -> u64 {
        // GLINTD (CPUSTA<4>) == 1 disables all interrupts.
        if (self.cpusta & 0x10) != 0 {
            return 0;
        }
        // Check TMR0 interrupt (`INTSTA<1>` T0IE & `INTSTA<5>` T0IF) -> vector `0x0010`.
        if (self.intsta & 0x22) == 0x22 {
            self.cpusta |= 0x10; // GLINTD = 1
            // Vectoring clears T0IF in hardware. The OS relies on it: its handler (`0x6009`,
            // `0x073F`) skips the arpeggiator clock while T0IF is still set.
            self.intsta &= !0x20;
            self.push_stack(self.pc);
            self.pc = 0x0010;
            return 2;
        }
        // Check Peripheral interrupt (`INTSTA<3>` PEIE & `(PIR & PIE) != 0`) -> vector `0x0020`.
        if (self.intsta & 0x08) != 0 && (self.pir & self.pie) != 0 {
            self.cpusta |= 0x10; // GLINTD = 1
            self.push_stack(self.pc);
            self.pc = 0x0020;
            return 2;
        }
        0
    }

    /// Executes PIC17C44 instructions until at least `target_cycles` have elapsed,
    /// using safe cycle batching so the tight inner loop runs without per-cycle timer polling.
    pub fn run_cycles(&mut self, target_cycles: u64, bus: &mut SunboxBus) {
        let end = self.cycles + target_cycles;
        while self.cycles < end {
            if self.cycles >= self.next_event_cycle {
                self.sync_peripherals(bus);
                let irq_cyc = self.service_interrupts();
                if irq_cyc > 0 {
                    self.cycles = self.cycles.wrapping_add(irq_cyc);
                    self.sync_peripherals(bus);
                    continue;
                }
            }
            // Tight cycle-batched inner loop: guaranteed zero timer overflows, MIDI RX arrivals,
            // LFO serial sample points, or unmasked interrupts until `next_event_cycle`.
            while self.cycles < end && self.cycles < self.next_event_cycle {
                let cyc = self.exec_one_instruction(bus);
                self.cycles = self.cycles.wrapping_add(cyc);
            }
        }
        if self.cycles >= self.next_event_cycle {
            self.sync_peripherals(bus);
        }
    }

    /// Executes a single PIC17C44 instruction and advances peripherals by its exact cycle count.
    pub fn step(&mut self, bus: &mut SunboxBus) -> u64 {
        if self.cycles >= self.next_event_cycle {
            self.sync_peripherals(bus);
            let irq_cyc = self.service_interrupts();
            if irq_cyc > 0 {
                self.cycles = self.cycles.wrapping_add(irq_cyc);
                self.sync_peripherals(bus);
                return irq_cyc;
            }
        }
        let cyc = self.exec_one_instruction(bus);
        self.cycles = self.cycles.wrapping_add(cyc);
        if self.cycles >= self.next_event_cycle {
            self.sync_peripherals(bus);
        }
        cyc
    }

    #[cold]
    #[inline(never)]
    fn panic_unimplemented(w: u16, instr_pc: u16) -> ! {
        panic!("PIC17C44 unimplemented opcode 0x{w:04X} at PC=0x{instr_pc:04X}");
    }

    #[cold]
    #[inline(never)]
    fn panic_unknown_byte_op(base: u8) -> ! {
        panic!("PIC17C44 unknown byte op base 0x{base:02X}");
    }

    #[cold]
    #[inline(never)]
    fn exec_daw(&mut self, d: bool, lo8: u8, bus: &mut SunboxBus) -> u64 {
        let mut lo_n = self.wreg & 0x0F;
        let mut hi_n = self.wreg >> 4;
        let mut c = (self.alusta & 1) != 0;
        let dc = (self.alusta & 2) != 0;
        if lo_n > 9 || dc {
            lo_n += 6;
            if lo_n > 0x0F {
                lo_n &= 0x0F;
                hi_n = hi_n.wrapping_add(1);
                if hi_n == 0 {
                    c = true;
                }
            }
        }
        if hi_n > 9 || c {
            hi_n = hi_n.wrapping_add(6);
            c = true;
        }
        let res = ((hi_n & 0x0F) << 4) | (lo_n & 0x0F);
        self.set_c(c);
        let mut cyc = 1u64;
        if self.write_reg(lo8, res, bus) {
            cyc = 2;
        }
        if !d {
            self.wreg = res;
        }
        cyc
    }

    /// Executes a single fetched PIC17C44 instruction (without peripheral sync).
    #[inline(always)]
    #[allow(clippy::too_many_lines)]
    fn exec_one_instruction(&mut self, bus: &mut SunboxBus) -> u64 {
        let instr_pc = self.pc;
        let w = bus.fetch_instruction(instr_pc);
        self.pc = instr_pc.wrapping_add(1);
        self.instructions = self.instructions.wrapping_add(1);

        let mut cyc = 1u64;

        // Fast-path special fixed opcodes
        if w <= 0x0005 {
            match w {
                0x0000 | 0x0003 | 0x0004 => return 1, // NOP / SLEEP / CLRWDT
                0x0002 => {
                    // RETURN
                    self.pc = self.pop_stack();
                    return 2;
                }
                0x0005 => {
                    // RETFIE
                    self.pc = self.pop_stack();
                    self.cpusta &= !0x10; // Clear GLINTD
                    self.recompute_next_event(bus);
                    return 2;
                }
                _ => {}
            }
        }

        let top3 = (w >> 13) & 7;
        let top4 = (w >> 12) & 0xF;
        let hi8 = (w >> 8) as u8;
        let lo8 = (w & 0xFF) as u8;

        match top3 {
            // GOTO k (110k kkkk kkkk kkkk): keeps PC<15:13> of current 8K page!
            0b110 => {
                self.pc = (instr_pc & 0xE000) | (w & 0x1FFF);
                cyc = 2;
            }
            // CALL k (111k kkkk kkkk kkkk): keeps PC<15:13> of current 8K page!
            0b111 => {
                self.push_stack(self.pc);
                self.pc = (instr_pc & 0xE000) | (w & 0x1FFF);
                cyc = 2;
            }
            // MOVPF p, f (010p pppp ffff ffff) — sets Z!
            0b010 => {
                let p = ((w >> 8) & 0x1F) as u8;
                let v = self.read_reg_low(p, bus);
                self.set_z(v);
                if self.write_reg(lo8, v, bus) {
                    cyc = 2;
                }
            }
            // MOVFP f, p (011p pppp ffff ffff) — flags unaffected
            0b011 => {
                let p = ((w >> 8) & 0x1F) as u8;
                let v = self.read_reg(lo8, bus);
                if self.write_reg_low(p, v, bus) {
                    cyc = 2;
                }
            }
            _ => match top4 {
                // Bit-oriented: BSF (0x80..0x87) / BCF (0x88..0x8F)
                0x8 => {
                    let b = (w >> 8) & 7;
                    let mask = 1u8 << b;
                    let is_bcf = (w & 0x0800) != 0;
                    let pc_mod =
                        self.rmw_reg(
                            lo8,
                            bus,
                            |_, cur| {
                                if is_bcf { cur & !mask } else { cur | mask }
                            },
                        );
                    if pc_mod {
                        cyc = 2;
                    }
                }
                // Bit test skip: BTFSS (0x90..0x97) / BTFSC (0x98..0x9F)
                0x9 => {
                    let b = (w >> 8) & 7;
                    let mask = 1u8 << b;
                    let is_btfsc = (w & 0x0800) != 0;
                    let v = self.read_reg(lo8, bus);
                    let bit_set = (v & mask) != 0;
                    let skip = if is_btfsc { !bit_set } else { bit_set };
                    if skip {
                        self.pc = self.pc.wrapping_add(1);
                        cyc = 2;
                    }
                }
                // Table operations (0xA0..0xAF)
                0xA => {
                    let sub = (w >> 8) & 0x0F;
                    let t = (sub >> 1) & 1; // 0 = low byte, 1 = high byte
                    let inc = (sub & 1) != 0;
                    match sub & 0x0C {
                        // TLRD t, f
                        0x0 => {
                            let byte = if t == 0 {
                                (self.tablat & 0xFF) as u8
                            } else {
                                (self.tablat >> 8) as u8
                            };
                            if self.write_reg(lo8, byte, bus) {
                                cyc = 2;
                            }
                        }
                        // TLWT t, f
                        0x4 => {
                            let byte = self.read_reg(lo8, bus);
                            if t == 0 {
                                self.tablat = (self.tablat & 0xFF00) | u16::from(byte);
                            } else {
                                self.tablat = (self.tablat & 0x00FF) | (u16::from(byte) << 8);
                            }
                        }
                        // TABLRD t, i, f
                        0x8 => {
                            let byte = if t == 0 {
                                (self.tablat & 0xFF) as u8
                            } else {
                                (self.tablat >> 8) as u8
                            };
                            let _ = self.write_reg(lo8, byte, bus);
                            self.tablat = bus.read_word(self.tblptr);
                            if inc {
                                self.tblptr = self.tblptr.wrapping_add(1);
                            }
                            cyc = 2;
                        }
                        // TABLWT t, i, f
                        0xC => {
                            let byte = self.read_reg(lo8, bus);
                            if t == 0 {
                                self.tablat = (self.tablat & 0xFF00) | u16::from(byte);
                            } else {
                                self.tablat = (self.tablat & 0x00FF) | (u16::from(byte) << 8);
                            }
                            bus.write_word(self.tblptr, self.tablat);
                            if inc {
                                self.tblptr = self.tblptr.wrapping_add(1);
                            }
                            cyc = 2;
                        }
                        _ => unreachable!(),
                    }
                }
                // Literal & control operations (0xB0..0xBF)
                0xB => match hi8 {
                    0xB0 => self.wreg = lo8,                                      // MOVLW
                    0xB1 => self.wreg = self.update_add_flags(self.wreg, lo8, 0), // ADDLW
                    0xB2 => self.wreg = self.update_sub_flags(lo8, self.wreg, 0), // SUBLW (k - W)
                    0xB3 => {
                        self.wreg |= lo8;
                        self.set_z(self.wreg);
                    }
                    0xB4 => {
                        self.wreg ^= lo8;
                        self.set_z(self.wreg);
                    }
                    0xB5 => {
                        self.wreg &= lo8;
                        self.set_z(self.wreg);
                    }
                    0xB6 => {
                        // RETLW k
                        self.wreg = lo8;
                        self.pc = self.pop_stack();
                        cyc = 2;
                    }
                    0xB7 => {
                        // LCALL k
                        self.push_stack(self.pc);
                        self.pc = (u16::from(self.pclath) << 8) | u16::from(lo8);
                        cyc = 2;
                    }
                    0xB8 => self.bsr = (self.bsr & 0xF0) | (lo8 & 0x0F), // MOVLB
                    0xBA => self.bsr = (self.bsr & 0x0F) | (lo8 & 0xF0), // MOVLR
                    0xBC => self.prod = u16::from(self.wreg) * u16::from(lo8), // MULLW
                    _ => Self::panic_unimplemented(w, instr_pc),
                },
                // Byte-oriented ALU & Compare/Mul/BTG operations (0x0000..=0x3FFF)
                0x0..=0x3 => {
                    if hi8 == 0x01 {
                        // MOVWF f
                        if self.write_reg(lo8, self.wreg, bus) {
                            cyc = 2;
                        }
                    } else if (0x38..=0x3F).contains(&hi8) {
                        // BTG f, b
                        let mask = 1u8 << (hi8 & 7);
                        if self.rmw_reg(lo8, bus, |_, cur| cur ^ mask) {
                            cyc = 2;
                        }
                    } else if (0x30..=0x34).contains(&hi8) {
                        let v = self.read_reg(lo8, bus);
                        match hi8 {
                            0x30 => {
                                // CPFSLT f (skip if f < W)
                                if v < self.wreg {
                                    self.pc = self.pc.wrapping_add(1);
                                    cyc = 2;
                                }
                            }
                            0x31 => {
                                // CPFSEQ f (skip if f == W)
                                if v == self.wreg {
                                    self.pc = self.pc.wrapping_add(1);
                                    cyc = 2;
                                }
                            }
                            0x32 => {
                                // CPFSGT f (skip if f > W)
                                if v > self.wreg {
                                    self.pc = self.pc.wrapping_add(1);
                                    cyc = 2;
                                }
                            }
                            0x33 => {
                                // TSTFSZ f (skip if f == 0)
                                if v == 0 {
                                    self.pc = self.pc.wrapping_add(1);
                                    cyc = 2;
                                }
                            }
                            0x34 => {
                                // MULWF f
                                self.prod = u16::from(self.wreg) * u16::from(v);
                            }
                            _ => unreachable!(),
                        }
                    } else {
                        let d = (hi8 & 1) != 0; // 1 -> f, 0 -> W (except s-ops 0x28..0x2F: 0 -> BOTH f and W!)
                        let base = hi8 & 0xFE;
                        match base {
                            // Dual-dest s-ops: CLRF, SETF, NEGW, DAW
                            0x28 => {
                                // CLRF f, s
                                if self.write_reg(lo8, 0, bus) {
                                    cyc = 2;
                                }
                                if !d {
                                    self.wreg = 0;
                                }
                            }
                            0x2A => {
                                // SETF f, s
                                if self.write_reg(lo8, 0xFF, bus) {
                                    cyc = 2;
                                }
                                if !d {
                                    self.wreg = 0xFF;
                                }
                            }
                            0x2C => {
                                // NEGW f, s (0 - f)
                                let mut res_out = 0u8;
                                let pc_mod = self.rmw_reg(lo8, bus, |cpu, cur| {
                                    let r = cpu.update_sub_flags(0, cur, 0);
                                    res_out = r;
                                    r
                                });
                                if !d {
                                    self.wreg = res_out;
                                }
                                if pc_mod {
                                    cyc = 2;
                                }
                            }
                            0x2E => {
                                cyc = self.exec_daw(d, lo8, bus);
                            }
                            // Standard d-bit ops (0x02..=0x26)
                            _ => {
                                cyc = self.exec_byte_d_op(base, d, lo8, bus);
                            }
                        }
                    }
                }
                _ => Self::panic_unimplemented(w, instr_pc),
            },
        }

        cyc
    }

    #[inline(always)]
    fn exec_byte_d_op(&mut self, base: u8, d_is_f: bool, f: u8, bus: &mut SunboxBus) -> u64 {
        let mut cyc = 1u64;
        let mut skip = false;

        let apply = |cpu: &mut Self, cur: u8, skip_out: &mut bool| -> u8 {
            match base {
                0x02 => {
                    // SUBWFB f, d (f - W - !C)
                    let borrow = 1 - cpu.get_c();
                    cpu.update_sub_flags(cur, cpu.wreg, borrow)
                }
                0x04 => cpu.update_sub_flags(cur, cpu.wreg, 0), // SUBWF
                0x06 => cpu.update_sub_flags(cur, 1, 0),        // DECF
                0x08 => {
                    let r = cur | cpu.wreg;
                    cpu.set_z(r);
                    r
                }
                0x0A => {
                    let r = cur & cpu.wreg;
                    cpu.set_z(r);
                    r
                }
                0x0C => {
                    let r = cur ^ cpu.wreg;
                    cpu.set_z(r);
                    r
                }
                0x0E => cpu.update_add_flags(cur, cpu.wreg, 0), // ADDWF
                0x10 => {
                    let cin = cpu.get_c();
                    cpu.update_add_flags(cur, cpu.wreg, cin) // ADDWFC
                }
                0x12 => {
                    let r = !cur;
                    cpu.set_z(r);
                    r
                }
                0x14 => cpu.update_add_flags(cur, 1, 0), // INCF
                0x16 => {
                    // DECFSZ (does NOT affect status flags!)
                    let r = cur.wrapping_sub(1);
                    if r == 0 {
                        *skip_out = true;
                    }
                    r
                }
                0x18 => {
                    // RRCF
                    let old_c = cpu.get_c();
                    cpu.set_c((cur & 1) != 0);
                    (cur >> 1) | (old_c << 7)
                }
                0x1A => {
                    // RLCF
                    let old_c = cpu.get_c();
                    cpu.set_c((cur & 0x80) != 0);
                    (cur << 1) | old_c
                }
                0x1C => cur.rotate_left(4), // SWAPF
                0x1E => {
                    // INCFSZ (no status flags)
                    let r = cur.wrapping_add(1);
                    if r == 0 {
                        *skip_out = true;
                    }
                    r
                }
                0x20 => cur.rotate_right(1), // RRNCF
                0x22 => cur.rotate_left(1),  // RLNCF
                0x24 => {
                    // INFSNZ (no status flags)
                    let r = cur.wrapping_add(1);
                    if r != 0 {
                        *skip_out = true;
                    }
                    r
                }
                0x26 => {
                    // DCFSNZ (no status flags)
                    let r = cur.wrapping_sub(1);
                    if r != 0 {
                        *skip_out = true;
                    }
                    r
                }
                _ => Self::panic_unknown_byte_op(base),
            }
        };

        if d_is_f {
            let pc_mod = self.rmw_reg(f, bus, |cpu, cur| apply(cpu, cur, &mut skip));
            if pc_mod {
                cyc = 2;
            }
        } else {
            let cur = self.read_reg(f, bus);
            let res = apply(self, cur, &mut skip);
            self.wreg = res;
        }

        if skip {
            self.pc = self.pc.wrapping_add(1);
            cyc = 2;
        }
        cyc
    }
}
