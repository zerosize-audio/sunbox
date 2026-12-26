//! The saturator behind the synth: the `SAT` page. The hardware has nothing like it.
//!
//! It is off by default, and then the synth's output passes through untouched. All variants exist
//! from the start, so switching never allocates: the new one runs silently until its delay has
//! filled, and then fades in.

use std::sync::atomic::{AtomicU32, Ordering};

use nih_plug::prelude::*;
use polysat::{Config, MidSide, Order, Params as Settings, Stereo};

/// How long a switch from one variant to another fades, in seconds.
const FADE_S: f64 = 0.01;

/// How sharply the curve bends. Higher orders have a harder knee and more harmonics.
#[derive(Enum, Clone, Copy, PartialEq, Eq, Debug)]
pub enum Knee {
    #[id = "soft"]
    Soft,
    #[id = "medium"]
    Medium,
    #[id = "hard"]
    Hard,
}

impl Knee {
    pub const ALL: [Self; 3] = [Self::Soft, Self::Medium, Self::Hard];

    #[must_use]
    pub const fn order(self) -> Order {
        match self {
            Self::Soft => Order::Three,
            Self::Medium => Order::Seven,
            Self::Hard => Order::Fifteen,
        }
    }
}

/// The knobs of one channel: of both sides in stereo, or of the mid or the side.
#[derive(Params)]
pub struct ChannelParams {
    #[id = "drive"]
    pub drive: IntParam,
    #[id = "odd"]
    pub odd: IntParam,
    #[id = "even"]
    pub even: IntParam,
    #[id = "keep_lows"]
    pub keep_lows: IntParam,
    #[id = "release"]
    pub release: IntParam,
    #[id = "mix"]
    pub mix: IntParam,
    #[id = "output"]
    pub output: IntParam,
}

impl ChannelParams {
    fn new(name: &str) -> Self {
        let knob = |label: &str, default, min, max, unit| {
            IntParam::new(
                format!("{name} {label}"),
                default,
                IntRange::Linear { min, max },
            )
            .with_unit(unit)
        };
        Self {
            drive: knob("Drive", 12, 0, 36, " dB"),
            odd: knob("Odd", 100, 0, 100, " %"),
            even: knob("Even", 0, -100, 100, " %"),
            keep_lows: knob("Keep Lows", 0, 0, 1_000, " Hz"),
            release: knob("Release", 80, 5, 500, " ms"),
            mix: knob("Mix", 100, 0, 100, " %"),
            output: knob("Output", 0, -24, 24, " dB"),
        }
    }

    #[must_use]
    pub fn settings(&self) -> Settings {
        let value = |param: &IntParam| f64::from(param.value());
        Settings {
            drive_db: value(&self.drive),
            odd: value(&self.odd) / 100.0,
            even: value(&self.even) / 200.0,
            cutoff_hz: value(&self.keep_lows),
            balance: value(&self.mix) / 100.0,
            output_db: value(&self.output),
            release_ms: value(&self.release),
            auto_level: true,
            ..Settings::default()
        }
    }
}

/// Saved with the project and open to automation, but no part of the synth's presets.
#[derive(Params)]
pub struct SaturationParams {
    #[id = "sat_on"]
    pub on: BoolParam,
    #[id = "sat_mid_side"]
    pub mid_side: BoolParam,
    /// The same for the mid and the side, so that both have the same delay.
    #[id = "sat_knee"]
    pub knee: EnumParam<Knee>,
    /// Both channels in stereo, and the mid in mid/side.
    #[nested(id_prefix = "sat", group = "Saturation")]
    pub main: ChannelParams,
    #[nested(id_prefix = "sat_side", group = "Saturation Side")]
    pub side: ChannelParams,
}

impl Default for SaturationParams {
    fn default() -> Self {
        Self {
            on: BoolParam::new("Saturation", false),
            mid_side: BoolParam::new("Saturation Mid/Side", false),
            knee: EnumParam::new("Saturation Knee", Knee::Medium),
            main: ChannelParams::new("Sat"),
            side: ChannelParams::new("Sat Side"),
        }
    }
}

impl SaturationParams {
    fn route(&self) -> Option<Route> {
        self.on.value().then(|| Route {
            knee: self.knee.value(),
            mid_side: self.mid_side.value(),
        })
    }
}

/// What the audio thread tells the `SAT` page about both channels: stereo uses the first.
#[derive(Default)]
pub struct SaturationMeters([ChannelMeters; 2]);

#[derive(Default)]
struct ChannelMeters {
    /// The peak at the input and the most that the ceiling took in dB, since the last reading.
    ///
    /// Both are never negative, so their bits are in the order of their values.
    input: AtomicU32,
    ceiling_db: AtomicU32,
    make_up_db: AtomicU32,
}

/// One reading of a channel's meters.
#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct Reading {
    pub input: f32,
    /// How far the ceiling turned the sound down.
    pub ceiling_db: f32,
    pub make_up_db: f32,
}

impl SaturationMeters {
    #[allow(clippy::cast_possible_truncation)]
    fn write(&self, channel: usize, input: f64, ceiling_db: f64, make_up_db: f64) {
        let meters = &self.0[channel];
        let bits = |x: f64| (x.max(0.0) as f32).to_bits();
        meters.input.fetch_max(bits(input), Ordering::Relaxed);
        meters
            .ceiling_db
            .fetch_max(bits(-ceiling_db), Ordering::Relaxed);
        meters
            .make_up_db
            .store((make_up_db as f32).to_bits(), Ordering::Relaxed);
    }

    /// Reads a channel and starts its peaks afresh.
    #[must_use]
    pub fn take(&self, channel: usize) -> Reading {
        let meters = &self.0[channel];
        Reading {
            input: f32::from_bits(meters.input.swap(0, Ordering::Relaxed)),
            ceiling_db: f32::from_bits(meters.ceiling_db.swap(0, Ordering::Relaxed)),
            make_up_db: f32::from_bits(meters.make_up_db.load(Ordering::Relaxed)),
        }
    }
}

/// Which of the saturators the sound goes through.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct Route {
    knee: Knee,
    mid_side: bool,
}

/// The two saturators of one knee.
struct Pair {
    stereo: Stereo,
    mid_side: MidSide,
}

/// A switch to another route. `None` is the untouched sound.
struct Switch {
    to: Option<Route>,
    /// Frames until the delay of the new route has filled.
    wait: usize,
    /// Frames that have been faded.
    faded: usize,
}

pub struct Saturation {
    sample_rate: f64,
    pairs: [Pair; 3],
    settings: [Settings; 2],
    wanted: Option<Route>,
    active: Option<Route>,
    switch: Option<Switch>,
    fade: usize,
    /// The peaks of the block so far: of the louder side, or of the mid and the side.
    peaks: [f64; 2],
}

impl Saturation {
    #[must_use]
    pub fn new(sample_rate: f64) -> Self {
        Self {
            sample_rate,
            pairs: Knee::ALL.map(|knee| {
                let config = Config {
                    order: knee.order(),
                    ..Config::new(sample_rate)
                };
                let settings = Settings::default();
                Pair {
                    stereo: Stereo::new(config, settings),
                    mid_side: MidSide::new(config, settings, settings),
                }
            }),
            settings: [Settings::default(); 2],
            wanted: None,
            active: None,
            switch: None,
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            fade: ((FADE_S * sample_rate) as usize).max(1),
            peaks: [0.0; 2],
        }
    }

    /// Prepares for a host's sample rate. The only method besides `new` that allocates.
    pub fn set_sample_rate(&mut self, sample_rate: f64) {
        if sample_rate.to_bits() != self.sample_rate.to_bits() {
            *self = Self::new(sample_rate);
        }
    }

    /// Forgets all sound and is at once where the parameters are.
    pub fn reset(&mut self, params: &SaturationParams) {
        self.follow(params);
        self.active = self.wanted;
        self.switch = None;
        self.start(self.active);
    }

    /// Takes over the parameters. Call it before every block.
    pub fn follow(&mut self, params: &SaturationParams) {
        self.wanted = params.route();
        if self.wanted.is_none() && self.active.is_none() && self.switch.is_none() {
            return;
        }
        self.settings = [params.main.settings(), params.side.settings()];
        for route in [self.active, self.switch.as_ref().and_then(|s| s.to)] {
            self.apply_settings(route);
        }
    }

    /// The delay of the route that the parameters ask for, in samples.
    #[must_use]
    #[allow(clippy::cast_possible_truncation)]
    pub fn latency(&self) -> u32 {
        self.latency_of(self.wanted) as u32
    }

    fn latency_of(&self, route: Option<Route>) -> usize {
        route.map_or(0, |route| self.pairs[route.knee as usize].stereo.latency())
    }

    fn apply_settings(&mut self, route: Option<Route>) {
        let Some(Route { knee, mid_side }) = route else {
            return;
        };
        let [main, side] = self.settings;
        let pair = &mut self.pairs[knee as usize];
        if mid_side {
            pair.mid_side.set_params(main, side);
        } else {
            pair.stereo.set_params(main);
        }
    }

    fn start(&mut self, route: Option<Route>) {
        self.apply_settings(route);
        if let Some(Route { knee, mid_side }) = route {
            let pair = &mut self.pairs[knee as usize];
            if mid_side {
                pair.mid_side.reset();
            } else {
                pair.stereo.reset();
            }
        }
    }

    fn run(&mut self, route: Option<Route>, frame: [f64; 2]) -> [f64; 2] {
        match route {
            None => frame,
            Some(Route { knee, mid_side }) => {
                let pair = &mut self.pairs[knee as usize];
                if mid_side {
                    pair.mid_side.process(frame)
                } else {
                    pair.stereo.process(frame)
                }
            }
        }
    }

    /// One frame. While the saturator is off it comes back as it was.
    #[inline]
    pub fn process(&mut self, left: f32, right: f32) -> (f32, f32) {
        if self.wanted.is_none() && self.active.is_none() && self.switch.is_none() {
            return (left, right);
        }
        self.process_on(left, right)
    }

    #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
    fn process_on(&mut self, left: f32, right: f32) -> (f32, f32) {
        // A switch that nobody has heard yet can be given up, one that fades has to finish.
        if self
            .switch
            .as_ref()
            .is_some_and(|s| s.faded == 0 && s.to != self.wanted)
        {
            self.switch = None;
        }
        if self.switch.is_none() && self.active != self.wanted {
            self.start(self.wanted);
            self.switch = Some(Switch {
                to: self.wanted,
                wait: self.latency_of(self.wanted),
                faded: 0,
            });
        }

        let frame = [f64::from(left), f64::from(right)];
        let shown = self.shown().is_some_and(|route| route.mid_side);
        let levels = if shown {
            [0.5 * (frame[0] + frame[1]), 0.5 * (frame[0] - frame[1])].map(f64::abs)
        } else {
            [frame[0].abs().max(frame[1].abs()), 0.0]
        };
        for (peak, level) in self.peaks.iter_mut().zip(levels) {
            *peak = peak.max(level);
        }

        let mut out = self.run(self.active, frame);
        if let Some(Switch { to, wait, faded }) = self.switch {
            let new = self.run(to, frame);
            if wait > 0 {
                self.switch = Some(Switch {
                    to,
                    wait: wait - 1,
                    faded,
                });
            } else {
                let faded = faded + 1;
                let part = faded as f64 / self.fade as f64;
                out = std::array::from_fn(|c| out[c] + part * (new[c] - out[c]));
                self.switch = Some(Switch { to, wait, faded });
                if faded == self.fade {
                    self.active = to;
                    self.switch = None;
                }
            }
        }
        (out[0] as f32, out[1] as f32)
    }

    /// The route whose meters the page shows: the new one during a switch.
    fn shown(&self) -> Option<Route> {
        self.switch
            .as_ref()
            .and_then(|switch| switch.to)
            .or(self.active)
    }

    /// Reports the block that has just been processed.
    pub fn write_meters(&mut self, meters: &SaturationMeters) {
        let Some(Route { knee, mid_side }) = self.shown() else {
            return;
        };
        let peaks = std::mem::take(&mut self.peaks);
        let pair = &mut self.pairs[knee as usize];
        if mid_side {
            for (i, channel) in pair.mid_side.channels().into_iter().enumerate() {
                meters.write(i, peaks[i], channel.take_ceiling_db(), channel.make_up_db());
            }
        } else {
            let (ceiling_db, make_up_db) =
                (pair.stereo.take_ceiling_db(), pair.stereo.make_up_db());
            meters.write(0, peaks[0], ceiling_db, make_up_db);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    const RATE: f64 = 48_000.0;

    fn params(on: bool, mid_side: bool, knee: Knee) -> SaturationParams {
        SaturationParams {
            on: BoolParam::new("", on),
            mid_side: BoolParam::new("", mid_side),
            knee: EnumParam::new("", knee),
            ..SaturationParams::default()
        }
    }

    #[allow(clippy::cast_possible_truncation)]
    fn frame(n: u32) -> (f32, f32) {
        let tone = |hz: f64| (0.3 * (TAU * hz * f64::from(n) / RATE).sin()) as f32;
        (tone(110.0) + tone(331.0), tone(110.0) - tone(331.0))
    }

    #[test]
    fn it_is_off_by_default_and_then_changes_nothing() {
        let params = SaturationParams::default();
        assert!(!params.on.value());
        let mut saturation = Saturation::new(RATE);
        saturation.reset(&params);
        assert_eq!(saturation.latency(), 0);
        for n in 0..5_000 {
            if n % 64 == 0 {
                saturation.follow(&params);
            }
            let (l, r) = frame(n);
            let (a, b) = saturation.process(l, r);
            assert_eq!((a.to_bits(), b.to_bits()), (l.to_bits(), r.to_bits()));
        }
    }

    #[test]
    fn the_reported_delay_is_the_real_one() {
        for rate in [44_100.0, 48_000.0, 96_000.0, 192_000.0] {
            for knee in Knee::ALL {
                for mid_side in [false, true] {
                    let mut params = params(true, mid_side, knee);
                    // Without MIX the sound is only delayed.
                    for channel in [&mut params.main, &mut params.side] {
                        channel.mix = IntParam::new("", 0, IntRange::Linear { min: 0, max: 100 });
                    }
                    let mut saturation = Saturation::new(44_100.0);
                    saturation.set_sample_rate(rate);
                    saturation.reset(&params);
                    let latency = saturation.latency();
                    assert!(latency > 0);
                    for n in 0..2_000 {
                        let (a, b) = saturation.process(frame(n).0, frame(n).1);
                        let (l, r) = n.checked_sub(latency).map_or((0.0, 0.0), frame);
                        assert!((a - l).abs() < 1e-6 && (b - r).abs() < 1e-6, "{knee:?} {n}");
                    }
                }
            }
        }
    }

    #[test]
    fn it_switches_without_a_click_and_ends_up_off() {
        let mut saturation = Saturation::new(RATE);
        saturation.reset(&SaturationParams::default());
        let steps = [
            (4_000, true, false, Knee::Medium),
            (4_000, true, true, Knee::Medium),
            (4_000, true, true, Knee::Hard),
            (4_000, false, true, Knee::Hard),
            // Changes of mind before and during a fade.
            (64, true, false, Knee::Soft),
            (1_000, false, false, Knee::Soft),
            (320, true, false, Knee::Hard),
            (4_000, false, false, Knee::Hard),
        ];
        let mut last = 0.0;
        let mut now = 0;
        for (length, on, mid_side, knee) in steps {
            let params = params(on, mid_side, knee);
            for i in 0..length {
                if i % 64 == 0 {
                    saturation.follow(&params);
                }
                let (left, right) = frame(now);
                let out = saturation.process(left, right);
                assert!(out.0.is_finite() && out.1.is_finite());
                // The dry tone moves by at most 0.018 per sample.
                assert!((out.0 - last).abs() < 0.05, "a jump at {now}");
                (now, last) = (now + 1, out.0);
            }
        }
        assert_eq!(saturation.active, None);
        assert!(saturation.switch.is_none());
        assert_eq!(saturation.process(0.3, -0.2), (0.3, -0.2));
    }

    #[test]
    fn mid_side_reaches_only_the_part_that_is_edited() {
        // No drive on the mid, all of it on the side: a mono sound must stay clean.
        let mut params = params(true, true, Knee::Medium);
        params.main.odd = IntParam::new("", 0, IntRange::Linear { min: 0, max: 100 });
        params.side.drive = IntParam::new("", 36, IntRange::Linear { min: 0, max: 36 });
        let mut saturation = Saturation::new(RATE);
        saturation.reset(&params);
        let latency = saturation.latency();
        for n in 0..5_000 {
            let mono = frame(n).0 * 0.3;
            let (a, b) = saturation.process(mono, mono);
            assert!((a - b).abs() < 1e-6);
            if n > 2 * latency {
                assert!((a - frame(n - latency).0 * 0.3).abs() < 1e-3);
            }
        }
    }

    #[test]
    fn the_meters_show_both_parts() {
        let mut saturation = Saturation::new(RATE);
        saturation.reset(&params(true, true, Knee::Medium));
        let meters = SaturationMeters::default();
        for n in 0..9_600 {
            let (l, r) = frame(n);
            // Four times the mid, and hardly any side.
            saturation.process(
                2.0 * (l + r) + 0.01 * (l - r),
                2.0 * (l + r) - 0.01 * (l - r),
            );
        }
        saturation.write_meters(&meters);
        let [mid, side] = [0, 1].map(|channel| meters.take(channel));
        assert!((mid.input - 1.2).abs() < 0.01, "{mid:?}");
        assert!((side.input - 0.006).abs() < 0.001, "{side:?}");
        assert!(mid.ceiling_db > 6.0 && side.ceiling_db == 0.0);
        assert!(mid.make_up_db > 6.0 && side.make_up_db < 1.0);
        assert!(meters.take(0).input < 1e-9, "a peak is read once");
    }
}
