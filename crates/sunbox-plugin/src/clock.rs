//! The MIDI clock of the synth, made from the tempo and song position of the host.

use nih_plug::prelude::Transport;

/// MIDI clocks per quarter note.
const CLOCKS_PER_BEAT: f64 = 24.0;
/// Tempo without a host that has one.
const DEFAULT_BPM: f64 = 120.0;
/// How far behind its position a clock goes out. Hosts round notes on the beat to either side of
/// it, and the arpeggiator starts with the first clock after a note.
const DELAY_SECONDS: f64 = 0.001;
/// Difference from the expected song position that counts as a jump, in clocks. Less than this is
/// rounding, or a tempo that changed within a buffer.
const JUMP: f64 = 0.5;

/// A MIDI clock that is due.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tick {
    /// Clocks since the start of the song.
    pub index: i64,
    /// Whether the song started or jumped here.
    pub starts: bool,
}

/// Counts the clocks of the song. While the song stands still it runs on at the same tempo, so
/// that the synth can be played with its arpeggiator.
#[derive(Debug, Default)]
pub struct HostClock {
    /// Song position in clocks.
    position: f64,
    per_sample: f64,
    /// Clocks that pass in [`DELAY_SECONDS`].
    delay: f64,
    /// The next clock to send.
    next: i64,
    starts: bool,
    is_playing: bool,
}

impl HostClock {
    /// Takes over the state of the host at the start of a buffer.
    pub fn follow(&mut self, transport: &Transport) {
        self.follow_song(
            transport.playing,
            transport.tempo,
            transport.pos_beats(),
            f64::from(transport.sample_rate),
        );
    }

    #[allow(clippy::cast_possible_truncation)]
    fn follow_song(
        &mut self,
        is_playing: bool,
        bpm: Option<f64>,
        beats: Option<f64>,
        sample_rate: f64,
    ) {
        let bpm = bpm
            .filter(|bpm| bpm.is_finite() && *bpm > 0.0)
            .unwrap_or(DEFAULT_BPM);
        let per_second = bpm * CLOCKS_PER_BEAT / 60.0;
        self.per_sample = per_second / sample_rate;
        self.delay = per_second * DELAY_SECONDS;

        let has_started = is_playing && !self.is_playing;
        self.is_playing = is_playing;
        let Some(position) = beats
            .filter(|beats| is_playing && beats.is_finite())
            .map(|beats| beats * CLOCKS_PER_BEAT)
        else {
            self.starts |= has_started;
            return;
        };
        if has_started || (position - self.position).abs() > JUMP {
            // A clock that the host's rounding puts just before the position is still to come.
            self.next = (position - self.per_sample).ceil() as i64;
            self.starts = true;
        }
        self.position = position;
    }

    /// Moves on by a sample, and returns the clock that is due at it.
    #[allow(clippy::cast_precision_loss)]
    pub fn tick(&mut self) -> Option<Tick> {
        let is_due = self.position - self.delay >= self.next as f64;
        self.position += self.per_sample;
        is_due.then(|| {
            let index = self.next;
            self.next += 1;
            Tick {
                index,
                starts: std::mem::take(&mut self.starts),
            }
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const RATE: f64 = 48_000.0;

    /// Plays `samples` in buffers of 512 from `beats` on; returns the clocks and their samples.
    fn play(clock: &mut HostClock, bpm: f64, beats: f64, samples: u32) -> Vec<(u32, Tick)> {
        let mut ticks = Vec::new();
        for sample in 0..samples {
            if sample.is_multiple_of(512) {
                let beats = beats + f64::from(sample) / RATE * bpm / 60.0;
                clock.follow_song(true, Some(bpm), Some(beats), RATE);
            }
            ticks.extend(clock.tick().map(|tick| (sample, tick)));
        }
        ticks
    }

    #[test]
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_precision_loss,
        clippy::cast_sign_loss
    )]
    fn clocks_follow_the_song() {
        for bpm in [47.3, 120.0, 174.0, 300.0] {
            let ticks = play(&mut HostClock::default(), bpm, 0.0, 480_000);
            assert_eq!(
                ticks[0].1,
                Tick {
                    index: 0,
                    starts: true
                }
            );
            for (i, &(sample, tick)) in (0..).zip(&ticks) {
                let due = (tick.index as f64 * 60.0 / 24.0 / bpm + DELAY_SECONDS) * RATE;
                assert_eq!(tick.index, i, "each clock once, {bpm} BPM");
                assert!(
                    (f64::from(sample) - due).abs() <= 1.5,
                    "{sample}, not {due}"
                );
                assert_eq!(tick.starts, i == 0);
            }
            assert_eq!(ticks.len(), (10.0 * bpm * 0.4).ceil() as usize);
        }
    }

    #[test]
    fn a_jump_or_loop_starts_again_at_the_new_position() {
        let mut clock = HostClock::default();
        play(&mut clock, 120.0, 0.0, 20_480);
        let looped = play(&mut clock, 120.0, 0.0, 2_048);
        assert_eq!(
            looped[0].1,
            Tick {
                index: 0,
                starts: true
            }
        );
        let off_beat = play(&mut clock, 120.0, 8.51, 2_048);
        assert_eq!(
            off_beat[0].1,
            Tick {
                index: 205,
                starts: true
            }
        );
        let pre_roll = play(&mut clock, 120.0, -1.0, 2_048);
        assert_eq!(
            pre_roll[0].1,
            Tick {
                index: -24,
                starts: true
            }
        );
    }

    #[test]
    fn a_tempo_change_loses_and_repeats_no_clock() {
        let mut clock = HostClock::default();
        let mut ticks = play(&mut clock, 90.0, 0.0, 51_200);
        let beats = 51_200.0 / RATE * 90.0 / 60.0;
        ticks.extend(play(&mut clock, 140.0, beats, 51_200));
        assert!(ticks.windows(2).all(|w| w[1].1.index == w[0].1.index + 1));
        assert!(ticks[1..].iter().all(|(_, tick)| !tick.starts));
    }

    #[test]
    fn the_clock_runs_while_the_song_stands_still() {
        let mut clock = HostClock::default();
        let mut count = 0;
        for _ in 0..100 {
            clock.follow_song(false, None, Some(4.0), RATE);
            count += (0..480).filter(|_| clock.tick().is_some()).count();
        }
        assert_eq!(count, 48, "120 BPM for a second");
        clock.follow_song(true, Some(120.0), Some(4.0), RATE);
        let first = (0..480).find_map(|_| clock.tick());
        assert_eq!(
            first,
            Some(Tick {
                index: 96,
                starts: true
            })
        );
    }
}
