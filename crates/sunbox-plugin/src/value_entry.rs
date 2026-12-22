//! Domain extensions on top of `zerosize_ui::entry` (from `https://github.com/zerosize-audio/ui`).
//!
//! - `zerosize_ui::Knob` already includes typed value entry and `Alt-click` reset out of the box.
//! - Custom controls (steppers, `AmountSlider` `%`, tuning/MIDI channel fields, MIDI note controls)
//!   call `zerosize_ui::entry::{is_open, open, show, read}` directly so strictly one foreground
//!   entry field exists per `egui::Context`.

use nih_plug_egui::egui;

fn norm_label(s: &str) -> String {
    s.split_whitespace()
        .collect::<Vec<_>>()
        .join(" ")
        .to_uppercase()
}

fn strip_unit(s: &str) -> &str {
    let t = s.trim();
    if let Some(x) = t.strip_suffix('%') {
        x.trim()
    } else if t.len() >= 2
        && (t[t.len() - 2..].eq_ignore_ascii_case("DB")
            || t[t.len() - 2..].eq_ignore_ascii_case("HZ"))
    {
        t[..t.len() - 2].trim()
    } else {
        t
    }
}

fn name_part(l: &str) -> &str {
    let end = l.find(|c: char| !c.is_ascii_digit()).unwrap_or(0);
    if end > 0 && end < l.len() && l.as_bytes()[end] == b' ' {
        l[end..].trim_start()
    } else {
        l
    }
}

/// General label-inverting parser extending `zerosize_ui::entry::read`:
/// strips `%`, `dB`, and `Hz`, matches full labels or the name after a leading numeric index
/// (e.g. `"10 REVERSE"`), matches nearest number (`whole`, `lead`, or `tail` -> auto-clamp),
/// and matches unique prefixes (ambiguous prefixes return `None`).
#[must_use]
pub fn read_with_units(
    text: &str,
    lo: i32,
    hi: i32,
    format: &dyn Fn(i32) -> String,
) -> Option<i32> {
    let typed = norm_label(strip_unit(text));
    if typed.is_empty() {
        return None;
    }
    let labels: Vec<(i32, String)> = (lo..=hi)
        .map(|v| (v, norm_label(strip_unit(&format(v)))))
        .collect();
    if let Some((v, _)) = labels
        .iter()
        .find(|(_, l)| *l == typed || name_part(l) == typed)
    {
        return Some(*v);
    }
    if let Ok(x) = typed.replace([' ', '+'], "").parse::<f64>()
        && x.is_finite()
    {
        let whole = |l: &str| l.trim_start_matches('+').parse::<f64>().ok();
        let tail = |l: &str| {
            let start = l
                .rfind(|c: char| !c.is_ascii_digit() && c != '-' && c != '.')
                .map_or(0, |i| i + 1);
            if start < l.len() {
                l[start..].parse::<f64>().ok()
            } else {
                None
            }
        };
        let lead = |l: &str| {
            let end = l
                .find(|c: char| !c.is_ascii_digit() && c != '.')
                .unwrap_or(l.len());
            if end > 0 && end < l.len() && l.as_bytes()[end] == b' ' {
                l[..end].parse::<f64>().ok()
            } else {
                None
            }
        };
        for read in [whole, lead, tail] {
            let nearest = labels
                .iter()
                .filter_map(|(v, l)| read(l).map(|k| (*v, (k - x).abs())))
                .min_by(|a, b| a.1.total_cmp(&b.1));
            if let Some((v, _)) = nearest {
                return Some(v);
            }
        }
        return None;
    }
    let mut starts = labels
        .iter()
        .filter(|(_, l)| l.starts_with(&typed) || name_part(l).starts_with(&typed));
    match (starts.next(), starts.next()) {
        (Some((v, _)), None) => Some(*v),
        _ => None,
    }
}

/// Standard MIDI note formatter (`60` -> `"C4"`, `0` -> `"C-1"` or `"TRACK"` when `zero_is_track`).
#[must_use]
#[allow(clippy::cast_sign_loss)]
pub fn format_midi_note(note: i32, zero_is_track: bool) -> String {
    const NAMES: [&str; 12] = [
        "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B",
    ];
    if zero_is_track && note == 0 {
        return "TRACK".to_owned();
    }
    let n = note.clamp(0, 127);
    let oct = (n / 12) - 1;
    format!("{}{}", NAMES[(n % 12) as usize], oct)
}

/// Parses MIDI note names (`C4`, `F#3`, `Bb2`, `C-1`), `TRACK`/`OFF` (when `zero_is_track`),
/// raw MIDI integers (`0..=127`, clamped), or unique label prefixes.
#[must_use]
#[allow(clippy::cast_possible_truncation)]
pub fn parse_midi_note_range(lo: i32, hi: i32, zero_is_track: bool, text: &str) -> Option<i32> {
    let typed = norm_label(text);
    if typed.is_empty() {
        return None;
    }
    if zero_is_track && (typed == "TRACK" || typed == "OFF") {
        return Some(0.clamp(lo, hi));
    }
    let bytes = typed.as_bytes();
    let base: Option<i32> = match bytes[0] {
        b'C' => Some(0),
        b'D' => Some(2),
        b'E' => Some(4),
        b'F' => Some(5),
        b'G' => Some(7),
        b'A' => Some(9),
        b'B' => Some(11),
        _ => None,
    };
    if let Some(mut semi) = base {
        let mut idx = 1usize;
        if idx < bytes.len() && bytes[idx] == b'#' {
            semi += 1;
            idx += 1;
        } else if idx < bytes.len() && bytes[idx] == b'B' {
            semi -= 1;
            idx += 1;
        }
        if idx < bytes.len()
            && let Ok(oct) = typed[idx..].trim().parse::<i32>()
        {
            let midi = (oct + 1) * 12 + semi;
            return Some(midi.clamp(lo, hi));
        }
    }
    if let Ok(x) = typed.replace(' ', "").parse::<f64>()
        && x.is_finite()
    {
        return Some((x.round() as i32).clamp(lo, hi));
    }
    zerosize_ui::entry::read(text, lo, hi, &|v| format_midi_note(v, zero_is_track))
}

/// For press-to-set controls (sliders, EQ/step bars): remembers the value from before the first
/// press of a double-click (within 0.3 s) so the double-click frame can restore it before calling
/// `zerosize_ui::entry::open(...)`.
#[must_use]
pub fn before_press(ui: &egui::Ui, resp: &egui::Response, v: i32) -> Option<i32> {
    let id = resp.id.with("zs-before-press");
    let (pressed, now) = ui.input(|i| (i.pointer.primary_pressed(), i.time));
    if pressed && resp.hovered() {
        let last = ui.memory(|m| m.data.get_temp::<(i32, f64)>(id));
        if last.is_none_or(|(_, t)| now - t > 0.3) {
            ui.memory_mut(|m| m.data.insert_temp(id, (v, now)));
        }
    }
    if resp.double_clicked() {
        ui.memory(|m| m.data.get_temp::<(i32, f64)>(id))
            .map(|(v, _)| v)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nih_plug_egui::egui::{self, Event, Key, Modifiers, PointerButton, Pos2, Rect, Vec2};
    use zerosize_ui::{Knob, entry};

    fn raw_input(time: f64, events: Vec<Event>) -> egui::RawInput {
        egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(600.0, 400.0))),
            time: Some(time),
            events,
            ..egui::RawInput::default()
        }
    }

    #[test]
    fn parses_units_indexed_enums_and_midi_notes() {
        let db = |v: i32| format!("{v:+}dB");
        assert_eq!(read_with_units("-3db", -6, 6, &db), Some(-3));
        assert_eq!(read_with_units("99", -6, 6, &db), Some(6));

        let hz = |v: i32| format!("{v} Hz");
        assert_eq!(read_with_units("442hz", 415, 466, &hz), Some(442));
        assert_eq!(read_with_units("999", 415, 466, &hz), Some(466));

        let fx = |v: i32| match v {
            0 => "01 HALL 1".to_owned(),
            1 => "02 ROOM".to_owned(),
            _ => "03 REVERSE".to_owned(),
        };
        assert_eq!(read_with_units("reverse", 0, 2, &fx), Some(2));
        assert_eq!(read_with_units("rev", 0, 2, &fx), Some(2));
        assert_eq!(read_with_units("2", 0, 2, &fx), Some(1));
        assert_eq!(read_with_units("r", 0, 2, &fx), None); // ambiguous ROOM vs REVERSE

        let curve = |v: i32| format!("CURVE {}", v + 1);
        assert_eq!(read_with_units("5", 0, 11, &curve), Some(4));
        assert_eq!(read_with_units("curve 12", 0, 11, &curve), Some(11));

        assert_eq!(parse_midi_note_range(0, 127, true, "C4"), Some(60));
        assert_eq!(parse_midi_note_range(0, 127, true, "Bb2"), Some(46));
        assert_eq!(parse_midi_note_range(0, 127, true, "F#3"), Some(54));
        assert_eq!(parse_midi_note_range(0, 127, true, "track"), Some(0));
        assert_eq!(parse_midi_note_range(0, 127, false, "200"), Some(127));
    }

    #[test]
    fn entry_bad_text_stays_open_escape_and_click_away_cancel() {
        let ctx = egui::Context::default();
        zerosize_ui::install(&ctx, crate::SUNBOX_SKIN);
        let key = egui::Id::new("test_entry");
        let rect = Rect::from_min_size(Pos2::new(100.0, 100.0), Vec2::new(80.0, 30.0));
        let parser = |t: &str| entry::read(t, 0, 127, &|v| v.to_string());

        // Open field with bad text and hit Enter -> stays open, returns None.
        entry::open(&ctx, key, "notanumber".to_owned());
        let mut committed = None;
        let _ = ctx.run(raw_input(0.0, vec![]), |c| {
            egui::CentralPanel::default().show(c, |ui| {
                committed = entry::show(ui, key, rect, &parser);
            });
        });
        assert!(entry::is_open(&ctx, key));
        assert_eq!(committed, None);

        let _ = ctx.run(
            raw_input(
                0.1,
                vec![Event::Key {
                    key: Key::Enter,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: Modifiers::NONE,
                }],
            ),
            |c| {
                egui::CentralPanel::default().show(c, |ui| {
                    committed = entry::show(ui, key, rect, &parser);
                });
            },
        );
        assert_eq!(committed, None);
        assert!(entry::is_open(&ctx, key), "bad input must stay open");

        // Escape cancels and closes immediately.
        let _ = ctx.run(
            raw_input(
                0.2,
                vec![Event::Key {
                    key: Key::Escape,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: Modifiers::NONE,
                }],
            ),
            |c| {
                egui::CentralPanel::default().show(c, |ui| {
                    committed = entry::show(ui, key, rect, &parser);
                });
            },
        );
        assert_eq!(committed, None);
        assert!(!entry::is_open(&ctx, key), "Escape must close entry");

        // Click away cancels and closes.
        entry::open(&ctx, key, "42".to_owned());
        let _ = ctx.run(raw_input(0.3, vec![]), |c| {
            egui::CentralPanel::default().show(c, |ui| {
                committed = entry::show(ui, key, rect, &parser);
            });
        });
        assert!(entry::is_open(&ctx, key));
        let _ = ctx.run(
            raw_input(
                0.4,
                vec![
                    Event::PointerMoved(Pos2::new(500.0, 350.0)),
                    Event::PointerButton {
                        pos: Pos2::new(500.0, 350.0),
                        button: PointerButton::Primary,
                        pressed: true,
                        modifiers: Modifiers::NONE,
                    },
                    Event::PointerButton {
                        pos: Pos2::new(500.0, 350.0),
                        button: PointerButton::Primary,
                        pressed: false,
                        modifiers: Modifiers::NONE,
                    },
                ],
            ),
            |c| {
                egui::CentralPanel::default().show(c, |ui| {
                    committed = entry::show(ui, key, rect, &parser);
                });
            },
        );
        assert_eq!(committed, None);
        assert!(!entry::is_open(&ctx, key), "click away must cancel entry");
    }

    #[test]
    fn knob_alt_click_resets_to_stored_value() {
        let ctx = egui::Context::default();
        zerosize_ui::install(&ctx, crate::SUNBOX_SKIN);

        let mut value = 110;
        let stored = 48;
        let mut knob_center = Pos2::ZERO;

        let _ = ctx.run(raw_input(0.0, vec![]), |c| {
            egui::CentralPanel::default().show(c, |ui| {
                let r = ui.add(
                    Knob::new(&mut value, 0..=127)
                        .label("CUTOFF")
                        .stored(stored),
                );
                knob_center = r.rect.center();
            });
        });

        let alt = Modifiers {
            alt: true,
            ..Modifiers::NONE
        };
        let mut press_in = raw_input(
            0.1,
            vec![
                Event::PointerMoved(knob_center),
                Event::PointerButton {
                    pos: knob_center,
                    button: PointerButton::Primary,
                    pressed: true,
                    modifiers: alt,
                },
            ],
        );
        press_in.modifiers = alt;
        let _ = ctx.run(press_in, |c| {
            egui::CentralPanel::default().show(c, |ui| {
                let _ = ui.add(
                    Knob::new(&mut value, 0..=127)
                        .label("CUTOFF")
                        .stored(stored),
                );
            });
        });

        let mut release_in = raw_input(
            0.15,
            vec![Event::PointerButton {
                pos: knob_center,
                button: PointerButton::Primary,
                pressed: false,
                modifiers: alt,
            }],
        );
        release_in.modifiers = alt;
        let _ = ctx.run(release_in, |c| {
            egui::CentralPanel::default().show(c, |ui| {
                let _ = ui.add(
                    Knob::new(&mut value, 0..=127)
                        .label("CUTOFF")
                        .stored(stored),
                );
            });
        });

        assert_eq!(value, stored, "Alt-click must reset Knob to stored value");
    }
}
