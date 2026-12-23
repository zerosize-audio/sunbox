# Sunbox

![The HOME page](docs/media/home.png)

Sunbox is a VST3 and CLAP plugin that emulates the JoMoX SunSyn. It recreates the synth's two processors (the PIC17C44 that runs the OS and the TMS320C25 that plays the wavetables), so JoMoX's own OS boots inside it and runs the voices. The analog parts, from the VCOs to the filter and VCA, are modelled. The plugin ships none of JoMoX's code: you give it the OS update from JoMoX's website, and it runs that.

It isn't finished. The digital side runs the original code, but some analog settings, such as modulation strength and filter drive, are still estimates. Expect patches to come close to the hardware rather than match it.

## Why I made it

I always wanted to own a SunSyn, but financially it was never an option for me. The synth has a lot of analog components, and I had no unit to measure, so I scaled the controls by ear rather than against a physical device.

## Install

There is no ready-made download yet, so for now you build it yourself. You need Rust 1.97 or newer:

```sh
git clone https://github.com/zerosize-audio/sunbox.git
cd sunbox
cargo xtask bundle sunbox-plugin --release    # target/bundled/sunbox.{vst3,clap}
```

Then copy the plugins to your plugin folders:

| System | VST3 | CLAP |
| --- | --- | --- |
| macOS | `~/Library/Audio/Plug-Ins/VST3` | `~/Library/Audio/Plug-Ins/CLAP` |
| Windows | `C:\Program Files\Common Files\VST3` | `C:\Program Files\Common Files\CLAP` |
| Linux | `~/.vst3` | `~/.clap` |

On macOS, `scripts/verify_gate.sh --install` runs the tests, then builds, signs and installs both plugins in one go.

## Get the OS

1. Open JoMoX's [product page](https://www.jomox.de/product_details.php?lang=2&category=2&product_id=14) and look under Downloads.
2. Download OS 2.02. The file you need is `SUNOS_202.MID`; the plugin also reads it from inside a ZIP.
3. In the plugin, click **CHOOSE SUNOS_202.MID / .ZIP** on the first screen, or on the SETUP page later on. The choice is remembered for new plugin instances too.

The OS starts in well under a second. The plugin keeps its own copy, and **OPEN DATA FOLDER** on the SETUP page shows where.

## Presets and waves

The synth starts with a set of free (CC0) waves made for this project, and no factory presets. JoMoX offers both the factory presets and the factory waveset on the same page as the OS:

- **Presets:** click **IMPORT** on the PATCHES page and pick `Sun20FactPresets.mid`. It replaces all 256 single and 128 multi presets. A file with a single patch loads into the current sound instead. **EXPORT .SYX** saves the current patch.
- **Waves:** click **LOAD WAVESET .MID / .BIN** and pick `SunSyn20WaveSet.mid`. It fills banks 1 to 7 and leaves bank 8 alone. **USE CC0 DEFAULT** brings the free waves back.

Load both: many factory presets are built on the factory waves and sound wrong without them.

The ROM page also puts your own WAV files into any wave slot, and **EXPORT .BIN ROM** saves the result.

## The editor

Each part of the synth has its own page: VCO, RCO, FILTER, ENV/LFO and ROUTING. HOME has the signal path, eight main knobs and a RANDOM button that changes the current patch by as much as you ask. ANALYZER shows the spectrum, levels and waveform.

![The ROUTING page](docs/media/routing.png)

ROUTING is where most of the synth's character comes from. Four routing elements each add two sources, multiply them by a modifier and send the result to a destination, and all of them run at audio rate. Velocity and MIDI controllers have pages of their own next to them.

Drag a knob to turn it, and hold Shift for fine steps. Double-click to type a value, or Alt-click to go back to the loaded preset's value.

Behind the pages a dim 3D model of the synth turns to frame each one. The SETUP page can turn it off.

## Good to know

- An LFO sent to the VCA without an envelope as its modifier is heard even when no key is held. The manual says the hardware does this too. In the factory bank it happens with Star Time (035) and Voxy Lady (156).
- LFO DELAY only works with KEY on, because the delay starts with the note.
- The plugin is an instrument with a stereo output. The hardware's external audio input isn't there yet, so EXT IN as a routing source is silent.
- On an Apple silicon Mac it plays four notes at about 11 times real time. The more voices sound, the more it needs, so an older machine may struggle.
- macOS on Apple silicon is where this gets played and tested. Windows and Linux builds haven't been tried, so bug reports are welcome.
- The plugin makes no network requests.

## Building

```sh
cargo test --workspace --release
cargo run --release -p sunbox-core -- --bench    # speed without a DAW
```

Tests that need JoMoX's files look for them in `private-os/`, which git ignores, and are skipped without them:

- `private-os/SUNOS_202.MID`
- `private-os/presets/Sun20FactPresets.mid`
- `private-os/waves/SunSyn20WaveSet.mid`

[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) describes the hardware and how it is emulated, including which values are measured and which are estimates. [docs/SYSEX_MAP.md](docs/SYSEX_MAP.md) covers the MIDI controllers, SysEx and patch format.

## License and credits

The code is [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE), whichever you prefer, and the built-in waves are CC0. The VST3 build links [vst3-sys](https://github.com/RustAudio/vst3-sys), which is GPL-3.0, so that applies to VST3 binaries. The VCOs use [cb-spmp](https://github.com/zerosize-audio/cb-spmp), the filter and VCA [exco](https://github.com/zerosize-audio/exco), and the editor [zerosize-ui](https://github.com/zerosize-audio/ui). Plugin framework: [nih-plug](https://github.com/robbert-vdh/nih-plug).

This is an independent project, not affiliated with or endorsed by JoMoX. JoMoX and SunSyn are trademarks of JoMoX GmbH. Please get the OS, presets and waves from JoMoX and don't redistribute them with this plugin.
