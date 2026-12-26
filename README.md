# Sunbox

[![CI](https://github.com/zerosize-audio/sunbox/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/zerosize-audio/sunbox/actions/workflows/ci.yml)

![The HOME page](docs/media/home.png)

Sunbox is a VST3 and CLAP plugin, and an Audio Unit on macOS, that emulates the JoMoX SunSyn. It recreates the synth's two processors (the PIC17C44 that runs the OS and the TMS320C25 that plays the wavetables), so JoMoX's own OS boots inside it and runs the voices. The analog parts, from the VCOs to the filter and VCA, are modelled. The plugin ships none of JoMoX's code: you give it the OS update from JoMoX's website, and it runs that.

It isn't finished. The digital side runs the original code, but some analog settings, such as modulation strength and filter drive, are still estimates. Expect patches to come close to the hardware rather than match it.

## Why I made it

I always wanted to own a SunSyn, but financially it was never an option for me. The synth has a lot of analog components, and I had no unit to measure, so I scaled the controls by ear rather than against a physical device.

## Install

The easiest way is the [Zerosize Audio manager](https://github.com/zerosize-audio/manager), which installs and updates Sunbox on macOS, Windows and Linux:

1. Download the manager from its [latest release](https://github.com/zerosize-audio/manager/releases/latest) and open it. It isn't signed, so your system warns you the first time; the manager's [README](https://github.com/zerosize-audio/manager#install) explains how to get past that.
2. Find Sunbox in the list and press **INSTALL**.

The plugins go to your own plugin folders, so you don't need administrator rights, and the manager shows when an update is out.

### By hand

The [latest release](https://github.com/zerosize-audio/sunbox/releases/latest) has a zip for each system, with the VST3, the CLAP and an `INSTALL.txt`. The one for macOS also has an Audio Unit (`sunbox.component`) for Logic Pro and GarageBand. You need only the format your DAW uses.

| System | File | Put the plugins in |
| --- | --- | --- |
| macOS 11 or newer, Apple silicon or Intel | `Sunbox-…-macos-universal.zip` | `Components` (Audio Unit), `VST3` and `CLAP` in `~/Library/Audio/Plug-Ins` |
| Windows, 64-bit | `Sunbox-…-windows-x86_64.zip` | `C:\Program Files\Common Files\VST3` and `C:\Program Files\Common Files\CLAP` |
| Linux, x86-64 | `Sunbox-…-linux-x86_64.zip` | `~/.vst3` and `~/.clap` |

You can also [build the plugins yourself](#building).

The macOS build isn't notarized. If your DAW refuses to load it, clear the download flag of the format you use:

```sh
xattr -dr com.apple.quarantine ~/Library/Audio/Plug-Ins/Components/sunbox.component
xattr -dr com.apple.quarantine ~/Library/Audio/Plug-Ins/VST3/sunbox.vst3
xattr -dr com.apple.quarantine ~/Library/Audio/Plug-Ins/CLAP/sunbox.clap
```

## Get the OS

1. Open JoMoX's [product page](https://www.jomox.de/product_details.php?lang=2&category=2&product_id=14) and look under Downloads.
2. Download OS 2.02. The file you need is `SUNOS_202.MID`; the plugin also reads it from inside a ZIP.
3. In the plugin, click **CHOOSE SUNOS_202.MID / .ZIP** on the first screen, or on the SETUP page later on. The choice is remembered for new plugin instances too.

The OS starts in well under a second. The plugin keeps its own copy, and **OPEN DATA FOLDER** on the SETUP page shows where.

## Presets and waves

The synth starts with a set of free (CC0) waves made for this project, and no factory presets. JoMoX offers both the factory presets and the factory waveset on the same page as the OS:

- **Presets:** click **IMPORT** on the PATCHES page and pick `Sun20FactPresets.mid`. It becomes a bank of 256 single and 128 multi presets.
- **Waves:** click **LOAD WAVESET .MID / .BIN** and pick `SunSyn20WaveSet.mid`. It fills banks 1 to 7 and leaves bank 8 alone. **USE CC0 DEFAULT** brings the free waves back.

Load both: many factory presets are built on the factory waves and sound wrong without them.

The ROM page also puts your own WAV files into any wave slot, and **EXPORT .BIN ROM** saves the result.

### Banks

You can keep as many banks as you like, and an import never replaces one you have. Pick several files at once if you want to. Files with a single patch are collected in a bank called SINGLES.

![The PATCHES page](docs/media/patches.png)

Click a patch to select it, and double-click it or press **LOAD** to play it. **STORE** keeps the current sound: it asks whether to replace the selected patch or add a new one to SINGLES. The arrows on HOME step through all banks in order.

**MANAGE** lists the banks, where you can open, rename, reorder, export and remove them. The banks stay on your computer and are there in every project. A project saves its sound, but a multi plays the presets of its bank, so keep the bank if you use one.

## The editor

Each part of the synth has its own page: VCO, RCO, FILTER, ENV/LFO and ROUTING. HOME has the signal path, eight main knobs and a RANDOM button that changes the current patch by as much as you ask. ANALYZER shows the spectrum, levels and waveform.

![The ROUTING page](docs/media/routing.png)

ROUTING is where most of the synth's character comes from. Four routing elements each add two sources, multiply them by a modifier and send the result to a destination, and all of them run at audio rate. Velocity and MIDI controllers have pages of their own next to them.

The filter's four poles each switch between low-pass and high-pass and have a cutoff offset of their own. MORPH fades between two such settings.

![The FILTER page](docs/media/filter.png)

ENV/LFO also has the arpeggiator, which steps in time with your DAW's tempo. An LFO with **CLK** on starts a new cycle on every note length you choose, such as each quarter note; between those points it runs at its own speed, as on the hardware.

### Saturation

The SAT page has a saturator behind the synth's output. The hardware has nothing like it, so it is off by default, and then the sound passes through untouched.

![The SAT page](docs/media/sat.png)

DRIVE sets how hard the sound hits the curve, ODD and EVEN which harmonics it adds, and KEEP LOWS leaves everything below a frequency clean. The loudness stays about the same however far you turn DRIVE: the plugin measures what the curve takes and gives it back.

**MID/SIDE** gives the middle and the sides of the stereo image a set of knobs each. The side's OUTPUT then works as a width control. Many patches are mono, and the page says so when there is no side to work on.

The settings are saved with the project and stay the same when you change the preset. While it's on, the saturator adds 3 to 4 ms of delay, which it reports to your DAW. Switching it on or off or changing KNEE changes that delay, and some DAWs interrupt the sound briefly when that happens.

### Knobs and settings

Drag a knob to turn it, and hold Shift for fine steps. Double-click to type a value, or Alt-click to go back to the loaded preset's value.

**FAST MODULATION** on the SETUP page computes routings from the oscillators and noise four times per sample. That makes strong audio-rate modulation more accurate, but such patches take up to twice the CPU. It is off by default, and the setting is kept for all projects.

Behind the pages a dim 3D model of the synth turns to frame each one. The SETUP page can turn it off.

## Good to know

- An LFO sent to the VCA without an envelope as its modifier is heard even when no key is held. The manual says the hardware does this too. In the factory bank it happens with Star Time (035) and Voxy Lady (156).
- LFO DELAY only works with KEY on, because the delay starts with the note.
- The plugin is an instrument with a stereo output. The hardware's external audio input isn't there yet, so EXT IN as a routing source is silent.
- On an Apple M4 Max it plays four notes at about 11 times real time and all eight voices at about 6 times. Intel and AMD processors haven't been measured, and an older machine may struggle.
- macOS on Apple silicon is where this gets played and tested. The Windows, Linux and Intel Mac builds pass the automatic tests and load, but nobody has played them yet, so bug reports are welcome.
- The plugin makes no network requests.

## Building

You need Rust 1.97 or newer.

```sh
git clone https://github.com/zerosize-audio/sunbox.git
cd sunbox
cargo xtask bundle sunbox-plugin --release    # target/bundled/sunbox.{vst3,clap}, plus .component on macOS
```

On Linux you also need the usual X11, Wayland and OpenGL headers:

```sh
sudo apt install libgl-dev libx11-xcb-dev libxcb1-dev libxcb-dri2-0-dev libxcb-icccm4-dev libxcb-shape0-dev libxcb-xfixes0-dev libxcursor-dev libxkbcommon-x11-dev libwayland-dev
```

On macOS, `cargo xtask bundle-universal sunbox-plugin --release` builds for both kinds of Mac, and `scripts/verify_gate.sh --install` runs the tests, then builds, signs and installs all three formats for the Mac you're on.

To run the tests and measure the speed without a DAW:

```sh
cargo test --workspace --release
cargo run --release -p sunbox-core -- --bench    # needs the OS file
```

Tests that need JoMoX's files look for them in `private-os/`, which git ignores, and are skipped without them:

- `private-os/SUNOS_202.MID`
- `private-os/presets/Sun20FactPresets.mid`
- `private-os/waves/SunSyn20WaveSet.mid`

CI doesn't have those files, so run the tests with them before you change the emulation.

To release, set the version in `crates/sunbox-plugin/Cargo.toml` and push notes for it in `docs/releases/<version>.md` to `main`. GitHub then builds all three systems, tags the commit and publishes the release. A version with a suffix, such as `0.2.0-beta.1`, becomes a pre-release.

## License and credits

The code is [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE), whichever you prefer, and the built-in waves are CC0. The libraries in `vendor/` keep their own licenses (ISC and MIT). The plugins link [vst3-sys](https://github.com/RustAudio/vst3-sys), which is GPL-3.0, and all formats come from the same binary, so the built plugins are under the GPL-3.0 as a whole. The VCOs use [cb-spmp](https://github.com/zerosize-audio/cb-spmp), the filter and VCA [exco](https://github.com/zerosize-audio/exco), the saturator [polysat](https://github.com/zerosize-audio/polysat), and the editor [zerosize-ui](https://github.com/zerosize-audio/ui). Plugin framework: [nih-plug](https://github.com/robbert-vdh/nih-plug). Audio Unit: [clap-wrapper](https://github.com/free-audio/clap-wrapper), with Apple's AudioUnitSDK.

Sunbox is an independent project. It isn't made, endorsed or supported by JoMoX, so please don't ask them for help with it. JoMoX and SunSyn are names of JoMoX El. Musikinstrumente GmbH, used here only to say what the plugin emulates. The OS, presets and waves are JoMoX's copyright: get them from JoMoX's website and don't redistribute them, with this plugin or without it. VST is a trademark of Steinberg Media Technologies GmbH.
