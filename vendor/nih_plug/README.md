# NIH-plug (vendored copy)

This is `nih_plug` from nih-plug commit `de421011`, kept in this repository with two
fixes for offline rendering (e.g. Reaper VST3/CLAP exports):

- In `src/wrapper/vst3/wrapper.rs` (`IAudioProcessor::setup_processing`), update
  `current_process_mode` *before* constructing `current_buffer_config` so
  `Plugin::initialize()` receives the new `BufferConfig::process_mode` instead of the
  stale mode from the previous setup call.
- Track `ProcessData::process_mode` in `IAudioProcessor::process()` and expose
  `ProcessContext::process_mode()` (implemented for VST3 and CLAP) so plugins observe
  realtime/buffered/offline mode switches immediately even when a host changes mode
  without re-activating the plugin.

It also drops the redundant `pub(crate) use unsafe_clap_call;` in
`src/wrapper/clap/util.rs` (the macro is already in scope through `#[macro_use]`), which
newer compilers report as an unused import; CI builds with warnings as errors.

`src/event_loop/macos.rs` allows `unexpected_cfgs`: objc 0.2's `msg_send!` expands to
`cfg(feature = "cargo-clippy")`, which current compilers warn about on macOS.

`src/wrapper/vst3/{view,wrapper}.rs` allow `semicolon_in_expressions_from_non_local_macros`:
the external `vst3_com` `#[VST3]` macro emits a trailing semicolon in expression position,
which Rust 1.100 warns about.

The CLAP wrapper asks the host to read the parameter values again after it has loaded a saved
state (a fix from digicore). Without it, an Audio Unit host went on showing the old values.
