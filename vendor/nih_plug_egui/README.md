# NIH-plug: egui support

This provides an adapter to create [egui](https://github.com/emilk/egui) based
GUIs with NIH-plug through
[egui-baseview](https://github.com/BillyDM/egui-baseview).

Consider using [`nih_plug_iced`](../nih_plug_iced) or
[`nih_plug_vizia`](../nih_plug_vizia) instead.


## Vendored copy

This is `nih_plug_egui` from nih-plug commit de421011, kept in this repository with two
changes for the Bluebox editor:

- `EguiState::set_requested_size` is public, so the editor's own resize grip can ask the
  host for a window size (keeping the panel's aspect ratio).
- A resize request stays pending until the host has answered (the host reads the new size
  through `Editor::size()`), and the egui window is resized in physical pixels, so the
  content fills the window on HiDPI displays.
