//! Renders every editor page to PNG, offscreen (macOS only: it draws through CGL).

#[cfg(target_os = "macos")]
mod macos;

#[cfg(target_os = "macos")]
fn main() {
    macos::main();
}

#[cfg(not(target_os = "macos"))]
fn main() {
    eprintln!("The screenshot renderer needs macOS.");
}
