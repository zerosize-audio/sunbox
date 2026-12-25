//! `cargo xtask bundle` builds the plugins.

#[cfg_attr(not(target_os = "macos"), allow(dead_code))]
mod au;

fn main() -> nih_plug_xtask::Result<()> {
    nih_plug_xtask::main()?;
    #[cfg(target_os = "macos")]
    if std::env::args()
        .nth(1)
        .is_some_and(|command| command.starts_with("bundle"))
    {
        au::write()?;
    }
    Ok(())
}
