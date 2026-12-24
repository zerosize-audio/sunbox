//! The patches a new instance starts from, read from the user's own OS file.
//!
//! The OS carries an initial Single and an initial Multi patch. They belong to its maker, so the
//! plugin ships neither: until an OS is known, an empty patch stands in for each.

use std::sync::{PoisonError, RwLock};

use sunbox_core::FirmwareImage;

use crate::os_files;
use crate::settings::Settings;

const SINGLE_AT: usize = 0x2D00;
const MULTI_AT: usize = 0x2E40;

#[derive(Clone, Copy)]
struct InitPatches {
    single: [u16; 64],
    multi: [u16; 34],
}

static FROM_OS: RwLock<Option<InitPatches>> = RwLock::new(None);

/// Takes the initial patches from the OS file that `settings` lead to, if there is one.
pub fn load(settings: &Settings) {
    if let Some(path) = os_files::resolve_firmware_path(settings)
        && let Ok(image) = FirmwareImage::from_file(&path)
    {
        remember(&image);
    }
}

/// Takes the initial patches from `image`.
pub fn remember(image: &FirmwareImage) {
    let patches = InitPatches {
        single: std::array::from_fn(|i| image.words[SINGLE_AT + i]),
        multi: std::array::from_fn(|i| image.words[MULTI_AT + i]),
    };
    *FROM_OS.write().unwrap_or_else(PoisonError::into_inner) = Some(patches);
}

/// Whether the patches come from an OS rather than being the empty stand-ins.
#[must_use]
pub fn is_known() -> bool {
    get().is_some()
}

/// The initial Single patch.
#[must_use]
pub fn single() -> [u16; 64] {
    get().map_or_else(empty_single, |p| p.single)
}

/// The initial Multi patch.
#[must_use]
pub fn multi() -> [u16; 34] {
    get().map_or([0; 34], |p| p.multi)
}

/// All values at zero, all four routings off and the noise pink, as in a new patch.
fn empty_single() -> [u16; 64] {
    let mut words = [0; 64];
    words[0x24] = 0xFF8F;
    words
}

fn get() -> Option<InitPatches> {
    // Tests run side by side: with a local OS, they all see its patches from the start.
    #[cfg(test)]
    {
        static LOCAL_OS: std::sync::Once = std::sync::Once::new();
        LOCAL_OS.call_once(|| {
            if let Some(path) = sunbox_core::discover_local_firmware() {
                remember(&FirmwareImage::from_file(&path).expect("the local OS file is valid"));
            }
        });
    }
    *FROM_OS.read().unwrap_or_else(PoisonError::into_inner)
}
