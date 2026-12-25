//! The Audio Unit. The CLAP's binary has the entry point for it too, so the
//! component is that binary with a property list of its own.

use std::io::{Error, Result};
use std::path::Path;
use std::process::Command;
use std::{env, fs};

const MANIFEST: &str = include_str!("../../crates/sunbox-plugin/Cargo.toml");

/// Puts `sunbox.component` next to the CLAP that has just been bundled.
pub fn write() -> Result<()> {
    let target = env::var_os("CARGO_TARGET_DIR").unwrap_or_else(|| "target".into());
    let bundled = Path::new(&target).join("bundled");
    let component = bundled.join("sunbox.component");
    if component.exists() {
        fs::remove_dir_all(&component)?;
    }
    let contents = component.join("Contents");
    fs::create_dir_all(contents.join("MacOS"))?;
    fs::copy(
        bundled.join("sunbox.clap/Contents/MacOS/sunbox"),
        contents.join("MacOS/sunbox"),
    )?;
    fs::write(contents.join("Info.plist"), plist(version(MANIFEST)))?;
    fs::write(contents.join("PkgInfo"), "BNDL????")?;
    let sign = ["--force", "--sign", "-"];
    let signed = Command::new("codesign")
        .args(sign)
        .arg(&component)
        .status()?;
    if !signed.success() {
        return Err(Error::other("codesign failed"));
    }
    println!("Created an AU bundle at '{}'", component.display());
    Ok(())
}

/// The version of the plugin, from its `manifest`.
fn version(manifest: &str) -> &str {
    manifest
        .lines()
        .find_map(|line| line.strip_prefix("version = \"")?.strip_suffix('"'))
        .expect("the manifest has a version")
}

/// `version` without a suffix, which these keys have no room for.
fn release(version: &str) -> &str {
    version.split('-').next().unwrap_or(version)
}

/// Audio Units count their version as 0x00MMmmpp.
fn packed(version: &str) -> u32 {
    release(version)
        .split('.')
        .map(|n| n.parse::<u8>().expect("a version like 1.2.3"))
        .fold(0, |all, n| all << 8 | u32::from(n))
}

fn plist(version: &str) -> String {
    let (release, packed) = (release(version), packed(version));
    format!(
        r#"<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
	<key>CFBundleDevelopmentRegion</key><string>English</string>
	<key>CFBundleExecutable</key><string>sunbox</string>
	<key>CFBundleIdentifier</key><string>audio.zerosize.sunbox.component</string>
	<key>CFBundleInfoDictionaryVersion</key><string>6.0</string>
	<key>CFBundleName</key><string>Sunbox</string>
	<key>CFBundlePackageType</key><string>BNDL</string>
	<key>CFBundleSignature</key><string>????</string>
	<key>CFBundleShortVersionString</key><string>{version}</string>
	<key>CFBundleVersion</key><string>{release}</string>
	<key>NSHighResolutionCapable</key><true/>
	<key>AudioComponents</key>
	<array>
		<dict>
			<key>type</key><string>aumu</string>
			<key>subtype</key><string>Snbx</string>
			<key>manufacturer</key><string>Zrsz</string>
			<key>name</key><string>Zerosize Audio: Sunbox</string>
			<key>description</key><string>Sunbox</string>
			<key>version</key><integer>{packed}</integer>
			<key>factoryFunction</key><string>GetPluginFactoryAUV2</string>
			<key>tags</key><array><string>Synthesizer</string></array>
		</dict>
	</array>
</dict>
</plist>
"#
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_component_has_the_version_of_the_plugin() {
        assert_eq!(version("name = \"x\"\nversion = \"1.2.3\"\n"), "1.2.3");
        assert!(packed(version(MANIFEST)) > 0);
    }

    #[test]
    fn the_version_is_packed_without_its_suffix() {
        assert_eq!(packed("1.2.3"), 0x01_02_03);
        assert_eq!(packed("0.2.10-beta.1"), 0x02_0A);
        let list = plist("0.2.10-beta.1");
        assert!(list.contains("<string>0.2.10</string>"));
        assert!(list.contains("<integer>522</integer>"));
    }
}
