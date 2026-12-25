#!/usr/bin/env bash
set -euo pipefail

# Release check for Sunbox:
#   1. Clean-repo BYO OS/ROM audit
#   2. Full workspace release tests
#   3. Optional Sculta strict watertight re-check
#   4. Bundle VST3 & CLAP (& AU on macOS) via xtask, ad-hoc codesign on macOS, and optionally install locally

INSTALL=0
PLUGIN_CRATE="sunbox-plugin"
BUNDLE_NAME="sunbox"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --install) INSTALL=1; shift ;;
    --crate)   PLUGIN_CRATE="${2:-}"; shift 2 ;;
    --name)    BUNDLE_NAME="${2:-}"; shift 2 ;;
    *)         echo "Unknown option: $1" >&2; exit 1 ;;
  esac
done

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR/.."
"$SCRIPT_DIR/audit_clean_repo.sh" .

echo "==> Running cargo test --workspace --release"
cargo test --workspace --release

if command -v sculta >/dev/null 2>&1; then
  for sc in cad/*.sculta; do
    [[ -f "$sc" ]] || continue
    echo "==> Strict Sculta watertight check: $sc"
    sculta eval --strict --scene "$sc" >/dev/null
  done
fi

if [[ -n "$PLUGIN_CRATE" ]]; then
  echo "==> Bundling $PLUGIN_CRATE (--release)"
  cargo xtask bundle "$PLUGIN_CRATE" --release

  if [[ "$(uname -s)" == "Darwin" && -n "$BUNDLE_NAME" ]]; then
    VST3="target/bundled/${BUNDLE_NAME}.vst3"
    CLAP="target/bundled/${BUNDLE_NAME}.clap"
    AU="target/bundled/${BUNDLE_NAME}.component"
    if [[ -d "$VST3" && -d "$CLAP" && -d "$AU" ]]; then
      echo "==> Codesigning $VST3, $CLAP and $AU"
      codesign --force --deep --sign - "$VST3" "$CLAP" "$AU"
      codesign -v "$VST3" "$CLAP" "$AU"
      if [[ "$INSTALL" -eq 1 ]]; then
        PLUG_INS="$HOME/Library/Audio/Plug-Ins"
        mkdir -p "$PLUG_INS/VST3" "$PLUG_INS/CLAP" "$PLUG_INS/Components"
        rm -rf "$PLUG_INS/VST3/${BUNDLE_NAME}.vst3" \
               "$PLUG_INS/CLAP/${BUNDLE_NAME}.clap" \
               "$PLUG_INS/Components/${BUNDLE_NAME}.component"
        cp -R "$VST3" "$PLUG_INS/VST3/"
        cp -R "$CLAP" "$PLUG_INS/CLAP/"
        cp -R "$AU" "$PLUG_INS/Components/"
        codesign -v "$PLUG_INS/VST3/${BUNDLE_NAME}.vst3" \
                    "$PLUG_INS/CLAP/${BUNDLE_NAME}.clap" \
                    "$PLUG_INS/Components/${BUNDLE_NAME}.component"
        echo "Installed locally to ~/Library/Audio/Plug-Ins/{VST3,CLAP,Components}/"
      fi
    fi
  fi
fi

echo "PASS: Sunbox release check succeeded."
