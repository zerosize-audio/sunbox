#!/usr/bin/env bash
set -euo pipefail

# Release check for Sunbox:
#   1. Clean-repo BYO OS/ROM audit
#   2. Full workspace release tests
#   3. Optional Sculta strict watertight re-check
#   4. Bundle VST3 & CLAP via xtask, ad-hoc codesign on macOS, and optionally install locally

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
    if [[ -d "$VST3" && -d "$CLAP" ]]; then
      echo "==> Codesigning $VST3 and $CLAP"
      codesign --force --deep --sign - "$VST3" "$CLAP"
      codesign -v "$VST3" "$CLAP"
      if [[ "$INSTALL" -eq 1 ]]; then
        mkdir -p "$HOME/Library/Audio/Plug-Ins/VST3" "$HOME/Library/Audio/Plug-Ins/CLAP"
        rm -rf "$HOME/Library/Audio/Plug-Ins/VST3/${BUNDLE_NAME}.vst3" \
               "$HOME/Library/Audio/Plug-Ins/CLAP/${BUNDLE_NAME}.clap"
        cp -R "$VST3" "$HOME/Library/Audio/Plug-Ins/VST3/"
        cp -R "$CLAP" "$HOME/Library/Audio/Plug-Ins/CLAP/"
        codesign -v "$HOME/Library/Audio/Plug-Ins/VST3/${BUNDLE_NAME}.vst3" \
                    "$HOME/Library/Audio/Plug-Ins/CLAP/${BUNDLE_NAME}.clap"
        echo "Installed locally to ~/Library/Audio/Plug-Ins/{VST3,CLAP}/"
      fi
    fi
  fi
fi

echo "PASS: Sunbox release check succeeded."
