#!/usr/bin/env bash
# Installs the built Audio Unit, runs Apple's validation for both kinds of Mac
# and resizes the editor.
set -euo pipefail
folder="$HOME/Library/Audio/Plug-Ins/Components"
mkdir -p "$folder"
rm -rf "$folder/sunbox.component"
cp -R target/bundled/sunbox.component "$folder/"
# It keeps a list of components, and would not see the new one.
killall -9 AudioComponentRegistrar || true
for arch in arm64 x86_64; do
  arch "-$arch" auval -strict -v aumu Snbx Zrsz | tee target/auval.log
  grep -q "AU VALIDATION SUCCEEDED" target/auval.log
done
clang -fobjc-arc -Wall -Wno-deprecated-declarations -framework AudioToolbox -framework Cocoa -framework CoreAudioKit \
  .github/au_resize.m -o target/au_resize
target/au_resize Snbx Zrsz
