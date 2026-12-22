#!/usr/bin/env bash
set -euo pipefail

# Check this repository to guarantee ZERO copyrighted firmware, ROM, SysEx,
# EPROM, or vendor PDF files are tracked or staged in Git (BYO OS/ROM policy).

REPO="${1:-.}"
cd "$REPO"

if [[ ! -d .git ]]; then
  echo "Not a git repository: $REPO" >&2
  exit 1
fi

FORBIDDEN_RE='\.(sys|rom|eprom|bin|syx|hex|s19|mid|pdf)$|^private-os/'

TRACKED="$(git ls-files | grep -iE "$FORBIDDEN_RE" || true)"
STAGED="$(git diff --cached --name-only | grep -iE "$FORBIDDEN_RE" || true)"

FAIL=0
if [[ -n "$TRACKED" ]]; then
  echo "FAIL: Forbidden firmware/ROM/PDF files are tracked in git:" >&2
  echo "$TRACKED" >&2
  FAIL=1
fi
if [[ -n "$STAGED" ]]; then
  echo "FAIL: Forbidden firmware/ROM/PDF files are staged in git:" >&2
  echo "$STAGED" >&2
  FAIL=1
fi

# Also flag any tracked binary file > 5 MB outside expected 3D CAD assets (.glb) or fonts (.ttf/.otf)
LARGE="$(git ls-files | while read -r f; do
  [[ -f "$f" ]] || continue
  case "$f" in *.glb|*.ttf|*.otf|*.woff2) continue ;; esac
  sz=$(wc -c < "$f")
  if [[ "$sz" -gt 5242880 ]]; then
    echo "$f ($sz bytes)"
  fi
done)"

if [[ -n "$LARGE" ]]; then
  echo "WARN/FAIL: Unexpected large tracked file (>5 MB, possible embedded ROM):" >&2
  echo "$LARGE" >&2
  FAIL=1
fi

if [[ "$FAIL" -ne 0 ]]; then
  exit 1
fi

echo "OK: Repository is clean (zero tracked/staged firmware, ROM, SysEx, or PDF files)."
