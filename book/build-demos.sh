#!/usr/bin/env bash
# Build the WebAssembly package behind the book's live demos and place it where mdBook
# serves it (book/src/demos/pkg/, not committed).
#
#   book/build-demos.sh && mdbook build book
#
# Needs: the wasm32-unknown-unknown Rust target and wasm-pack (CI pins 0.15.1; it downloads
# the wasm-bindgen CLI matching the version pinned in crates/vg-wasm/Cargo.toml and its own
# binaryen wasm-opt). Without this step the book still builds; the demo areas then say
# that the demo has not been built.
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
pkg="$root/book/src/demos/pkg"

command -v wasm-pack >/dev/null || {
  echo "error: wasm-pack not found (cargo install wasm-pack --version 0.15.1 --locked)" >&2
  exit 1
}

rm -rf "$pkg"
# --out-dir is relative to the crate directory.
wasm-pack build "$root/crates/vg-wasm" \
  --target web --no-pack --no-gitignore \
  --profile wasm-release \
  --out-dir ../../book/src/demos/pkg

# Only the module and the binary are served; keep the public typings as API reference.
rm -f "$pkg/vg_wasm_bg.wasm.d.ts"
# Lets Node load the ES module for the parity check (book/check-demo-parity.sh).
printf '{ "type": "module" }\n' > "$pkg/package.json"

raw=$(wc -c < "$pkg/vg_wasm_bg.wasm" | tr -d ' ')
gz=$(gzip -9 -c "$pkg/vg_wasm_bg.wasm" | wc -c | tr -d ' ')
echo "vg_wasm_bg.wasm: $raw bytes ($gz bytes gzip -9)"

# Guard against silent growth of the download. The renderer and the image processing add about
# 300 kB, so the limit also fails the build if a demo starts to link them again (ADR 0011).
limit=1600000
if [ "$raw" -gt "$limit" ]; then
  echo "error: wasm binary exceeds $limit bytes" >&2
  exit 1
fi
