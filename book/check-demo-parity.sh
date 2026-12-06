#!/usr/bin/env bash
# Native-vs-WebAssembly parity check of the demo API (ADR 0011).
#
# Evaluates the fixed cases of crates/vg-wasm/src/parity.rs natively and in the built wasm
# package under Node, and compares every number. Run book/build-demos.sh first.
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
pkg="$root/book/src/demos/pkg"
out="$root/target/demo-parity"

[ -f "$pkg/vg_wasm_bg.wasm" ] || {
  echo "error: $pkg/vg_wasm_bg.wasm not found; run book/build-demos.sh first" >&2
  exit 1
}

mkdir -p "$out"
cargo run --quiet --release --manifest-path "$root/Cargo.toml" \
  -p vg-wasm --example parity_native > "$out/native.json"
node "$root/book/scripts/check-demo-parity.mjs" "$pkg" "$out/native.json" "$out/wasm.json"
