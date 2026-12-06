// Compare the WebAssembly demo API against the native results, number by number.
//
//   node check-demo-parity.mjs <pkg dir> <native.json> [<wasm.json to write>]
//
// Booleans, strings, counts and array lengths must be identical. Floating-point numbers must
// agree within TOL * max(1, |value|) (field units: mm, deg, rad/s ...). See docs/dev/adr/0011-wasm-demo-boundary.md.
import { readFileSync, writeFileSync } from "node:fs";
import { pathToFileURL } from "node:url";
import { resolve } from "node:path";

// The two targets do not agree bit for bit: Rust's libm on wasm32 and the host's libm round
// a few transcendental functions differently in the last place, and the closed loop carries
// that forward. Measured on aarch64-apple-darwin against wasm32 (Node 24): the largest
// difference over all cases is 9.1e-7 in the f64 fields (mm, deg, rad/s; wide-start PBVS) and
// 1.5e-5 px in the image features, which the log stores as f32 (one unit in the last place
// at ~200 px). The tolerances sit one to two orders above that and far below anything the
// demos show (tolerance band 1 mm / 0.5 deg, pixel noise 0.15 px).
const TOL = 1e-4; // f64 fields: absolute (field unit) or relative
const TOL_F32_PX = 1e-4; // feature pixels stored as f32
// `undamped_joint_rates` is the inverse with damping 1e-6 evaluated up to the singularity
// itself (condition number ~1e12): it is drawn as "what would happen without damping" and
// is compared with a correspondingly looser relative tolerance.
const TOL_ILL = 1e-3;

const [pkgDir, nativePath, wasmOut] = process.argv.slice(2);
if (!pkgDir || !nativePath) {
  console.error("usage: check-demo-parity.mjs <pkg dir> <native.json> [<wasm.json>]");
  process.exit(2);
}

const mod = await import(pathToFileURL(resolve(pkgDir, "vg_wasm.js")).href);
mod.initSync({ module: readFileSync(resolve(pkgDir, "vg_wasm_bg.wasm")) });

const native = JSON.parse(readFileSync(nativePath, "utf8"));
const cases = mod.parityCases();
if (cases.length !== native.length) {
  console.error(`case count differs: wasm ${cases.length}, native ${native.length}`);
  process.exit(1);
}

let maxAbs = 0;
let maxPx = 0;
let maxIll = 0;
let maxAbsWhere = "";
let numbers = 0;
let exact = 0;
const failures = [];

function compare(a, b, path) {
  if (typeof a === "number" && typeof b === "number") {
    numbers += 1;
    if (Object.is(a, b) || a === b) {
      exact += 1;
      return;
    }
    const d = Math.abs(a - b);
    const scale = Math.max(1, Math.abs(a), Math.abs(b));
    const isPixel = path.includes(".pixels[");
    const isIll = path.includes(".undamped_joint_rates[");
    if (isPixel) {
      if (d > maxPx) maxPx = d;
    } else if (isIll) {
      if (d / scale > maxIll) maxIll = d / scale;
    } else if (d / scale > maxAbs) {
      maxAbs = d / scale;
      maxAbsWhere = path;
    }
    const tol = isPixel ? TOL_F32_PX : isIll ? TOL_ILL * scale : TOL * scale;
    if (!(d <= tol)) {
      failures.push(`${path}: wasm ${a} vs native ${b}`);
    }
    return;
  }
  if (a === null || b === null || typeof a !== "object" || typeof b !== "object") {
    if (a !== b) failures.push(`${path}: wasm ${JSON.stringify(a)} vs native ${JSON.stringify(b)}`);
    return;
  }
  if (Array.isArray(a) !== Array.isArray(b)) {
    failures.push(`${path}: array/object mismatch`);
    return;
  }
  if (Array.isArray(a)) {
    if (a.length !== b.length) {
      failures.push(`${path}: length wasm ${a.length} vs native ${b.length}`);
      return;
    }
    a.forEach((v, i) => compare(v, b[i], `${path}[${i}]`));
    return;
  }
  const keys = new Set([...Object.keys(a), ...Object.keys(b)]);
  for (const k of keys) {
    if (!(k in a) || !(k in b)) {
      failures.push(`${path}.${k}: present on one side only`);
      continue;
    }
    compare(a[k], b[k], `${path}.${k}`);
  }
}

const wasmResults = [];
let wallMs = 0;
cases.forEach((c, i) => {
  if (c.name !== native[i].name) {
    failures.push(`case ${i}: name wasm ${c.name} vs native ${native[i].name}`);
    return;
  }
  const t0 = performance.now();
  const result = c.kind === "pose_reach" ? mod.poseReachRun(c.options) : mod.dlsSweep(c.options);
  wallMs += performance.now() - t0;
  // Round-trip through JSON so that both sides went through the same number formatting.
  const plain = JSON.parse(JSON.stringify(result));
  wasmResults.push({ name: c.name, result: plain });
  compare(plain, native[i].result, c.name);
});

if (wasmOut) writeFileSync(wasmOut, JSON.stringify(wasmResults));

console.log(
  `parity: ${cases.length} cases, ${numbers} numbers compared, ${exact} bit-identical, ` +
    `max |wasm - native| / max(1, |value|) = ${maxAbs.toExponential(3)}` +
    `${maxAbsWhere ? ` at ${maxAbsWhere}` : ""} (tolerance ${TOL}), ` +
    `max f32 pixel difference = ${maxPx.toExponential(3)} px (tolerance ${TOL_F32_PX}), ` +
    `max relative difference of the ill-conditioned undamped inverse = ${maxIll.toExponential(3)} ` +
    `(tolerance ${TOL_ILL}); ` +
    `wasm time ${wallMs.toFixed(0)} ms`,
);
if (failures.length > 0) {
  console.error(`parity FAILED (${failures.length} differences), first 20:`);
  for (const f of failures.slice(0, 20)) console.error("  " + f);
  process.exit(1);
}
console.log("parity OK");
