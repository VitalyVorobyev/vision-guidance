#!/usr/bin/env node
/**
 * Regenerates the README media in `docs/media/`: a hero still and short looping clips of
 * scenario runs, captured from the Studio's presentation mode (`?present=1`).
 *
 * Deterministic: the playhead is stepped through the run frame by frame, and each screenshot
 * waits for that step's camera image and a rendered 3D frame, so nothing depends on timing.
 *
 * Needs: `bun run build` (web/dist), `cargo build --release -p vg-server`, the robot meshes
 * (`scripts/fetch-robot-meshes.sh`), Playwright's Chromium (`bunx playwright install chromium`),
 * ffmpeg and libwebp's `img2webp` / `cwebp` on PATH.
 *
 * Usage (from web/):  node scripts/capture-media.mjs [--only hero,e1,e4,g1,g7,g7_clutter] [--mp4]
 * MP4 copies (for a release asset; not committed) go to ../target/media/.
 *
 * Optional environment: `VG_ROBOT_ASSETS_DIR` (robot meshes elsewhere, e.g. a git worktree
 * borrowing the main checkout's `assets/robots`), `VG_CHROMIUM` (a Chromium binary when
 * Playwright's own download does not match its version).
 */

import { spawn, execFileSync } from "node:child_process";
import { mkdirSync, rmSync, statSync, existsSync, readdirSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { chromium } from "playwright";

const WEB = resolve(dirname(fileURLToPath(import.meta.url)), "..");
const ROOT = resolve(WEB, "..");
const OUT = join(ROOT, "docs", "media");
const MP4_OUT = join(ROOT, "target", "media");
const TMP = join(ROOT, "target", "media-frames");
const PORT = 8799;
const BASE = `http://127.0.0.1:${PORT}`;
/** Capture size; clips are scaled down to CLIP_WIDTH. */
const VIEW = { width: 1600, height: 900 };
const CLIP_WIDTH = 960;
/** Each clip must stay under this (GitHub shows them inline; keep the README light). */
const CLIP_BUDGET_BYTES = 3 * 1024 * 1024;

/**
 * What to capture. `frames` evenly spaced playhead positions over `[from, to]` of the run,
 * played at `fps`, while the view turns `orbitDeg` about the cell. `query` is the
 * presentation URL's scenario, shape and seed. `slow`: run fractions sampled `SLOW` times
 * more densely (story beats that would otherwise flash by).
 */
const SHOTS = [
  { id: "hero", kind: "still", query: "scenario=e1_external_line_open_loop&shape=plate_with_hole", at: 0.55 },
  { id: "e1", kind: "clip", query: "scenario=e1_external_line_open_loop&shape=plate_with_hole", from: 0, to: 1, frames: 96, fps: 16, orbitDeg: 50 },
  { id: "e4", kind: "clip", query: "scenario=e4_eye_in_hand_contour_follow", from: 0, to: 1, frames: 112, fps: 16, orbitDeg: 20 },
  { id: "g1", kind: "clip", query: "scenario=g1_pose_reach_nominal", from: 0, to: 1, frames: 96, fps: 16, orbitDeg: 20 },
  // G7: detect (cold start), track and follow the dome on a conveyor; an occluder hides it,
  // detection stays ambiguous, then re-acquires. Slowed at the cold start and the occlusion.
  {
    id: "g7",
    kind: "clip",
    query: "scenario=g7_occlusion_reacquire",
    from: 0,
    to: 1,
    frames: 128,
    fps: 16,
    orbitDeg: 30,
    slow: [[0, 0.08], [0.49, 0.66]],
  },
  // G7 cluttered table: survey frame with the classical search over the whole image, the
  // brighter twin gets locked on and followed (the verdict chip says "wrong part"). Built-in
  // parts only. Slowed over the survey and its hold.
  {
    id: "g7_clutter",
    kind: "clip",
    query: "scenario=g7_clutter_classical",
    from: 0,
    to: 1,
    frames: 112,
    fps: 16,
    orbitDeg: 20,
    slow: [[0, 0.12]],
  },
];
const SLOW = 4;

/** Run fraction of clip frame `t` in [0, 1]: uniform, except `slow` windows get SLOW× the frames. */
function warp(t, slow = []) {
  const n = 1000;
  const cum = [0];
  for (let i = 0; i < n; i++) {
    const u = (i + 0.5) / n;
    cum.push(cum[i] + (slow.some(([a, b]) => u >= a && u < b) ? SLOW : 1));
  }
  const target = t * cum[n];
  let i = 0;
  while (i < n - 1 && cum[i + 1] < target) i++;
  return (i + (target - cum[i]) / (cum[i + 1] - cum[i])) / n;
}

function arg(name) {
  const i = process.argv.indexOf(name);
  return i >= 0 ? process.argv[i + 1] : undefined;
}

function need(cmd) {
  try {
    execFileSync("which", [cmd], { stdio: "ignore" });
  } catch {
    throw new Error(`${cmd} is not on PATH`);
  }
}

async function startServer() {
  const bin = join(ROOT, "target", "release", "vg-server");
  if (!existsSync(bin)) throw new Error(`build the server first: cargo build --release -p vg-server`);
  if (!existsSync(join(WEB, "dist", "index.html"))) throw new Error("build the web app first: bun run build");
  const robots = process.env.VG_ROBOT_ASSETS_DIR;
  const proc = spawn(
    bin,
    ["--port", String(PORT), "--static-dir", join(WEB, "dist"), ...(robots ? ["--robot-assets-dir", robots] : [])],
    { stdio: "ignore" },
  );
  for (let i = 0; i < 100; i++) {
    try {
      const r = await fetch(`${BASE}/api/health`);
      if (r.ok) return proc;
    } catch {
      /* not up yet */
    }
    await new Promise((r) => setTimeout(r, 100));
  }
  proc.kill();
  throw new Error("vg-server did not start");
}

/** Open presentation mode for `query` and wait for the first run and image. */
async function openRun(page, query) {
  await page.goto(`${BASE}/?present=1&${query}`);
  await page.waitForSelector('[data-present-ready="1"]', { timeout: 120_000 });
  return page.evaluate(() => window.__vgStore.getState().runData.log.steps.length);
}

/** Move the playhead to `step` and wait for its camera image and two rendered 3D frames. */
async function seek(page, step) {
  await page.evaluate((k) => window.__vgStore.getState().setStepIndex(k), step);
  await page.waitForFunction(
    (k) => {
      const s = window.__vgStore.getState();
      const f = s.frameData;
      // The viewer requests `k` snapped down to the capture stride, and the server echoes that
      // request; the image is the latest capture at or before it, which can be several steps
      // earlier (30 fps on 100 Hz is not a whole stride, and frames can be dropped).
      const want = window.__vgFrameStep(k);
      return f && f.run_id === s.runData?.run_id && !s.loadingFrame && f.requested_step_index === want;
    },
    step,
    { timeout: 60_000 },
  );
  await page.evaluate(
    () => new Promise((r) => requestAnimationFrame(() => requestAnimationFrame(() => r(undefined)))),
  );
}

function sizeOf(path) {
  return statSync(path).size;
}

async function captureStill(page, shot) {
  const steps = await openRun(page, shot.query);
  await seek(page, Math.round((steps - 1) * shot.at));
  const png = join(TMP, `${shot.id}.png`);
  await page.screenshot({ path: png });
  const out = join(OUT, `${shot.id}.webp`);
  execFileSync("cwebp", ["-quiet", "-q", "86", "-m", "6", png, "-o", out]);
  console.log(`${shot.id}: ${out} (${(sizeOf(out) / 1024).toFixed(0)} KiB)`);
}

async function captureClip(page, shot, mp4) {
  const steps = await openRun(page, shot.query);
  const dir = join(TMP, shot.id);
  rmSync(dir, { recursive: true, force: true });
  mkdirSync(dir, { recursive: true });
  for (let i = 0; i < shot.frames; i++) {
    const t = i / (shot.frames - 1);
    const u = shot.from + (shot.to - shot.from) * warp(t, shot.slow);
    // Ease the orbit in and out so the loop does not jerk at its ends.
    const az = (shot.orbitDeg ?? 0) * (0.5 - 0.5 * Math.cos(Math.PI * t));
    await page.evaluate((a) => window.__vgView.setState({ presentAzimuthDeg: a }), az);
    await seek(page, Math.round((steps - 1) * u));
    await page.screenshot({ path: join(dir, `f${String(i).padStart(4, "0")}.png`) });
  }
  // Scale down once, with a good filter, then encode.
  const small = join(dir, "s");
  mkdirSync(small);
  execFileSync("ffmpeg", [
    "-loglevel", "error", "-i", join(dir, "f%04d.png"),
    "-vf", `scale=${CLIP_WIDTH}:-2:flags=lanczos`, join(small, "s%04d.png"),
  ]);
  const frames = readdirSync(small).filter((f) => f.endsWith(".png")).sort().map((f) => join(small, f));
  const out = join(OUT, `${shot.id}.webp`);
  const delay = String(Math.round(1000 / shot.fps));
  execFileSync("img2webp", ["-loop", "0", "-lossy", "-q", "62", "-m", "5", "-d", delay, ...frames, "-o", out]);
  const bytes = sizeOf(out);
  console.log(`${shot.id}: ${out} (${(bytes / 1024).toFixed(0)} KiB, ${shot.frames} frames)`);
  if (bytes > CLIP_BUDGET_BYTES) console.warn(`  over the ${CLIP_BUDGET_BYTES / 1024 / 1024} MiB budget`);
  if (mp4) {
    mkdirSync(MP4_OUT, { recursive: true });
    const m = join(MP4_OUT, `${shot.id}.mp4`);
    execFileSync("ffmpeg", [
      "-loglevel", "error", "-y", "-framerate", String(shot.fps), "-i", join(dir, "f%04d.png"),
      "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "18", "-movflags", "+faststart", m,
    ]);
    console.log(`  ${m}`);
  }
}

async function main() {
  ["ffmpeg", "img2webp", "cwebp"].forEach(need);
  const only = arg("--only")?.split(",");
  const mp4 = process.argv.includes("--mp4");
  mkdirSync(OUT, { recursive: true });
  mkdirSync(TMP, { recursive: true });
  const server = await startServer();
  // Metal on macOS; elsewhere Chromium picks its GPU backend. SwiftShader works but is slow.
  const browser = await chromium.launch({
    ...(process.env.VG_CHROMIUM ? { executablePath: process.env.VG_CHROMIUM } : {}),
    args: ["--use-angle=metal", "--enable-gpu", "--ignore-gpu-blocklist"],
  });
  try {
    const page = await browser.newPage({ viewport: VIEW, deviceScaleFactor: 1 });
    page.on("pageerror", (e) => console.error("page error:", e.message));
    for (const shot of SHOTS) {
      if (only && !only.includes(shot.id)) continue;
      if (shot.kind === "still") await captureStill(page, shot);
      else await captureClip(page, shot, mp4);
    }
  } finally {
    await browser.close();
    server.kill();
  }
}

main().catch((e) => {
  console.error(e.message ?? e);
  process.exit(1);
});
