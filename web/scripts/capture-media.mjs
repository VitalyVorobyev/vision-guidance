#!/usr/bin/env node
/**
 * Regenerates the README media in `docs/media/`: a chart from two run logs, and short
 * looping clips of scenario runs, captured from the Studio's presentation mode (`?present=1`).
 *
 * Deterministic: the playhead is stepped through the run frame by frame, and each screenshot
 * waits for that step's camera image and a rendered 3D frame, so nothing depends on timing.
 *
 * Needs: `bun run build` (web/dist), `cargo build --release -p vg-server`, the robot meshes
 * (`scripts/fetch-robot-meshes.sh`), Playwright's Chromium (`bunx playwright install chromium`),
 * ffmpeg and libwebp's `img2webp` on PATH.
 *
 * Usage (from web/):  node scripts/capture-media.mjs [--only feedback,g7,e4,g1,e5] [--mp4]
 * MP4 copies (for a release asset; not committed) go to ../target/media/.
 *
 * Optional environment: `VG_ROBOT_ASSETS_DIR` (robot meshes elsewhere, e.g. a git worktree
 * borrowing the main checkout's `assets/robots`), `VG_CHROMIUM` (a Chromium binary when
 * Playwright's own download does not match its version).
 */

import { spawn, execFileSync } from "node:child_process";
import { mkdirSync, rmSync, statSync, existsSync, readdirSync, writeFileSync } from "node:fs";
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
  // The front page: detect, track and follow the dome on a conveyor; an occluder hides it,
  // detection stays ambiguous, then re-acquires. Slowed at the cold start and the occlusion.
  {
    id: "g7",
    query: "caption=short&scenario=g7_occlusion_reacquire",
    from: 0,
    to: 1,
    frames: 128,
    fps: 16,
    orbitDeg: 30,
    slow: [[0, 0.08], [0.49, 0.66]],
  },
  { id: "e4", query: "caption=short&scenario=e4_eye_in_hand_contour_follow", from: 0, to: 1, frames: 112, fps: 16, orbitDeg: 20 },
  { id: "g1", query: "caption=short&scenario=g1_pose_reach_nominal", from: 0, to: 0.7, frames: 96, fps: 16, orbitDeg: 20 },
  { id: "e5", query: "caption=short&scenario=e5_tilted_plane_laser", from: 0, to: 1, frames: 96, fps: 16, orbitDeg: 20 },
];
const SLOW = 4;

/** The chart: one contour, the same jump of the part, with and without camera feedback. */
const FEEDBACK = [
  { scenario: "e4_open_loop_baseline", name: "without camera feedback", colour: "#f47230" },
  { scenario: "e4_eye_in_hand_contour_follow", name: "with camera feedback", colour: "#257de0" },
];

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
  // The run is ready before the robot's meshes and the textures are: without them the first
  // pictures would show no robot.
  await page.waitForLoadState("networkidle");
  await page.waitForTimeout(1500);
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

/** Error across the edge over time, with its sign, for both runs of `FEEDBACK`, from their logs. */
async function drawFeedback() {
  const runs = [];
  for (const { scenario, name, colour } of FEEDBACK) {
    const body = JSON.stringify({ scenario });
    const r = await fetch(`${BASE}/api/run`, { method: "POST", headers: { "Content-Type": "application/json" }, body });
    if (!r.ok) throw new Error(`${scenario}: ${await r.text()}`);
    const { log, events } = await r.json();
    const points = log.steps.filter((s) => s.error).map((s) => [s.sim_time_s, s.error.cross_track_mm]);
    runs.push({ name, colour, points, jump: events[0].t_start_s });
  }
  const [W, H, L, R, T, B] = [960, 420, 56, 230, 78, 48];
  const end = Math.ceil(runs[0].points.at(-1)[0] * 2) / 2;
  const [low, top] = [-3, 4];
  const x = (s) => L + (s / end) * (W - L - R);
  const y = (mm) => H - B - ((mm - low) / (top - low)) * (H - T - B);
  const text = (px, py, s, more = "") => `<text x="${px.toFixed(1)}" y="${py.toFixed(1)}" fill="#666" font-size="15" ${more}>${s}</text>`;
  const out = [
    `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 ${W} ${H}" font-family="Helvetica, Arial, sans-serif" role="img">`,
    `<title>Error across the edge over time, with and without camera feedback</title>`,
    `<rect width="${W}" height="${H}" rx="6" fill="#fff"/>`,
    text(20, 32, "The part jumps. The robot that keeps looking returns to the edge.", 'font-weight="bold" style="fill:#191919;font-size:20px"'),
    text(20, 54, "How far the robot is beside the edge, in mm. Simulated, one run each."),
  ];
  for (let mm = low; mm <= top; mm++) {
    out.push(`<path d="M${L} ${y(mm)}H${W - R}" stroke="${mm ? "#e7e7e7" : "#8a8a8a"}"/>`, text(L - 10, y(mm) + 5, mm > 0 ? `+${mm}` : mm < 0 ? `−${-mm}` : "0", 'text-anchor="end"'));
  }
  for (let s = 0; s <= end; s++) out.push(text(x(s), H - B + 22, s ? `${s} s` : "0", 'text-anchor="middle"'));
  const { jump } = runs[0];
  out.push(
    `<path d="M${x(jump)} ${T}V${H - B}" stroke="#666" stroke-width="1.5" stroke-dasharray="6 4"/>`,
    text(x(jump) - 8, T + 14, "the part jumps", 'text-anchor="end"'),
  );
  for (const { name, colour, points } of runs) {
    const [s, mm] = points.at(-1);
    out.push(
      `<path d="M${points.map((p) => `${x(p[0]).toFixed(1)} ${y(p[1]).toFixed(1)}`).join("L")}" fill="none" stroke="${colour}" stroke-width="2.5" stroke-linejoin="round"/>`,
      `<circle cx="${x(s)}" cy="${y(mm)}" r="5" fill="${colour}" stroke="#fff" stroke-width="2"/>`,
      text(x(s) + 12, y(mm) - 2, `${Math.abs(mm).toFixed(1)} mm off`, 'style="fill:#191919" font-weight="bold"'),
      text(x(s) + 12, y(mm) + 16, name),
    );
  }
  writeFileSync(join(OUT, "feedback.svg"), [...out, "</svg>", ""].join("\n"));
  console.log("feedback: docs/media/feedback.svg");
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
  ["ffmpeg", "img2webp"].forEach(need);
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
    if (!only || only.includes("feedback")) await drawFeedback();
    const page = await browser.newPage({ viewport: VIEW, deviceScaleFactor: 1 });
    page.on("pageerror", (e) => console.error("page error:", e.message));
    for (const shot of SHOTS) {
      if (only && !only.includes(shot.id)) continue;
      await captureClip(page, shot, mp4);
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
