#!/usr/bin/env node
/**
 * Records the runs of the hosted demo into `dist-demo/data/`: starts `vg-server`, asks for each
 * run and every camera image of it, and copies the robot, the parts and the textures that the 3D
 * view needs. The server is started without `--workpiece-dir`, so no private part can get in.
 *
 * Needs: `bun run build:demo`, `cargo build --release -p vg-server`, the robot meshes
 * (`scripts/fetch-robot-meshes.sh`) and libwebp's `cwebp` on PATH.
 *
 * Usage (from web/):  node scripts/export-demo.mjs
 * Environment: `VG_ROBOT_ASSETS_DIR` (robot meshes elsewhere, e.g. from a git worktree).
 */

import { execFile, spawn } from "node:child_process";
import { cpSync, mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { availableParallelism, tmpdir } from "node:os";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { promisify } from "node:util";

const run = promisify(execFile);
const WEB = resolve(dirname(fileURLToPath(import.meta.url)), "..");
const ROOT = resolve(WEB, "..");
const DATA = join(WEB, "dist-demo", "data");
const ROBOTS = process.env.VG_ROBOT_ASSETS_DIR ?? join(ROOT, "assets", "robots");
const PORT = 8798;
const BASE = `http://127.0.0.1:${PORT}`;
/** A run that takes longer to load than this is no demo. */
const RUN_BUDGET_BYTES = 10 * 1024 * 1024;
/** Images per simulated second, at most: every step of some runs has an image of its own. */
const MAX_FPS = 25;

/** The featured runs, from the page itself so that the two cannot differ. */
const source = readFileSync(join(WEB, "src/lib/scenarioBrowser.ts"), "utf8");
const SLUGS = [...source.match(/FEATURED[^=]*= \[([^\]]*)\]/)[1].matchAll(/"(\w+)"/g)].map((m) => m[1]);

const tmp = mkdtempSync(join(tmpdir(), "vg-demo-"));

async function ask(path, body) {
  const r = await fetch(
    BASE + path,
    body && { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) },
  );
  if (!r.ok) throw new Error(`${path}: ${r.status} ${await r.text()}`);
  return r;
}
const json = async (path, body) => (await ask(path, body)).json();

/** Write `value`; a path of this computer in it is an error. Returns the size as sent. */
function write(name, value) {
  const text = JSON.stringify(value);
  if (/\/Users\/|\/home\/|privatepieces/.test(text)) throw new Error(`${name} names a folder of this computer`);
  mkdirSync(dirname(join(DATA, name)), { recursive: true });
  writeFileSync(join(DATA, name), text);
  return Buffer.byteLength(text);
}

const copied = new Map();
/** Fetch every `/api/…` file that `value` names, and give back `value` with the paths of the copies. */
async function localFiles(value) {
  const text = JSON.stringify(value);
  for (const [url] of text.matchAll(/\/api\/[^"]+\.(?:glb|png)/g)) {
    if (copied.has(url)) continue;
    const file = `files/${url.slice("/api/".length)}`;
    copied.set(url, `data/${file}`);
    mkdirSync(dirname(join(DATA, file)), { recursive: true });
    writeFileSync(join(DATA, file), Buffer.from(await (await ask(url)).arrayBuffer()));
  }
  return JSON.parse(text.replace(/\/api\/[^"]+\.(?:glb|png)/g, (url) => copied.get(url)));
}

/** In order, `n` at a time. */
async function mapLimited(items, n, f) {
  const out = new Array(items.length);
  let next = 0;
  await Promise.all(
    Array.from({ length: n }, async () => {
      while (next < items.length) {
        const i = next++;
        out[i] = await f(items[i], i);
      }
    }),
  );
  return out;
}

async function webp(png, name) {
  const from = join(tmp, `${name}.png`);
  const to = join(tmp, `${name}.webp`);
  writeFileSync(from, Buffer.from(png, "base64"));
  await run("cwebp", ["-quiet", "-q", "75", "-m", "4", from, "-o", to]);
  return readFileSync(to);
}

async function record(slug) {
  const result = await json("/api/run", { scenario: slug });
  if (!result.log.summary.success) throw new Error(`${slug} fails: ${result.log.summary.failure_reasons}`);
  const { steps } = result.log;
  const stride = Math.max(
    result.capture_stride_steps ?? 1,
    Math.round(1 / MAX_FPS / (steps[1].sim_time_s - steps[0].sim_time_s)),
  );
  const asked = Array.from({ length: Math.ceil(steps.length / stride) }, (_, i) => i * stride);
  let pictures = 0;
  for (const camera of ["eih", "ext"]) {
    const all = await mapLimited(asked, Math.min(4, availableParallelism()), async (k) => {
      const { png_base64, run_id, requested_step_index, ...frame } = await json(
        `/api/runs/${result.run_id}/frame/${k}?camera=${camera}`,
      );
      return { frame, picture: await webp(png_base64, `${slug}-${camera}-${k}`) };
    });
    const seen = new Set();
    const kept = all.filter(({ frame }) => !seen.has(frame.step_index) && seen.add(frame.step_index));
    let offset = 0;
    const frames = kept.map(({ frame, picture }) => {
      const entry = { ...frame, offset, bytes: picture.length };
      offset += picture.length;
      return entry;
    });
    pictures += offset + write(`${slug}/${camera}.json`, frames);
    writeFileSync(join(DATA, slug, `${camera}.webps`), Buffer.concat(kept.map((k) => k.picture)));
  }
  const bytes = pictures + write(`${slug}/run.json`, { ...(await localFiles(result)), run_id: slug });
  return { slug, bytes };
}

/** What the browser loads for a run, compressed as the web server sends it. */
async function loaded(slug) {
  const { gzipSync } = await import("node:zlib");
  return ["run.json", "eih.json", "ext.json", "eih.webps", "ext.webps"]
    .map((f) => readFileSync(join(DATA, slug, f)))
    .reduce((sum, b, i) => sum + (i < 3 ? gzipSync(b).length : b.length), 0);
}

async function main() {
  rmSync(DATA, { recursive: true, force: true });
  const server = spawn(
    join(ROOT, "target", "release", "vg-server"),
    ["--port", String(PORT), "--static-dir", join(WEB, "dist-demo"), "--robot-assets-dir", ROBOTS],
    { stdio: "ignore", env: { ...process.env, VG_LOCAL_WORKPIECES_DIR: undefined } },
  );
  try {
    for (let i = 0; !(await fetch(`${BASE}/api/health`).catch(() => null))?.ok; i++) {
      if (i > 100 || server.exitCode !== null) throw new Error("vg-server did not start");
      await new Promise((r) => setTimeout(r, 100));
    }
    const all = await json("/api/scenarios");
    write("scenarios.json", SLUGS.map((slug) => all.find((s) => s.slug === slug)));
    const list = await json("/api/cells");
    write("cells.json", { ...list, cells: list.cells.filter((c) => c.built_in) });
    const robot = await json("/api/robot");
    write("robot.json", { ...robot, assets_url: "data/robot/" });
    for (const { mesh } of robot.visuals) {
      mkdirSync(dirname(join(DATA, "robot", mesh)), { recursive: true });
      writeFileSync(join(DATA, "robot", mesh), Buffer.from(await (await ask(robot.assets_url + mesh)).arrayBuffer()));
    }
    cpSync(join(ROOT, "assets/robots/ur5e/LICENSE"), join(DATA, "robot", "LICENSE"));
    for (const slug of SLUGS) {
      await record(slug);
      const bytes = await loaded(slug);
      console.log(`${slug}: ${(bytes / 1024 / 1024).toFixed(2)} MiB`);
      if (bytes > RUN_BUDGET_BYTES) throw new Error(`${slug} is over the budget`);
    }
  } finally {
    server.kill();
    rmSync(tmp, { recursive: true, force: true });
  }
}

main().catch((e) => {
  console.error(e.message ?? e);
  process.exit(1);
});
