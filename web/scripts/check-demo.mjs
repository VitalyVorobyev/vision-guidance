#!/usr/bin/env node
/**
 * Browser test of the hosted demo: every recorded run plays, the camera image changes, and the
 * page asks no server for anything and logs no error.
 *
 * Usage (from web/):  node scripts/check-demo.mjs [URL]
 * Without a URL it serves `dist-demo/` itself from a plain file server, in a folder as on Pages.
 * Environment: `VG_CHROMIUM` (a Chromium binary), `VG_DEMO_SHOTS` (a folder for screenshots),
 * `VG_DEMO_MBIT` (a connection as slow as this).
 */

import { createReadStream, statSync } from "node:fs";
import { createServer } from "node:http";
import { dirname, extname, join, normalize, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { chromium } from "playwright";

const DIST = resolve(dirname(fileURLToPath(import.meta.url)), "..", "dist-demo");
const TYPES = { ".html": "text/html", ".js": "text/javascript", ".css": "text/css", ".json": "application/json" };

function serve() {
  const server = createServer((req, res) => {
    const path = normalize(new URL(req.url, "http://x").pathname);
    const file = join(DIST, path.replace(/^\/demo\/?/, "") || "index.html");
    if (!path.startsWith("/demo/") || !statSync(file, { throwIfNoEntry: false })?.isFile()) {
      res.writeHead(404).end();
      return;
    }
    res.writeHead(200, { "Content-Type": TYPES[extname(file)] ?? "application/octet-stream" });
    createReadStream(file).pipe(res);
  });
  return new Promise((r) => server.listen(0, "127.0.0.1", () => r(server)));
}

function check(ok, what) {
  if (!ok) throw new Error(`failed: ${what}`);
  console.log(`ok  ${what}`);
}

const given = process.argv[2];
const server = given ? null : await serve();
const url = given ?? `http://127.0.0.1:${server.address().port}/demo/`;
const browser = await chromium.launch({
  ...(process.env.VG_CHROMIUM ? { executablePath: process.env.VG_CHROMIUM } : {}),
  args: ["--enable-gpu", "--ignore-gpu-blocklist", ...(process.platform === "darwin" ? ["--use-angle=metal"] : [])],
});
try {
  const page = await browser.newPage({ viewport: { width: 1440, height: 860 } });
  const problems = [];
  page.on("pageerror", (e) => problems.push(`page error: ${e.message}`));
  page.on("console", (m) => m.type() === "error" && problems.push(`console: ${m.text()}`));
  // The browser gives up on a picture of the camera when the next one replaces it.
  const replaced = (r) => r.url().startsWith("blob:") && r.failure()?.errorText === "net::ERR_ABORTED";
  page.on("requestfailed", (r) => replaced(r) || problems.push(`request failed: ${r.failure()?.errorText} ${r.url()}`));
  page.on("response", (r) => r.status() >= 400 && problems.push(`${r.status()} ${r.url()}`));
  page.on("request", (r) => new URL(r.url()).pathname.includes("/api/") && problems.push(`asks a server: ${r.url()}`));
  if (process.env.VG_DEMO_MBIT) {
    const network = await page.context().newCDPSession(page);
    const bytes = (Number(process.env.VG_DEMO_MBIT) * 1e6) / 8;
    await network.send("Network.enable");
    await network.send("Network.emulateNetworkConditions", { offline: false, latency: 40, downloadThroughput: bytes, uploadThroughput: bytes });
  }
  await page.goto(url);
  const runs = page.getByRole("navigation", { name: "Recorded runs" }).getByRole("button");
  await runs.first().waitFor({ timeout: 30_000 });
  const n = await runs.count();
  check(n === 5, `${n} runs are offered`);
  const state = () =>
    page.evaluate(() => {
      const s = window.__vgStore.getState();
      return { run: s.runData?.run_id, asked: s.activeScenario, step: s.stepIndex, image: s.frameData?.image_url, playing: s.playing, last: (s.runData?.log.steps.length ?? 1) - 1 };
    });
  const until = (f) => page.waitForFunction(f, undefined, { timeout: 60_000 });
  for (let i = 0; i < n; i++) {
    if (i > 0) await runs.nth(i).click();
    await until(() => {
      const s = window.__vgStore.getState();
      return s.runData?.run_id === s.activeScenario && s.frameData?.run_id === s.activeScenario && s.stepIndex > 0;
    });
    const start = await state();
    check(start.playing && start.step < 100, `${start.run} starts to play by itself, with its images (step ${start.step})`);
    await until(() => window.__vgStore.getState().stepIndex > 100);
    const later = await state();
    check(later.image && later.image !== start.image, `${start.run}: the camera image changes`);
    await page.evaluate((k) => window.__vgStore.getState().setStepIndex(k), Math.round(later.last * 0.55));
    await page.waitForTimeout(400);
    check((await page.locator("canvas").count()) > 0, `${start.run}: the 3D view is there`);
    if (process.env.VG_DEMO_SHOTS) await page.screenshot({ path: join(process.env.VG_DEMO_SHOTS, `demo-${i}.png`) });
    await page.evaluate(() => window.__vgStore.getState().setPlaying(false));
  }
  await page.setViewportSize({ width: 390, height: 844 });
  await page.reload();
  await runs.first().waitFor({ timeout: 30_000 });
  await until(() => window.__vgStore.getState().stepIndex > 100);
  const image = await page.getByTestId("camera-stage").boundingBox();
  check(image && image.height > 150, `the camera image has room on a phone (${Math.round(image?.height ?? 0)} px)`);
  if (process.env.VG_DEMO_SHOTS) await page.screenshot({ path: join(process.env.VG_DEMO_SHOTS, "demo-phone.png") });
  check(problems.length === 0, `no request to a server and no error${problems.map((p) => `\n    ${p}`).join("")}`);
} finally {
  await browser.close();
  server?.close();
}
