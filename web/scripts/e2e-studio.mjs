#!/usr/bin/env node
/**
 * Browser smoke test of the Studio (backlog C3): starts `vg-server` on the built web app,
 * runs one contour showcase (E1), one G7 showcase and the three cluttered G7 showcases (the
 * Understand stage: strip cell, verdict chip, survey proposals on the image; for the frozen
 * real-model proposals of `g7_clutter_learned` also the model's provenance and licence badge),
 * and the occluded static-camera showcase (G8: scrubbed to where the robot hides the part, the
 * Detect · Track · Guide strip with its "hidden by robot" chip, the static camera's image and the
 * Live tab's truth-scored mask rows, which no other showcase shows),
 * and checks that the 3D canvas, the camera image and the timeline plots render without console
 * errors. A last check runs one G7 showcase live (backlog F33): the budget readout appears while steps
 * stream in, the camera image and the status strip are up, the step count advances, and the run ends
 * as a normal replayable run.
 *
 * Then it chooses a cell from a cell folder that it writes itself: a bench with a larger table must
 * run, a file with an error must be listed with its message, an edited file must be reported, and the
 * way back to the cell of the scenario must work. Last, two tabs save a scenario each, and both are kept.
 *
 * Needs: `bun run build` (web/dist), `cargo build --release -p vg-server`, and Playwright's
 * Chromium (`bunx playwright install chromium`). The UR5e meshes are optional: without them the
 * 3D view shows its simplified-arm fallback, which still counts as rendered.
 *
 * Usage (from web/):  bun run test:e2e
 * Environment: `VG_E2E_PORT` (default 8802), `VG_ROBOT_ASSETS_DIR`, `VG_CHROMIUM` (a Chromium
 * binary when Playwright's own download does not match its version), `VG_E2E_SHOTS` (a
 * directory: screenshots of the survey frame and the strip of the learned-proposal run, and of
 * the page, the static camera and the strip of the G8 run while the part is hidden).
 */

import { spawn } from "node:child_process";
import { cpSync, existsSync, mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { chromium } from "playwright";

const WEB = resolve(dirname(fileURLToPath(import.meta.url)), "..");
const ROOT = resolve(WEB, "..");
const PORT = Number(process.env.VG_E2E_PORT ?? 8802);
const BASE = `http://127.0.0.1:${PORT}`;

/** What to run and what its timeline must show (a title of one of its plot cards). */
const SHOWCASES = [
  { slug: "e1_external_line_open_loop", plot: "Cross-track error" },
  { slug: "g7_dome_conveyor_wobble", plot: "Follow error at the workpiece", strip: true },
  // Cluttered scenes: the strip gains Understand and the run's verdict (the search alone does not choose between two equal parts).
  { slug: "g7_clutter_classical", plot: "Follow error at the workpiece", strip: true, verdict: "ambiguous" },
  { slug: "g7_clutter_proposals", plot: "Follow error at the workpiece", strip: true, verdict: "right part" },
  // Frozen proposals of a real model: the Understand cell names the model and shows its licence.
  {
    slug: "g7_clutter_learned",
    plot: "Follow error at the workpiece",
    strip: true,
    verdict: "right part",
    provenance: {
      provider: "sam2.1_hiera_tiny_grid+dinov3_vits16_teach_match",
      version: "sam2.1-hiera-tiny@de431c4",
      licence: "DINOv3 License",
    },
  },
  // G8: a static camera guides the tool; at the end the plate the robot holds hides the part.
  {
    slug: "g8_static_guide_occluded",
    plot: "Tool error to the goal",
    strip: true,
    hidden: { step: 600, trackedStep: 150, resolution: [1920, 1200] },
  },
];

/** A cell folder: the robots and the cell of the repository, and two edited copies of that cell. */
function writeCells() {
  const dir = mkdtempSync(join(tmpdir(), "vg-e2e-cells-"));
  cpSync(join(ROOT, "assets", "robots"), join(dir, "robots"), { recursive: true });
  mkdirSync(join(dir, "cells"));
  const bench = JSON.parse(readFileSync(join(ROOT, "assets", "cells", "ur5e-bench.json"), "utf8"));
  const write = (name, table) =>
    writeFileSync(join(dir, "cells", `${name}.json`), JSON.stringify({ ...bench, table_size_m: table }));
  write("wide-table", [0.9, 0.7]);
  write("no-table", [0.9, -0.7]);
  return { dir, write };
}

async function startServer(cellDir) {
  const bin = join(ROOT, "target", "release", "vg-server");
  if (!existsSync(bin)) throw new Error("build the server first: cargo build --release -p vg-server");
  if (!existsSync(join(WEB, "dist", "index.html"))) throw new Error("build the web app first: bun run build");
  const robots = process.env.VG_ROBOT_ASSETS_DIR;
  const proc = spawn(
    bin,
    ["--port", String(PORT), "--static-dir", join(WEB, "dist"), "--cell-dir", cellDir, ...(robots ? ["--robot-assets-dir", robots] : [])],
    { stdio: "ignore", cwd: ROOT },
  );
  for (let i = 0; i < 100; i++) {
    try {
      if ((await fetch(`${BASE}/api/health`)).ok) return proc;
    } catch {
      /* not up yet */
    }
    await new Promise((r) => setTimeout(r, 100));
  }
  proc.kill();
  throw new Error("vg-server did not start");
}

/** Open the scenario browser, run `slug`, and wait until that run is on screen. */
async function runShowcase(page, slug) {
  await page.getByTitle("Browse scenarios").click();
  await page.locator(`[data-slug="${slug}"]`).click();
  await page.waitForFunction((s) => document.body.innerText.includes(`Scenario\n${s}\n`), slug, {
    timeout: 120_000,
  });
  await page.waitForSelector('button:has-text("Running")', { state: "detached", timeout: 120_000 });
  await page.waitForSelector('img[src^="data:image/png"]', { timeout: 120_000 });
  await page.waitForTimeout(1500);
}

/**
 * At the survey frame (step 0), the Understand cell must name the frozen proposals' model and
 * version and carry the licence badge; optionally screenshot the survey frame and the strip.
 */
async function checkProvenance(page, slug, provenance) {
  const failures = [];
  await page.getByLabel("Back to start").click();
  await page.waitForTimeout(800);
  const strip = page.getByTestId("g7-status-strip");
  const text = (await strip.textContent()) ?? "";
  if (!text.includes(provenance.provider)) failures.push(`Understand cell lacks the provider (${text})`);
  if (!text.includes(provenance.version)) failures.push(`Understand cell lacks the model version (${text})`);
  if (!text.includes(provenance.licence)) failures.push(`Understand cell lacks the licence badge (${text})`);
  const shots = process.env.VG_E2E_SHOTS;
  if (shots) {
    // Fold the camera inset so it covers neither the survey frame nor the strip.
    const fold = page.getByLabel("Fold the inset");
    if ((await fold.count()) > 0) await fold.first().click();
    await page.waitForTimeout(300);
    await page.locator('img[src^="data:image/png"]').first().locator("..").screenshot({
      path: join(shots, `${slug}_survey.png`),
    });
    await strip.screenshot({ path: join(shots, `${slug}_strip.png`) });
  }
  return failures;
}

/** The budget readout's text, or "" while it is not on screen. */
const budgetText = (page) =>
  page
    .getByTestId("live-budget")
    .innerText({ timeout: 500 })
    .catch(() => "");

/** `N` of the readout's "N / total" step counter. */
const liveSteps = async (page) => Number((await budgetText(page)).match(/(\d+) \/ \d+/)?.[1] ?? -1);

/**
 * Run the showcase on screen live: the budget readout must appear with its parts, the steps must
 * advance with the 3D view, camera image and strip up, and the run must end as a normal run
 * (verdict badge, frames served from the cache, Run live available again).
 */
async function checkLive(page, slug) {
  const failures = [];
  await page.getByRole("button", { name: "Run live" }).click();
  try {
    await page.getByTestId("live-budget").waitFor({ timeout: 30_000 });
  } catch {
    return ["budget readout did not appear after Run live"];
  }
  // Wait for the first steps, then see them advance while the run is still going.
  await page.waitForFunction(
    () => /(\d+) \/ \d+/.test(document.querySelector('[data-testid="live-budget"]')?.innerText ?? ""),
    null,
    { timeout: 30_000 },
  );
  await page.waitForTimeout(1500);
  const a = await liveSteps(page);
  await page.waitForTimeout(1000);
  const b = await liveSteps(page);
  const mid = await budgetText(page);
  if (!(a > 0 && b > a)) failures.push(`steps did not advance while live (${a} -> ${b})`);
  if (!/Live/.test(mid)) failures.push(`readout is not in the Live state: ${mid}`);
  for (const part of ["RTF", "over budget", "worst", "not HIL"])
    if (!mid.includes(part)) failures.push(`readout lacks "${part}": ${mid}`);
  if (!(await page.getByTestId("live-budget-bar").isVisible())) failures.push("budget bar not visible");
  if (!(await page.getByTestId("g7-status-strip").isVisible())) failures.push("status strip not shown while live");
  const img = await page.evaluate(() => {
    const i = document.querySelector('img[src^="data:image/png"]');
    return i ? [i.naturalWidth, i.naturalHeight] : null;
  });
  if (!img || img[0] < 64) failures.push(`no tracker image while live (${JSON.stringify(img)})`);
  const canvas = await page.locator("canvas").first().boundingBox();
  if (!canvas || canvas.width < 100) failures.push("3D canvas missing while live");
  const shots = process.env.VG_E2E_SHOTS;
  if (shots) await page.screenshot({ path: join(shots, `${slug}_live.png`) });
  console.log(`     live readout: ${mid.replace(/\s+/g, " ")}`);

  try {
    await page.waitForFunction(
      () => /Done/.test(document.querySelector('[data-testid="live-budget"]')?.innerText ?? ""),
      null,
      { timeout: 60_000 },
    );
  } catch {
    failures.push(`live run did not finish: ${await budgetText(page)}`);
    return failures;
  }
  const end = await budgetText(page);
  console.log(`     live done:    ${end.replace(/\s+/g, " ")}`);
  // Replayable: the verdict is back, the cached run serves frames, and a new live run can start.
  await page.waitForSelector('img[src^="data:image/png"]', { timeout: 30_000 });
  await page.getByLabel("Back to start").click();
  await page.waitForTimeout(800);
  if ((await page.getByText(/Gate (passed|failed)/).count()) === 0) failures.push("no verdict after the live run ended");
  const after = await page.evaluate(() => {
    const i = document.querySelector('img[src^="data:image/png"]');
    return i ? [i.naturalWidth, i.naturalHeight] : null;
  });
  if (!after || after[0] < 64) failures.push("no frame from the cached run after done");
  if (await page.getByRole("button", { name: "Run live" }).isDisabled()) failures.push("Run live stays disabled after done");
  return failures;
}

/**
 * G8: scrub to a step where the robot hides the part. The strip must read Detect · Track ·
 * Guide with the "hidden by robot" chip, and the main image must be the static camera's;
 * optionally screenshot the page, the camera stage and the strip.
 */
async function checkHidden(page, slug, hidden) {
  const failures = [];
  const shots = process.env.VG_E2E_SHOTS;
  const seek = async (step) => {
    await page.getByLabel("Timeline position (simulation step)").fill(String(step));
    await page
      .waitForFunction(
        (s) => [...document.querySelectorAll("span")].some((e) => e.textContent?.startsWith(`step ${s} ·`)),
        step,
        { timeout: 60_000 },
      )
      .catch(() => failures.push(`the camera never showed step ${step}`));
    await page.waitForTimeout(800);
  };
  // Before the robot arrives: the part in view, the fit and the predicted robot apart.
  if (shots && hidden.trackedStep != null) {
    await seek(hidden.trackedStep);
    await page.getByTestId("camera-stage").screenshot({ path: join(shots, `${slug}_tracked_static_camera.png`) });
  }
  await seek(hidden.step);
  const strip = page.getByTestId("g7-status-strip");
  const text = (await strip.textContent()) ?? "";
  if (!text.includes("Guide")) failures.push(`strip lacks the Guide phase (${text})`);
  if (text.includes("Follow")) failures.push(`strip still says Follow (${text})`);
  // The Track cell's tag: the runner's blind reason, visible (not cut off by a narrow strip).
  const tag = page.getByTestId("g8-hidden-by-robot");
  const reason = (await tag.textContent({ timeout: 1000 }).catch(() => null)) ?? "";
  if (reason !== "occluded by robot") failures.push(`hidden-by-robot tag "${reason}"`);
  else if (!(await tag.isVisible())) failures.push("hidden-by-robot tag not visible");
  else {
    const [t, v] = await Promise.all([tag.boundingBox(), page.getByTestId("camera-stage").boundingBox()]);
    if (t && v && t.x + t.width > v.x) failures.push("hidden-by-robot tag runs under the camera view");
  }
  // The Live tab's mask-vs-truth rows: a percentage each, computed by the runner.
  for (const id of ["g8-mask-recall", "g8-over-masked"]) {
    const row = (await page.getByTestId(id).textContent({ timeout: 1000 }).catch(() => null)) ?? "";
    if (!/\d+\.\d %$/.test(row)) failures.push(`${id} row "${row}"`);
  }
  // The hidden-at-end row of a current log is scored on truth, and says so.
  const atEnd = (await page.getByTestId("g8-hidden-at-end").textContent({ timeout: 1000 }).catch(() => null)) ?? "";
  if (!atEnd.startsWith("Hidden at the end (truth)")) failures.push(`hidden-at-end row "${atEnd}"`);
  const sizes = await page.evaluate(() =>
    [...document.querySelectorAll('img[src^="data:image/png"]')].map((i) => [i.naturalWidth, i.naturalHeight]),
  );
  const [w, h] = hidden.resolution;
  if (!sizes.some(([iw, ih]) => iw === w && ih === h)) failures.push(`no ${w}×${h} static camera image (${JSON.stringify(sizes)})`);
  if (shots) {
    await page.screenshot({ path: join(shots, `${slug}_hidden_page.png`) });
    await page.getByTestId("camera-stage").screenshot({ path: join(shots, `${slug}_hidden_static_camera.png`) });
    await strip.screenshot({ path: join(shots, `${slug}_hidden_strip.png`) });
  }
  return failures;
}

/** Choose a cell of the folder, edit its file, and go back to the one of the scenario. */
async function checkCells(page, cells) {
  const failures = [];
  const button = page.getByTitle("Choose the robot cell");
  const onScreen = (name) =>
    page
      // The status bar names the cell of the run on screen, the toolbar the chosen one.
      .waitForFunction((n) => document.body.innerText.match(/Scenario\n\S+\n\W*Cell\n(\S+)\n/)?.[1] === n, name, {
        timeout: 120_000,
      })
      .catch(() => failures.push(`no run in the cell ${name}`));
  await button.click();
  const message = page.getByText("table_size_m[1]: must be between");
  await message.waitFor({ timeout: 10_000 }).catch(() => failures.push("the error of no-table is not listed"));
  if ((await page.getByRole("option", { name: "no-table" }).count()) > 0) failures.push("a cell with an error can be chosen");
  await page.getByRole("option", { name: "wide-table" }).click();
  await onScreen("wide-table");
  // One line that opens the list of the unused values.
  const unused = page.locator("details", { hasText: "of the cell file not used in this run" }).first();
  const entry = unused.locator("li").first();
  if (await entry.isVisible().catch(() => false)) failures.push("the unused values are open from the start");
  await unused.locator("summary").click({ timeout: 10_000 }).catch(() => failures.push("the notes about the cell are missing"));
  if (!(await entry.isVisible().catch(() => false))) failures.push("the unused values do not open");

  cells.write("wide-table", [1.1, 0.7]);
  await page.evaluate(() => window.dispatchEvent(new Event("focus")));
  const renew = page.getByRole("button", { name: "Use the new version" });
  await renew.click({ timeout: 10_000 }).catch(() => failures.push("the edited cell file is not reported"));
  await renew.waitFor({ state: "detached", timeout: 10_000 }).catch(() => failures.push("the notice stays"));
  await onScreen("wide-table");

  await button.click();
  await page.getByRole("option", { name: "As the scenario says" }).click();
  await onScreen("ur5e-bench");
  return failures;
}

/** Two tabs of one browser save a scenario each: both must be there, in the storage and in both lists. */
async function checkTwoTabs(browser) {
  const failures = [];
  const context = await browser.newContext({ viewport: { width: 1600, height: 900 } });
  const tabs = [await context.newPage(), await context.newPage()];
  for (const [i, tab] of tabs.entries()) {
    await tab.goto(BASE);
    await tab.getByText("Editor", { exact: true }).first().click();
    await tab.getByLabel("Custom scenario title").fill(`tab ${i}`);
  }
  const both = ["tab 1", "tab 0"];
  for (const tab of tabs) await tab.getByRole("button", { name: "Save", exact: true }).click();
  for (const [i, tab] of tabs.entries()) {
    const names = () => tab.locator('select[aria-label="Load saved custom scenario"] option').allTextContents();
    await tab.waitForFunction(() => document.body.textContent.includes("Saved (2)"), null, { timeout: 10_000 }).catch(() => {});
    const listed = (await names()).slice(1);
    if (listed.join() !== both.join()) failures.push(`tab ${i} lists: ${listed.join(", ")}`);
  }
  await tabs[0].reload();
  const stored = await tabs[0].evaluate(() => JSON.parse(localStorage.getItem("vg-custom-scenarios-v1")).map((s) => s.name));
  if (stored.join() !== both.join()) failures.push(`the storage has: ${stored.join(", ")}`);
  await context.close();
  return failures;
}

/** Collect what failed; an empty list means the showcase rendered. */
async function check(page, slug, plot, strip, verdict, hidden) {
  const failures = [];
  const shown = await page.evaluate(() => document.body.innerText.match(/Scenario\n(\S+)\n/)?.[1]);
  if (shown !== slug) failures.push(`run on screen is ${shown}, not the picked showcase`);
  const canvas = page.locator("canvas").first();
  const box = await canvas.boundingBox();
  if (!box || box.width < 100 || box.height < 100) failures.push(`3D canvas missing or tiny (${JSON.stringify(box)})`);
  else if ((await canvas.screenshot()).length < 4000) failures.push("3D canvas looks blank");

  const img = await page.evaluate(() => {
    const i = document.querySelector('img[src^="data:image/png"]');
    return i ? [i.naturalWidth, i.naturalHeight] : null;
  });
  if (!img || img[0] < 64 || img[1] < 64) failures.push(`camera image missing or empty (${JSON.stringify(img)})`);

  if (!(await page.getByText(plot).first().isVisible())) failures.push(`plot card "${plot}" not shown`);
  const hasStrip = await page.getByTestId("g7-status-strip").isVisible();
  if (hasStrip !== Boolean(strip)) failures.push(`Detect · Track · Follow strip ${strip ? "missing" : "shown"}`);
  // Understand cell and verdict chip only on cluttered scenes; the survey image carries the proposals.
  const understand = await page.getByTestId("g7-status-strip").getByText("Understand", { exact: true }).count();
  const chip = (await page.getByTestId("g7-scene-score").textContent({ timeout: 1000 }).catch(() => null)) ?? "";
  if (Boolean(verdict) !== understand > 0) failures.push(`Understand cell ${verdict ? "missing" : "shown"}`);
  if (verdict && !chip.startsWith(verdict)) failures.push(`verdict chip "${chip}", expected "${verdict}"`);
  if (!verdict && chip) failures.push(`verdict chip "${chip}" on a single-part run`);
  // The truth-scored mask rows belong to the static camera (G8) only.
  if (!hidden && (await page.getByTestId("g8-mask-recall").count()) > 0) failures.push("G8 mask rows on a non-G8 run");
  const plots = await page.evaluate(
    () =>
      [...document.querySelectorAll("svg")].filter(
        (s) => s.getBoundingClientRect().width > 200 && s.querySelector("path"),
      ).length,
  );
  if (plots < 3) failures.push(`expected at least 3 drawn plots, found ${plots}`);
  return failures;
}

async function main() {
  const cells = writeCells();
  const server = await startServer(cells.dir);
  // Metal on macOS; elsewhere software GL, which is slow but needs no GPU.
  const args =
    process.platform === "darwin"
      ? ["--use-angle=metal", "--enable-gpu", "--ignore-gpu-blocklist"]
      : ["--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist"];
  const browser = await chromium.launch({
    ...(process.env.VG_CHROMIUM ? { executablePath: process.env.VG_CHROMIUM } : {}),
    args,
  });
  let failed = false;
  try {
    const page = await browser.newPage({ viewport: { width: 1600, height: 900 } });
    const errors = [];
    page.on("console", (m) => m.type() === "error" && errors.push(m.text()));
    page.on("pageerror", (e) => errors.push(String(e)));
    // The first showcase is picked right after load, while the default run is still in flight:
    // its late response must not replace the picked run (checked via the status bar).
    await page.goto(BASE);
    for (const { slug, plot, strip, verdict, provenance, hidden } of SHOWCASES) {
      await runShowcase(page, slug);
      const failures = await check(page, slug, plot, strip, verdict, hidden);
      if (provenance) failures.push(...(await checkProvenance(page, slug, provenance)));
      if (hidden) failures.push(...(await checkHidden(page, slug, hidden)));
      if (failures.length === 0) console.log(`ok   ${slug}`);
      else {
        failed = true;
        console.error(`FAIL ${slug}\n  ${failures.join("\n  ")}`);
      }
    }
    const live = SHOWCASES[1];
    await runShowcase(page, live.slug);
    const liveFailures = await checkLive(page, live.slug);
    if (liveFailures.length === 0) console.log(`ok   ${live.slug} (live)`);
    else {
      failed = true;
      console.error(`FAIL ${live.slug} (live)\n  ${liveFailures.join("\n  ")}`);
    }
    const cellFailures = await checkCells(page, cells);
    if (cellFailures.length === 0) console.log("ok   cells of a folder");
    else {
      failed = true;
      console.error(`FAIL cells of a folder\n  ${cellFailures.join("\n  ")}`);
    }
    const tabFailures = await checkTwoTabs(browser);
    if (tabFailures.length === 0) console.log("ok   saved scenarios of two tabs");
    else {
      failed = true;
      console.error(`FAIL saved scenarios of two tabs\n  ${tabFailures.join("\n  ")}`);
    }
    if (errors.length > 0) {
      failed = true;
      console.error(`FAIL console errors:\n  ${errors.join("\n  ")}`);
    }
  } finally {
    await browser.close();
    server.kill();
    rmSync(cells.dir, { recursive: true, force: true });
  }
  process.exit(failed ? 1 : 0);
}

main().catch((e) => {
  console.error(e.message ?? e);
  process.exit(1);
});
