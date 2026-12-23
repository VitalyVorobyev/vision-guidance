// Chapter 5 demo: the four guidance laws on one seeded pose-reach situation.
// Every curve is the output of `vg_eval::run_pose_reach_analytical` compiled to WebAssembly
// (`poseReachRun` / `poseReachTrial` of crates/vg-wasm). This file only draws.
import { h, slider, fmt, lineChart, figure, onLayout, rafDebounce } from "./runtime.js";

const BATCH_BASE_SEED = 1000; // as `vg-cli pose-reach-mc` (trial k uses seed 1000 + k)

export function mount(root, wasm) {
  const defaults = wasm.poseReachDefaults();
  const wideStart = wasm.poseReachWideStart();
  const laws = wasm.guidanceLaws();
  const lawClass = (slug) => `vg-law-${laws.findIndex((l) => l.slug === slug) + 1}`;

  let runs = []; // PoseReachRun per selected law
  let batch = null; // {n, trials: Map(slug -> PoseReachTrial[]), stale}
  let batchToken = 0;

  // ---- controls -----------------------------------------------------------------------
  const schedule = rafDebounce(() => runAll());
  const changed = () => {
    if (batch) batch.stale = true;
    schedule();
  };

  const noise = slider({ label: "Pixel noise σ", min: 0, max: 1, step: 0.05, value: defaults.pixel_noise_px, unit: "px", format: fmt.fixed(2), oninput: changed });
  const standoff = slider({ label: "Hand-eye stand-off error", min: -5, max: 5, step: 0.5, value: 0, unit: "mm", format: fmt.fixed(1), oninput: changed });
  const delay = slider({ label: "Measurement delay", min: 0, max: 300, step: 10, value: defaults.delay_ms, unit: "ms", format: fmt.fixed(0), oninput: changed });
  const startXy = slider({ label: "Start offset, lateral ±", min: 0, max: 60, step: 5, value: defaults.start_xy_mm, unit: "mm", format: fmt.fixed(0), oninput: changed });
  const startYaw = slider({ label: "Start rotation about the optical axis ±", min: 0, max: 170, step: 5, value: defaults.start_yaw_deg, unit: "°", format: fmt.fixed(0), oninput: changed });
  const duration = slider({ label: "Simulated time", min: 2, max: 10, step: 1, value: defaults.duration_s, unit: "s", format: fmt.fixed(0), oninput: changed });

  const wide = h("input", { type: "checkbox", onchange: changed });
  const filter = h("input", { type: "checkbox", onchange: changed });
  const seed = h("input", { type: "number", min: 0, max: 99999, step: 1, value: defaults.seed, style: "width: 6.5em", onchange: changed });
  const nextSeed = h("button", { type: "button", onclick: () => { seed.value = Number(seed.value) + 1; changed(); } }, "Next seed");

  const lawChecks = laws.map((l, i) => {
    const input = h("input", { type: "checkbox", checked: true, onchange: changed });
    input.checked = true;
    const el = h("label", { class: `vg-check vg-law-${i + 1}`, title: l.description }, input, h("span", { class: "vg-swatch" }), h("span", { style: "color: var(--fg)" }, l.label));
    return { slug: l.slug, input, el };
  });

  const presets = [
    { name: "Reference", set: {} },
    // Lower pixel noise than the reference, so that the noise-limited hovering of the
    // unfiltered image-based laws (chapter 5, result 1) does not blur the calibration effect.
    { name: "Stand-off error 3 mm", set: { standoff: 3, noise: 0.05 } },
    { name: "Delay 120 ms", set: { delay: 120 } },
    { name: "Wide start (large rotations)", set: { wide: true, xy: wideStart.start_xy_mm, yaw: wideStart.start_yaw_deg, duration: wideStart.duration_s, seed: 1004 } },
  ];
  function applyPreset(p) {
    noise.set(p.set.noise ?? defaults.pixel_noise_px);
    standoff.set(p.set.standoff ?? 0);
    delay.set(p.set.delay ?? defaults.delay_ms);
    startXy.set(p.set.xy ?? defaults.start_xy_mm);
    startYaw.set(p.set.yaw ?? defaults.start_yaw_deg);
    duration.set(p.set.duration ?? defaults.duration_s);
    wide.checked = Boolean(p.set.wide);
    filter.checked = false;
    seed.value = p.set.seed ?? defaults.seed;
    changed();
  }

  // ---- output slots -------------------------------------------------------------------
  const status = h("span", { class: "vg-demo-status", role: "status", "aria-live": "polite" });
  const figPos = figure("Position error to the goal", "(true camera pose, log scale)");
  const figRot = figure("Orientation error to the goal", "(log scale)");
  const figZ = figure("Stand-off error", "(positive: farther from the part than the goal)");
  const images = h("div", { class: "vg-charts vg-small" });
  const tableWrap = h("div", { class: "vg-table-wrap" });
  const drawInfo = h("p", { class: "vg-demo-lead" });
  const cli = h("div", { class: "vg-demo-foot" });

  const batchN = h("select", { "aria-label": "Number of random starts" }, [25, 50, 100, 200].map((n) => h("option", { value: n, selected: n === 50 }, n)));
  const batchBtn = h("button", { type: "button", class: "vg-primary", onclick: () => runBatch() }, "Run N random starts");
  const batchCancel = h("button", { type: "button", disabled: true, onclick: () => { batchToken++; } }, "Cancel");
  const batchProgress = h("progress", { max: 1, value: 0, hidden: true });
  const batchStatus = h("span", { class: "vg-demo-status", role: "status", "aria-live": "polite" });
  const basins = h("div", { class: "vg-charts vg-small" });

  root.append(
    h("h4", {}, "Live demo: guidance laws on one situation"),
    h("p", { class: "vg-demo-lead" }, "Change a condition and the four laws are re-run on the same part pose, start pose and noise. The seed fixes the situation."),
    h("div", { class: "vg-row", role: "group", "aria-label": "Presets" }, h("span", { class: "vg-label" }, "Presets:"), presets.map((p) => h("button", { type: "button", onclick: () => applyPreset(p) }, p.name))),
    h("div", { class: "vg-controls" }, noise.el, standoff.el, delay.el, startXy.el, startYaw.el, duration.el),
    h("div", { class: "vg-row" },
      h("label", { class: "vg-check" }, wide, `Wide axial range and tilt (${wideStart.start_z_mm[0]} … +${wideStart.start_z_mm[1]} mm, ±${wideStart.start_tilt_deg}°)`),
      h("label", { class: "vg-check" }, "Seed ", seed), nextSeed),
    h("div", { class: "vg-row", role: "group", "aria-label": "Guidance laws" }, h("span", { class: "vg-label" }, "Laws:"), lawChecks.map((c) => c.el),
      h("label", { class: "vg-check", title: "Target pose filter with delay compensation between the measurement and the law (ignored by look-then-move)" }, filter, "Pose filter in the loop")),
    drawInfo,
    h("div", { class: "vg-charts" }, figPos.el, figRot.el, figZ.el),
    h("p", {}, h("strong", {}, "Image plane. "), "Measured feature positions over the run (lines, from the dot at the start) and their goal positions (squares) in the 320 × 240 px camera image."),
    images,
    tableWrap,
    h("div", { class: "vg-row" }, h("label", { class: "vg-check" }, "N = ", batchN), batchBtn, batchCancel, batchProgress, batchStatus),
    basins,
    cli
  );

  // ---- running ------------------------------------------------------------------------
  function conditions() {
    const w = wide.checked;
    return {
      pixel_noise_px: noise.get(),
      handeye_error_mm: [0, 0, standoff.get()],
      handeye_yaw_deg: 0,
      delay_ms: delay.get(),
      start_xy_mm: startXy.get(),
      start_z_mm: w ? wideStart.start_z_mm : defaults.start_z_mm,
      start_yaw_deg: startYaw.get(),
      start_tilt_deg: w ? wideStart.start_tilt_deg : defaults.start_tilt_deg,
      duration_s: duration.get(),
      use_filter: filter.checked,
    };
  }
  const selected = () => lawChecks.filter((c) => c.input.checked).map((c) => c.slug);
  const seedValue = () => Math.max(0, Math.floor(Number(seed.value) || 0));

  function runAll() {
    const cond = conditions();
    const t0 = performance.now();
    runs = [];
    let error = null;
    for (const law of selected()) {
      try {
        runs.push(wasm.poseReachRun({ ...cond, law, seed: seedValue() }));
      } catch (err) {
        error = err;
        break;
      }
    }
    const ms = performance.now() - t0;
    root.dataset.runMs = ms.toFixed(1);
    root.dataset.runCount = String(runs.length);
    if (error) {
      runs = [];
      status.className = "vg-demo-status vg-demo-error";
      status.textContent = `No run: ${error.message || error}`;
    } else {
      status.className = "vg-demo-status";
      status.textContent = `${runs.length} run${runs.length === 1 ? "" : "s"} of ${cond.duration_s} s simulated time in ${ms.toFixed(0)} ms`;
    }
    render();
  }

  async function runBatch() {
    const lawsSel = selected();
    if (lawsSel.length === 0) return;
    const n = Number(batchN.value);
    const cond = conditions();
    const token = ++batchToken;
    batch = { n, trials: new Map(lawsSel.map((l) => [l, []])), stale: false, done: false };
    batchBtn.disabled = true;
    batchCancel.disabled = false;
    batchProgress.hidden = false;
    const total = n * lawsSel.length;
    let done = 0;
    let busy = 0;
    const t0 = performance.now();
    let failed = null;
    outer: for (let k = 0; k < n; k++) {
      for (const law of lawsSel) {
        const t1 = performance.now();
        try {
          batch.trials.get(law).push(wasm.poseReachTrial({ ...cond, law, seed: BATCH_BASE_SEED + k }));
        } catch (err) {
          failed = err;
          break outer;
        }
        busy += performance.now() - t1;
        done++;
      }
      // Yield to the browser every ~40 ms of work so the page stays responsive.
      if (busy > 40 || k === n - 1) {
        busy = 0;
        batchProgress.value = done / total;
        batchStatus.textContent = `${done} / ${total} runs`;
        renderBasins();
        await new Promise((r) => setTimeout(r, 0));
        if (token !== batchToken) break;
      }
    }
    const ms = performance.now() - t0;
    batchBtn.disabled = false;
    batchCancel.disabled = true;
    batchProgress.hidden = true;
    if (token === batchToken || done > 0) {
      batch.done = done === total;
      root.dataset.batchMs = ms.toFixed(0);
      root.dataset.batchRuns = String(done);
      batchStatus.className = failed ? "vg-demo-status vg-demo-error" : "vg-demo-status";
      batchStatus.textContent = failed
        ? `Stopped: ${failed.message || failed}`
        : `${done} runs (seeds ${BATCH_BASE_SEED}–${BATCH_BASE_SEED + Math.ceil(done / lawsSel.length) - 1}) in ${(ms / 1000).toFixed(1)} s${batch.done ? "" : " (cancelled)"}`;
    }
    renderBasins();
    renderCli();
  }

  // ---- drawing ------------------------------------------------------------------------
  const dashed = () => filter.checked;

  function errChart(fig, key, unit, tol, label) {
    if (runs.length === 0) {
      fig.holder.replaceChildren();
      return;
    }
    const tmax = Math.max(...runs.map((r) => r.time_s[r.time_s.length - 1]));
    const peak = Math.max(tol * 10, ...runs.flatMap((r) => r[key]));
    const ymax = Math.pow(10, Math.ceil(Math.log10(peak)));
    fig.holder.innerHTML = lineChart({
      width: fig.width(),
      x: { min: 0, max: tmax, label: "time (s)" },
      y: { min: 1e-3, max: ymax, label: `${label} (${unit})`, log: true },
      series: runs.map((r) => ({ xs: r.time_s, ys: r[key], cls: lawClass(r.law), dash: r.filter_applied })),
      refs: [{ y: tol, label: `tolerance ${tol} ${unit}` }],
      label: `${label} against time for ${runs.map((r) => r.law_label).join(", ")}`,
    });
  }

  function imagePanel(r, width) {
    const [iw, ih] = r.image_size[0] ? r.image_size : [320, 240];
    const W = Math.max(180, Math.round(width));
    const pad = 4;
    const s = (W - 2 * pad) / iw;
    const H = Math.round(ih * s + 2 * pad);
    const px = (p) => `${(pad + p[0] * s).toFixed(1)} ${(pad + p[1] * s).toFixed(1)}`;
    const id = `vgi-${r.law}-${Math.random().toString(36).slice(2, 7)}`;
    const parts = [
      `<svg viewBox="0 0 ${W} ${H}" width="${W}" height="${H}" role="img" aria-label="Feature trajectories in the image for ${r.law_label}">`,
      `<defs><clipPath id="${id}"><rect x="${pad}" y="${pad}" width="${iw * s}" height="${ih * s}"/></clipPath></defs>`,
      `<rect class="vg-image" x="${pad}" y="${pad}" width="${iw * s}" height="${ih * s}"/>`,
      `<g clip-path="url(#${id})">`,
      `<path class="vg-goal-shape" d="M${r.goal_pixels.map(px).join("L")}Z"/>`,
      `<g class="${lawClass(r.law)}">`,
    ];
    const nf = r.goal_pixels.length;
    for (let j = 0; j < nf; j++) {
      const d = r.frames.map((f, i) => `${i ? "L" : "M"}${px(f.pixels[j])}`).join("");
      parts.push(`<path class="vg-line vg-thin${r.filter_applied ? " vg-dash" : ""}" d="${d}"/>`);
      if (r.frames.length) {
        const p0 = r.frames[0].pixels[j];
        parts.push(`<circle class="vg-fill" cx="${(pad + p0[0] * s).toFixed(1)}" cy="${(pad + p0[1] * s).toFixed(1)}" r="2.6"/>`);
      }
    }
    parts.push("</g>");
    for (const g of r.goal_pixels) {
      parts.push(`<rect class="vg-goal" x="${(pad + g[0] * s - 3.5).toFixed(1)}" y="${(pad + g[1] * s - 3.5).toFixed(1)}" width="7" height="7"/>`);
    }
    parts.push("</g></svg>");
    return parts.join("");
  }

  function renderImages() {
    const old = new Map([...images.children].map((c) => [c.dataset.law, c]));
    images.replaceChildren(
      ...runs.map((r) => {
        const fig = figure(h("span", { class: lawClass(r.law) }, h("span", { class: `vg-swatch${r.filter_applied ? " vg-dashed" : ""}` }), " ", h("span", { style: "color: var(--fg)" }, r.law_label + (r.filter_applied ? " + filter" : ""))));
        fig.el.dataset.law = r.law;
        fig.run = r;
        const m = r.metrics;
        fig.note.append(
          h("span", { class: m.success ? "vg-ok" : "vg-fail" }, m.success ? "reached" : "not reached"),
          ` · ${fmt.sig(m.final_pos_err_mm)} mm, ${fmt.sig(m.final_rot_err_deg)}°`,
          m.fov_exit ? " · part left the image" : "",
          m.stopped ? " · safe stop" : ""
        );
        fig.el._fig = fig;
        return fig.el;
      })
    );
    for (const el of images.children) {
      const fig = el._fig;
      fig.holder.innerHTML = imagePanel(fig.run, fig.width() || old.get(el.dataset.law)?.clientWidth || 240);
    }
  }

  function renderTable() {
    if (runs.length === 0) {
      tableWrap.replaceChildren();
      return;
    }
    const head = ["Law", "Final pos. (mm)", "Final rot. (°)", "In tolerance", "Converged at (s)", "Path (mm)", "Peak (mm/s)", "Left image", "Safe stop"];
    const rows = runs.map((r) => {
      const m = r.metrics;
      return h("tr", {},
        h("td", { class: lawClass(r.law) }, h("span", { class: `vg-swatch${r.filter_applied ? " vg-dashed" : ""}` }), " ", h("span", { style: "color: var(--fg)" }, r.law_label + (r.filter_applied ? " + filter" : ""))),
        h("td", {}, fmt.sig(m.final_pos_err_mm)),
        h("td", {}, fmt.sig(m.final_rot_err_deg)),
        h("td", { class: m.success ? "vg-ok" : "vg-fail" }, m.success ? "yes" : "no"),
        h("td", {}, m.time_to_converge_s === null || m.time_to_converge_s === undefined ? "–" : m.time_to_converge_s.toFixed(2)),
        h("td", {}, m.path_length_mm.toFixed(1)),
        h("td", {}, m.peak_speed_mm_s.toFixed(1)),
        h("td", {}, m.fov_exit ? "yes" : "no"),
        h("td", {}, m.stopped ? "yes" : "no"));
    });
    tableWrap.replaceChildren(
      h("table", { class: "vg-table" },
        h("caption", { style: "text-align:left; color: var(--vg-ink2)" }, `Outcome, scored against the true poses: final position and orientation error of the camera, tolerance ${runs[0].tolerance.pos_mm} mm and ${runs[0].tolerance.rot_deg}°; "converged at" is the start of the final stay within tolerance.`),
        h("thead", {}, h("tr", {}, head.map((t) => h("th", { scope: "col" }, t)))),
        h("tbody", {}, rows)));
  }

  function basinPanel(slug, trials, width, xmax, ymax) {
    const W = Math.max(180, Math.round(width));
    const H = Math.round(W * 0.74);
    const m = { l: 40, r: 8, t: 6, b: 34 };
    const pw = W - m.l - m.r;
    const ph = H - m.t - m.b;
    const sx = (v) => m.l + (v / xmax) * pw;
    const sy = (v) => m.t + ph - (v / ymax) * ph;
    const parts = [`<svg viewBox="0 0 ${W} ${H}" width="${W}" height="${H}" role="img" aria-label="Start offsets and outcomes for ${slug}">`];
    for (let i = 0; i <= 4; i++) {
      const vx = (xmax * i) / 4;
      const vy = (ymax * i) / 4;
      parts.push(`<line class="vg-gridline" x1="${sx(vx)}" x2="${sx(vx)}" y1="${m.t}" y2="${m.t + ph}"/><text x="${sx(vx)}" y="${m.t + ph + 13}" text-anchor="middle">${Math.round(vx)}</text>`);
      parts.push(`<line class="vg-gridline" x1="${m.l}" x2="${m.l + pw}" y1="${sy(vy)}" y2="${sy(vy)}"/><text x="${m.l - 5}" y="${sy(vy)}" dy="0.32em" text-anchor="end">${Math.round(vy)}</text>`);
    }
    parts.push(`<rect class="vg-frame" x="${m.l}" y="${m.t}" width="${pw}" height="${ph}"/>`);
    parts.push(`<text class="vg-axis-title" x="${m.l + pw / 2}" y="${H - 5}" text-anchor="middle">start position offset (mm)</text>`);
    parts.push(`<text class="vg-axis-title" transform="translate(11 ${m.t + ph / 2}) rotate(-90)" text-anchor="middle">start rotation offset (°)</text>`);
    parts.push(`<g class="${lawClass(slug)}">`);
    for (const t of trials) {
      const x = sx(t.start_offset_pos_mm).toFixed(1);
      const y = sy(t.start_offset_rot_deg).toFixed(1);
      if (t.success) parts.push(`<circle class="vg-fill" cx="${x}" cy="${y}" r="2.8" opacity="0.85"/>`);
      else parts.push(`<path d="M${x - 3.5} ${y - 3.5}l7 7m0 -7l-7 7" stroke="var(--vg-bad)" stroke-width="1.8" fill="none"/>`);
    }
    parts.push("</g></svg>");
    return parts.join("");
  }

  function renderBasins() {
    if (!batch) {
      basins.replaceChildren();
      return;
    }
    const all = [...batch.trials.values()].flat();
    const nice = (v, step) => Math.max(step, Math.ceil(v / step) * step);
    const xmax = nice(Math.max(1, ...all.map((t) => t.start_offset_pos_mm)), 20);
    const ymax = nice(Math.max(1, ...all.map((t) => t.start_offset_rot_deg)), 20);
    const figs = [...batch.trials.entries()].map(([slug, trials]) => {
      const info = laws.find((l) => l.slug === slug);
      const filt = trials.length > 0 && trials[0].filter_applied;
      const fig = figure(h("span", { class: lawClass(slug) }, h("span", { class: "vg-swatch" }), " ", h("span", { style: "color: var(--fg)" }, info.label + (filt ? " + filter" : ""))));
      const ok = trials.filter((t) => t.success).length;
      const exits = trials.filter((t) => t.fov_exit).length;
      fig.note.textContent = `${ok} / ${trials.length} within tolerance (●), ${trials.length - ok} not (×)${exits ? `; part left the image in ${exits}` : ""}`;
      fig.trials = trials;
      fig.slug = slug;
      fig.el._fig = fig;
      return fig;
    });
    basins.replaceChildren(...figs.map((f) => f.el));
    for (const f of figs) f.holder.innerHTML = basinPanel(f.slug, f.trials, f.width() || 240, xmax, ymax);
    if (batch.stale) batchStatus.textContent = "The conditions changed since this batch was run.";
  }

  function renderCli() {
    const c = conditions();
    const d = defaults;
    const first = selected()[0] || d.law;
    const same = (a, b) => Math.abs(a - b) < 1e-9;
    const baseOnly = same(c.pixel_noise_px, d.pixel_noise_px) && same(c.handeye_error_mm[2], 0);
    const refBox = !wide.checked && same(c.start_xy_mm, d.start_xy_mm) && same(c.start_yaw_deg, d.start_yaw_deg) && same(c.duration_s, d.duration_s);
    const wideBox = wide.checked && same(c.start_xy_mm, wideStart.start_xy_mm) && same(c.start_yaw_deg, wideStart.start_yaw_deg) && same(c.duration_s, wideStart.duration_s);
    const scenario = baseOnly && refBox ? "g1_pose_reach_reference" : baseOnly && wideBox ? "g1_pose_reach_wide_start" : null;
    const lines = [
      h("div", {}, "What runs: ", h("code", {}, "vg_eval::run_pose_reach_analytical"), ", the same Rust code as ", h("code", {}, "vg-cli"), ", compiled to WebAssembly; tier A (analytical observations: exact projections of the part's six corners plus pixel noise)."),
    ];
    if (scenario) {
      const flags = `${same(c.delay_ms, 0) ? "" : ` --delay-ms ${c.delay_ms}`}${c.use_filter ? " --estimator" : ""}`;
      lines.push(h("div", {}, "Equivalent command: ", h("code", {}, `vg-cli run ${scenario} --seed ${seedValue()} --law ${first}${flags}`)));
      if (batch && !batch.stale && same(c.delay_ms, 0)) {
        lines.push(h("div", {}, "Batch: ", h("code", {}, `vg-cli pose-reach-mc ${scenario} --trials ${batch.n} --laws ${[...batch.trials.keys()].join(",")} --estimator ${c.use_filter ? "on" : "off"}`)));
      }
    } else {
      lines.push(h("div", {}, "These conditions are not a ", h("code", {}, "vg-cli"), " preset: the CLI has flags for the seed, the law, the filter and the delay only. Nearest presets: ",
        h("code", {}, `vg-cli run g1_pose_reach_reference --seed ${seedValue()} --law ${first}`), " (tier A) and, for a hand-eye error, ",
        h("code", {}, `vg-cli run g1_pose_reach_calib_mismatch --law ${first}`), " (tier B, error (2.0, −1.5, 3.0) mm and 1.0°)."));
    }
    cli.replaceChildren(...lines);
  }

  function render() {
    if (runs.length > 0) {
      const d = runs[0].draw;
      drawInfo.replaceChildren(
        `Seed ${runs[0].seed}: part at (${d.part_pose_mm_deg[0].toFixed(1)}, ${d.part_pose_mm_deg[1].toFixed(1)}) mm, ${d.part_pose_mm_deg[2].toFixed(1)}°; start ${d.start_offset_pos_mm.toFixed(1)} mm and ${d.start_offset_rot_deg.toFixed(1)}° from the goal. `,
        dashed() ? "Dashed lines: pose filter in the loop. " : "",
        status
      );
    } else {
      drawInfo.replaceChildren(selected().length === 0 ? "Select at least one law. " : "", status);
    }
    const tol = runs[0]?.tolerance || { pos_mm: 1, rot_deg: 0.5 };
    errChart(figPos, "pos_err_mm", "mm", tol.pos_mm, "position error");
    errChart(figRot, "rot_err_deg", "°", tol.rot_deg, "orientation error");
    if (runs.length > 0) {
      const tmax = Math.max(...runs.map((r) => r.time_s[r.time_s.length - 1]));
      const zs = runs.flatMap((r) => r.standoff_err_mm);
      const lo = Math.min(-5, ...zs);
      const hi = Math.max(5, ...zs);
      const padz = 0.06 * (hi - lo);
      figZ.holder.innerHTML = lineChart({
        width: figZ.width(),
        x: { min: 0, max: tmax, label: "time (s)" },
        y: { min: lo - padz, max: hi + padz, label: "stand-off error (mm)" },
        series: runs.map((r) => ({ xs: r.time_s, ys: r.standoff_err_mm, cls: lawClass(r.law), dash: r.filter_applied })),
        refs: [{ y: 0 }],
        label: "Stand-off error against time",
      });
    } else {
      figZ.holder.replaceChildren();
    }
    renderImages();
    renderTable();
    renderBasins();
    renderCli();
  }

  runAll();
  onLayout(root, render);
}
