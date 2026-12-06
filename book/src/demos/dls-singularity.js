// Chapter 3 demo: damped least squares along a joint sweep through a singularity.
// Every value is the output of `DlsVelocityResolver::resolve`, `DlsConfig::damping` and the
// UR5e kinematics, compiled to WebAssembly (`dlsSweep` of crates/vg-wasm). This file draws.
import { h, slider, fmt, lineChart, figure, onLayout, rafDebounce } from "./runtime.js";

const CHAIN = ["base_link", "shoulder_link", "upper_arm_link", "forearm_link", "wrist_1_link", "wrist_2_link", "wrist_3_link", "tool0"];
const DIRECTIONS = [
  { label: "translate along base x", axis: 0 },
  { label: "translate along base y", axis: 1 },
  { label: "translate along base z (up)", axis: 2 },
  { label: "rotate about base x", axis: 3 },
  { label: "rotate about base y", axis: 4 },
  { label: "rotate about base z", axis: 5 },
];
// Caps of the resolver's Cartesian speed clamp (DlsConfig::default()).
const LINEAR_CAP = 0.25;
const ANGULAR_CAP = 1.6;
const SAMPLES = 240;

export function mount(root, wasm) {
  const def = wasm.dlsDefaults();
  const d = def.options;
  const sweeps = [
    { label: "Elbow straightens (elbow joint 90° → −30°)", joint: 2, to: -Math.PI / 6, axis: 2 },
    { label: "Wrist axes align (wrist 2 joint −90° → 30°)", joint: 4, to: Math.PI / 6, axis: 5 },
  ];

  let result = null;
  let opts = null;

  const schedule = rafDebounce(() => compute());
  const sweepSel = h("select", { onchange: () => { dirSel.value = String(sweeps[Number(sweepSel.value)].axis); schedule(); } }, sweeps.map((s, i) => h("option", { value: i }, s.label)));
  const dirSel = h("select", { onchange: schedule }, DIRECTIONS.map((x, i) => h("option", { value: i, selected: i === sweeps[0].axis }, x.label)));
  const isAngular = () => Number(dirSel.value) >= 3;
  const speed = slider({
    label: "Requested speed", min: 2, max: 100, step: 2, value: 20, oninput: schedule,
    format: (v) => (isAngular() ? `${((v / 100) * ANGULAR_CAP).toFixed(2)} rad/s` : `${((v / 100) * LINEAR_CAP * 1000).toFixed(0)} mm/s`),
  });
  const lmin = slider({ label: "λ_min (baseline damping)", min: -4, max: -1, step: 0.05, value: d.lambda_min, format: (v) => v.toPrecision(2), scale: { to: (e) => Math.pow(10, e), from: (v) => Math.log10(v) }, oninput: schedule });
  const lmax = slider({ label: "λ_max (extra damping at w = 0)", min: 0, max: 0.3, step: 0.005, value: d.lambda_max, format: fmt.fixed(3), oninput: schedule });
  const w0 = slider({ label: "w₀ (threshold)", min: 0.002, max: 0.06, step: 0.001, value: d.manipulability_threshold, format: fmt.fixed(3), oninput: schedule });
  const vscale = slider({ label: "Joint speed limit (share of rated)", min: 0.1, max: 1, step: 0.05, value: d.velocity_scale, format: fmt.fixed(2), oninput: schedule });
  const cursor = slider({ label: "Posture along the sweep", min: 0, max: SAMPLES - 1, step: 1, value: Math.round(SAMPLES * 0.6), format: () => "", oninput: () => render() });
  const reset = h("button", { type: "button", onclick: () => { lmin.set(d.lambda_min); lmax.set(d.lambda_max); w0.set(d.manipulability_threshold); vscale.set(d.velocity_scale); speed.set(20); schedule(); } }, "Project defaults");
  const noDamp = h("button", { type: "button", onclick: () => { lmin.set(1e-4); lmax.set(0); schedule(); } }, "Almost no damping");

  const status = h("span", { class: "vg-demo-status", role: "status", "aria-live": "polite" });
  const figArm = figure("Arm posture", "(side view, base x–z plane)");
  const figW = figure("Manipulability w");
  const figL = figure("Damping factor λ(w)");
  const figV = figure("Flange speed along the request");
  const figQ = figure("Fastest joint speed", "(log scale)");
  const readout = h("div", { class: "vg-readout", "aria-live": "polite" });
  const legend = h("div", { class: "vg-row" },
    h("span", { class: "vg-check vg-law-1" }, h("span", { class: "vg-swatch" }), h("span", { style: "color: var(--fg)" }, "damped least squares (this project)")),
    h("span", { class: "vg-check vg-law-2" }, h("span", { class: "vg-swatch vg-dashed" }), h("span", { style: "color: var(--fg)" }, "same resolver, λ = 10⁻⁶, no joint speed limit")),
    h("span", { class: "vg-check" }, h("span", { class: "vg-swatch vg-dashed", style: "color: var(--vg-ink2)" }), "requested / limit"),
    h("span", { class: "vg-check" }, h("span", { style: "display:inline-block;width:18px;height:10px;background:color-mix(in srgb, var(--vg-c4) 30%, transparent)" }), "singularity guard active"));

  root.append(
    h("h4", {}, "Live demo: damped least squares near a singularity"),
    h("p", { class: "vg-demo-lead" }, "One joint is swept through a singular configuration. At every posture the same flange velocity is requested and resolved into joint velocities. Move the schedule parameters and watch what is given up: accuracy of the flange motion, or bounded joint speed."),
    h("div", { class: "vg-controls" },
      h("label", { class: "vg-field" }, h("span", {}, "Sweep"), sweepSel),
      h("label", { class: "vg-field" }, h("span", {}, "Requested flange motion"), dirSel),
      speed.el, lmin.el, lmax.el, w0.el, vscale.el),
    h("div", { class: "vg-row" }, reset, noDamp, status),
    legend,
    cursor.el,
    readout,
    h("div", { class: "vg-charts" }, figArm.el, figW.el, figL.el, figV.el, figQ.el),
    h("div", { class: "vg-demo-foot" },
      h("div", {}, "What runs: ", h("code", {}, "DlsVelocityResolver::resolve"), " and ", h("code", {}, "DlsConfig::damping"), " (", h("code", {}, "crates/vg-control/src/jacobian.rs"), ") on the UR5e model, the same Rust code as ", h("code", {}, "vg-cli"), ", compiled to WebAssembly. No camera is involved; the values are exact kinematics (tier A)."),
      h("div", {}, "No ", h("code", {}, "vg-cli"), " command sweeps a joint. The same resolver, with the default parameters, produced the singularity run of this chapter: ", h("code", {}, "vg-cli run g1_pose_reach_wide_start --seed 1109 --law ibvs --estimator"), "."))
  );

  function compute() {
    const sw = sweeps[Number(sweepSel.value)];
    const axis = Number(dirSel.value);
    const mag = (speed.get() / 100) * (axis >= 3 ? ANGULAR_CAP : LINEAR_CAP);
    const twist = [0, 0, 0, 0, 0, 0];
    twist[axis] = mag;
    const qEnd = [...def.reference_q];
    qEnd[sw.joint] = sw.to;
    opts = {
      q_start: def.reference_q, q_end: qEnd, samples: SAMPLES, twist,
      lambda_min: lmin.get(), lambda_max: lmax.get(), manipulability_threshold: w0.get(), velocity_scale: vscale.get(),
    };
    // Refresh the speed label (its unit depends on the direction).
    speed.set(speed.get());
    const t0 = performance.now();
    try {
      result = wasm.dlsSweep(opts);
      const ms = performance.now() - t0;
      root.dataset.runMs = ms.toFixed(1);
      status.className = "vg-demo-status";
      status.textContent = `${SAMPLES} postures resolved in ${ms.toFixed(0)} ms`;
    } catch (err) {
      result = null;
      status.className = "vg-demo-status vg-demo-error";
      status.textContent = `No result: ${err.message || err}`;
    }
    render();
  }
  function armSvg(width, i) {
    const W = Math.max(200, Math.round(width));
    const H = Math.round(Math.min(230, Math.max(170, W * 0.62)));
    const idx = CHAIN.map((n) => result.link_names.indexOf(n)).filter((k) => k >= 0);
    const chain = (k) => idx.map((j) => result.link_positions_m[k][j]);
    const all = [0, i, SAMPLES - 1].flatMap(chain).concat(result.link_positions_m.flatMap((p) => [p[idx[idx.length - 1]]]));
    const xs = all.map((p) => p[0]);
    const zs = all.map((p) => p[2]);
    const [x0, x1, z0, z1] = [Math.min(...xs), Math.max(...xs), Math.min(0, ...zs), Math.max(...zs)];
    const pad = 16;
    const s = Math.min((W - 2 * pad) / (x1 - x0 || 1), (H - 2 * pad - 12) / (z1 - z0 || 1));
    const ox = pad + (W - 2 * pad - (x1 - x0) * s) / 2;
    const P = (p) => [ox + (p[0] - x0) * s, H - pad - 12 - (p[2] - z0) * s];
    const path = (pts) => pts.map((p, k) => `${k ? "L" : "M"}${P(p).map((v) => v.toFixed(1)).join(" ")}`).join("");
    const tip = result.link_positions_m.map((p) => p[idx[idx.length - 1]]);
    const cur = chain(i);
    const parts = [
      `<svg viewBox="0 0 ${W} ${H}" width="${W}" height="${H}" role="img" aria-label="Side view of the arm at the selected posture">`,
      `<line class="vg-frame" x1="${pad}" x2="${W - pad}" y1="${P([0, 0, 0])[1]}" y2="${P([0, 0, 0])[1]}"/>`,
      `<path class="vg-ref" d="${path(tip)}"/>`,
      `<path class="vg-arm-ghost" d="${path(chain(0))}"/>`,
      `<path class="vg-arm" d="${path(cur)}"/>`,
    ];
    for (const p of cur) {
      const [cx, cy] = P(p);
      parts.push(`<circle class="vg-joint" cx="${cx.toFixed(1)}" cy="${cy.toFixed(1)}" r="3.2"/>`);
    }
    // Requested and achieved linear flange velocity as arrows (x–z components only).
    const axis = Number(dirSel.value);
    if (axis === 0 || axis === 2) {
      const [tx, ty] = P(cur[cur.length - 1]);
      const req = result.commanded_twist[i];
      const ach = result.achieved_twist[i];
      const k = 46 / Math.hypot(req[0], req[2] || 1e-9, 1e-9);
      const arrow = (v, cls) => {
        const dx = v[0] * k;
        const dy = -v[2] * k;
        const len = Math.hypot(dx, dy);
        if (len < 1.5) return `<circle class="${cls}" cx="${tx}" cy="${ty}" r="2"/>`;
        const ux = dx / len;
        const uy = dy / len;
        const ex = tx + dx;
        const ey = ty + dy;
        return `<g class="${cls}"><line x1="${tx}" y1="${ty}" x2="${ex}" y2="${ey}"/><path d="M${ex} ${ey}L${ex - 7 * ux + 3.5 * uy} ${ey - 7 * uy - 3.5 * ux}L${ex - 7 * ux - 3.5 * uy} ${ey - 7 * uy + 3.5 * ux}Z"/></g>`;
      };
      parts.push(`<g opacity="0.45">${arrow(req, "vg-arrow")}</g>`, arrow(ach, "vg-arrow"));
      parts.push(`<text x="${pad}" y="${H - 4}">arrows: requested (faint) and produced flange velocity</text>`);
    } else {
      parts.push(`<text x="${pad}" y="${H - 4}">dashed: start posture; dotted: flange path of the sweep</text>`);
    }
    parts.push("</svg>");
    return parts.join("");
  }

  function render() {
    if (!result) return;
    const sw = sweeps[Number(sweepSel.value)];
    const axis = Number(dirSel.value);
    const ang = axis >= 3;
    const unit = ang ? "rad/s" : "mm/s";
    const k = ang ? 1 : 1000;
    const i = Math.min(SAMPLES - 1, Math.round(cursor.get()));
    const deg = result.q.map((q) => (q[sw.joint] * 180) / Math.PI);
    const xr = { min: Math.min(deg[0], deg[SAMPLES - 1]), max: Math.max(deg[0], deg[SAMPLES - 1]), label: `${def.joint_names[sw.joint].replace(/_/g, " ")} angle (°)` };
    const maxAbs = (v) => Math.max(...v.map(Math.abs));
    const fast = result.joint_rates.map(maxAbs);
    const fastFree = result.undamped_joint_rates.map(maxAbs);
    const req = result.commanded_twist.map((t) => t[axis] * k);
    const ach = result.achieved_twist.map((t) => t[axis] * k);
    const limit = Math.max(...result.joint_speed_limit);

    // Shade the stretch where the resolver reports the singularity guard.
    const bands = [];
    let startBand = null;
    result.status.forEach((s, j) => {
      const on = s === "singularity_guard";
      if (on && startBand === null) startBand = j;
      if ((!on || j === SAMPLES - 1) && startBand !== null) {
        bands.push({ x0: deg[startBand], x1: deg[on ? j : j - 1] });
        startBand = null;
      }
    });
    const common = { x: xr, bands, cursor: deg[i] };

    figArm.holder.innerHTML = armSvg(figArm.width(), i);
    figW.holder.innerHTML = lineChart({
      ...common, width: figW.width(),
      y: { min: 0, max: Math.max(0.09, ...result.manipulability) * 1.05, label: "w (mixed units)" },
      series: [{ xs: deg, ys: result.manipulability, cls: "vg-ink" }],
      refs: [{ y: opts.manipulability_threshold, label: `w₀ = ${opts.manipulability_threshold.toFixed(3)}` }],
      label: "Manipulability along the sweep",
    });
    figL.holder.innerHTML = lineChart({
      ...common, width: figL.width(),
      y: { min: 0, max: Math.max(0.1, (opts.lambda_min + opts.lambda_max) * 1.1), label: "λ" },
      series: [{ xs: deg, ys: result.lambda, cls: "vg-law-1" }],
      label: "Damping factor along the sweep",
    });
    const vmax = Math.max(...req.map(Math.abs), ...ach.map(Math.abs));
    figV.holder.innerHTML = lineChart({
      ...common, width: figV.width(),
      y: { min: Math.min(0, ...ach) * 1.1, max: vmax * 1.12, label: `speed (${unit})` },
      series: [
        { xs: deg, ys: req, cls: "vg-neutral", dash: true },
        { xs: deg, ys: ach, cls: "vg-law-1" },
      ],
      label: "Requested and produced flange speed along the requested direction",
    });
    const qhi = Math.pow(10, Math.ceil(Math.log10(Math.max(limit * 2, Math.min(1e4, Math.max(...fastFree))))));
    figQ.holder.innerHTML = lineChart({
      ...common, width: figQ.width(),
      y: { min: 1e-2, max: qhi, label: "max |q̇ᵢ| (rad/s)", log: true },
      series: [
        { xs: deg, ys: fastFree, cls: "vg-law-2", dash: true },
        { xs: deg, ys: fast, cls: "vg-law-1" },
      ],
      refs: [{ y: limit, label: `limit ${limit.toFixed(2)} rad/s` }],
      label: "Fastest joint speed with and without damping",
    });

    const statusText = { tracking: "tracking", singularity_guard: "singularity guard", limit_saturated: "joint speed limit: all joints scaled" }[result.status[i]] || result.status[i];
    const share = req[i] !== 0 ? (100 * ach[i]) / req[i] : NaN;
    readout.replaceChildren(
      h("span", {}, `${def.joint_names[sw.joint].replace(/_joint/, "").replace(/_/g, " ")}: `, h("b", {}, `${deg[i].toFixed(1)}°`)),
      h("span", {}, "w = ", h("b", {}, result.manipulability[i].toFixed(4))),
      h("span", {}, "λ = ", h("b", {}, result.lambda[i].toFixed(4))),
      h("span", {}, "produced: ", h("b", {}, `${fmt.sig(ach[i])} of ${fmt.sig(req[i])} ${unit} (${Number.isFinite(share) ? share.toFixed(0) : "–"} %)`)),
      h("span", {}, "fastest joint: ", h("b", {}, `${fmt.sig(fast[i])} rad/s`), ` (undamped ${fmt.sig(fastFree[i])})`),
      h("span", {}, "status: ", h("b", {}, statusText))
    );
    cursor.input.setAttribute("aria-valuetext", `${deg[i].toFixed(1)} degrees`);
  }

  compute();
  onLayout(root, render);
}
