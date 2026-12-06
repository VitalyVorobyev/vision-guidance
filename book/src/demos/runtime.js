// Shared runtime of the book's live demos: loads the WebAssembly package once, mounts a
// demo module into its placeholder, and provides small DOM and SVG chart helpers.
//
// Nothing here computes control or kinematics. Every number shown by a demo comes from
// the Rust code in crates/vg-wasm (ADR 0011); this file only draws.

const DEMOS = {
  "guidance-laws": "./guidance-laws.js",
  "dls-singularity": "./dls-singularity.js",
};

let wasmPromise = null;

/** Load and initialise the wasm package (once per page). Resolves to its exports. */
export function loadWasm() {
  if (!wasmPromise) {
    wasmPromise = (async () => {
      const mod = await import("./pkg/vg_wasm.js");
      await mod.default({ module_or_path: new URL("./pkg/vg_wasm_bg.wasm", import.meta.url) });
      return mod;
    })();
  }
  return wasmPromise;
}

/** Create an element: h("div", {class: "x", onclick: f}, child, "text", ...). */
export function h(tag, attrs, ...children) {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs || {})) {
    if (v === false || v === null || v === undefined) continue;
    if (k.startsWith("on")) el.addEventListener(k.slice(2), v);
    else if (k === "class") el.className = v;
    else if (k === "html") el.innerHTML = v;
    else el.setAttribute(k, v === true ? "" : v);
  }
  for (const c of children.flat()) {
    if (c === null || c === undefined || c === false) continue;
    el.append(c.nodeType ? c : document.createTextNode(String(c)));
  }
  return el;
}

function notBuilt(el, err) {
  el.dataset.state = "missing";
  const local = location.protocol === "file:";
  el.replaceChildren(
    h(
      "div",
      { class: "vg-demo-missing", role: "note" },
      h("p", {}, h("strong", {}, "Live demo not built.")),
      h(
        "p",
        {},
        "This place holds an interactive demo that runs the project's Rust code in the browser. ",
        "Its WebAssembly package is not part of this build of the book. To build it, run ",
        h("code", {}, "book/build-demos.sh"),
        " and then ",
        h("code", {}, "mdbook build book"),
        local ? ". The demos also need the book to be served over HTTP (for example " : ".",
        local ? h("code", {}, "mdbook serve book") : null,
        local ? "); they do not load from a file:// address." : null
      ),
      h("p", { class: "vg-demo-status" }, `(${err && err.message ? err.message : err})`)
    )
  );
}

/** Mount the demo named by `data-demo` into `el`. Called by theme/demos-loader.js. */
export async function mountDemo(el) {
  const name = el.dataset.demo;
  const src = DEMOS[name];
  if (!src) throw new Error(`unknown demo "${name}"`);
  const t0 = performance.now();
  let wasm;
  try {
    wasm = await loadWasm();
  } catch (err) {
    notBuilt(el, err);
    return;
  }
  const demo = await import(src);
  el.replaceChildren();
  // mdBook turns the page on the left/right arrow keys from a document-level handler.
  // Keep those keys for the sliders, selects and number fields inside a demo.
  el.addEventListener("keydown", (e) => {
    if (e.key === "ArrowLeft" || e.key === "ArrowRight") e.stopPropagation();
  });
  demo.mount(el, wasm);
  el.dataset.state = "ready";
  el.dataset.loadMs = (performance.now() - t0).toFixed(0);
}

/** Call `fn` now and again whenever the width of `el` changes or the theme changes. */
export function onLayout(el, fn) {
  let last = -1;
  const run = () => {
    const w = Math.round(el.clientWidth);
    if (w === last || w === 0) return;
    last = w;
    fn();
  };
  if ("ResizeObserver" in window) new ResizeObserver(run).observe(el);
  else window.addEventListener("resize", run);
  run();
}

/** Debounce to the next animation frame. */
export function rafDebounce(fn) {
  let pending = false;
  return () => {
    if (pending) return;
    pending = true;
    requestAnimationFrame(() => {
      pending = false;
      fn();
    });
  };
}

/** A labelled range input. Returns {el, input, get(), set(v)}. */
export function slider({ label, min, max, step, value, unit = "", format, oninput, scale }) {
  // `scale`: optional {to: slider->value, from: value->slider} for non-linear sliders.
  const to = scale ? scale.to : (v) => v;
  const from = scale ? scale.from : (v) => v;
  const fmt = format || ((v) => String(v));
  const out = h("span", { class: "vg-value" });
  const input = h("input", { type: "range", min, max, step, value: from(value) });
  const show = () => {
    out.textContent = `${fmt(to(Number(input.value)))}${unit ? " " + unit : ""}`;
    input.setAttribute("aria-valuetext", out.textContent);
  };
  input.addEventListener("input", () => {
    show();
    if (oninput) oninput();
  });
  show();
  const el = h("label", { class: "vg-field" }, h("span", {}, label, out), input);
  return {
    el,
    input,
    get: () => to(Number(input.value)),
    set: (v) => {
      input.value = from(v);
      show();
    },
  };
}

export const fmt = {
  fixed: (d) => (v) => (Number.isFinite(v) ? v.toFixed(d) : "–"),
  sig: (v) => {
    if (!Number.isFinite(v)) return "–";
    if (v === 0) return "0";
    const a = Math.abs(v);
    if (a >= 100) return v.toFixed(0);
    if (a >= 10) return v.toFixed(1);
    if (a >= 1) return v.toFixed(2);
    if (a >= 0.01) return v.toFixed(3);
    return v.toExponential(1);
  },
};

// ---------------------------------------------------------------------------------------
// SVG charts
// ---------------------------------------------------------------------------------------

let uid = 0;
const esc = (s) => String(s).replace(/&/g, "&amp;").replace(/</g, "&lt;");

function niceTicks(min, max, target) {
  const span = max - min || 1;
  const raw = span / Math.max(1, target);
  const p = Math.pow(10, Math.floor(Math.log10(raw)));
  const step = [1, 2, 2.5, 5, 10].map((m) => m * p).find((s) => s >= raw) || 10 * p;
  const out = [];
  for (let v = Math.ceil(min / step - 1e-9) * step; v <= max + step * 1e-9; v += step) {
    out.push(Math.abs(v) < step * 1e-9 ? 0 : v);
  }
  return out;
}

function tickLabel(v) {
  if (v === 0) return "0";
  const a = Math.abs(v);
  if (a >= 1000 || a < 0.001) return v.toExponential(0).replace("e+", "e");
  return String(Number(v.toPrecision(3)));
}

/**
 * Line chart as an SVG string.
 *   width           pixel width (the chart is drawn at 1:1, so text keeps its size)
 *   x, y            {min, max, label, log?}; y.log clamps values to y.min
 *   series          [{xs, ys, cls, dash?, thin?}]  (cls sets `color`, e.g. "vg-law-1")
 *   refs            [{y, label}] horizontal reference lines
 *   bands           [{x0, x1}] shaded x intervals
 *   cursor          x position of a vertical cursor line
 *   label           accessible description
 */
export function lineChart({ width, height, x, y, series, refs = [], bands = [], cursor, label }) {
  const W = Math.max(220, Math.round(width));
  const H = height || Math.round(Math.min(230, Math.max(170, W * 0.62)));
  const m = { l: 48, r: 10, t: 8, b: 36 };
  const pw = W - m.l - m.r;
  const ph = H - m.t - m.b;
  const sx = (v) => m.l + ((v - x.min) / (x.max - x.min || 1)) * pw;
  const ly = (v) => (y.log ? Math.log10(Math.max(v, y.min)) : v);
  const y0 = ly(y.min);
  const y1 = ly(y.max);
  const sy = (v) => m.t + ph - ((ly(v) - y0) / (y1 - y0 || 1)) * ph;
  const id = `vgc${++uid}`;
  const parts = [
    `<svg viewBox="0 0 ${W} ${H}" width="${W}" height="${H}" role="img" aria-label="${esc(label || "")}">`,
    `<defs><clipPath id="${id}"><rect x="${m.l}" y="${m.t}" width="${pw}" height="${ph}"/></clipPath></defs>`,
  ];
  for (const b of bands) {
    const a = sx(Math.max(x.min, Math.min(b.x0, b.x1)));
    const c = sx(Math.min(x.max, Math.max(b.x0, b.x1)));
    if (c > a) parts.push(`<rect class="vg-band" x="${a.toFixed(1)}" y="${m.t}" width="${(c - a).toFixed(1)}" height="${ph}"/>`);
  }
  // y ticks
  let yt;
  if (y.log) {
    yt = [];
    for (let e = Math.ceil(y0 - 1e-9); e <= Math.floor(y1 + 1e-9); e++) yt.push(Math.pow(10, e));
    if (yt.length > 6) yt = yt.filter((_, i) => i % 2 === 0);
  } else {
    yt = niceTicks(y.min, y.max, Math.max(2, Math.floor(ph / 34)));
  }
  for (const v of yt) {
    const py = sy(v).toFixed(1);
    parts.push(`<line class="vg-gridline" x1="${m.l}" x2="${m.l + pw}" y1="${py}" y2="${py}"/>`);
    parts.push(`<text x="${m.l - 5}" y="${py}" dy="0.32em" text-anchor="end">${tickLabel(v)}</text>`);
  }
  for (const v of niceTicks(x.min, x.max, Math.max(2, Math.floor(pw / 58)))) {
    const px = sx(v).toFixed(1);
    parts.push(`<line class="vg-gridline" x1="${px}" x2="${px}" y1="${m.t}" y2="${m.t + ph}"/>`);
    parts.push(`<text x="${px}" y="${m.t + ph + 13}" text-anchor="middle">${tickLabel(v)}</text>`);
  }
  parts.push(`<rect class="vg-frame" x="${m.l}" y="${m.t}" width="${pw}" height="${ph}"/>`);
  parts.push(`<text class="vg-axis-title" x="${m.l + pw / 2}" y="${H - 5}" text-anchor="middle">${esc(x.label)}</text>`);
  parts.push(
    `<text class="vg-axis-title" transform="translate(11 ${m.t + ph / 2}) rotate(-90)" text-anchor="middle">${esc(y.label)}</text>`
  );
  parts.push(`<g clip-path="url(#${id})">`);
  for (const r of refs) {
    const py = sy(r.y).toFixed(1);
    parts.push(`<line class="vg-ref" x1="${m.l}" x2="${m.l + pw}" y1="${py}" y2="${py}"/>`);
  }
  for (const s of series) {
    let d = "";
    let pen = false;
    for (let i = 0; i < s.xs.length; i++) {
      const vy = s.ys[i];
      if (!Number.isFinite(vy) || !Number.isFinite(s.xs[i])) {
        pen = false;
        continue;
      }
      d += `${pen ? "L" : "M"}${sx(s.xs[i]).toFixed(1)} ${sy(vy).toFixed(1)}`;
      pen = true;
    }
    const cls = `vg-line${s.dash ? " vg-dash" : ""}${s.thin ? " vg-thin" : ""}`;
    parts.push(`<g class="${s.cls || ""}"><path class="${cls}" d="${d}"/></g>`);
  }
  if (Number.isFinite(cursor)) {
    const px = sx(cursor).toFixed(1);
    parts.push(`<line class="vg-cursor" x1="${px}" x2="${px}" y1="${m.t}" y2="${m.t + ph}"/>`);
  }
  parts.push("</g>");
  for (const r of refs) {
    if (!r.label) continue;
    const py = sy(r.y);
    if (py < m.t || py > m.t + ph) continue;
    parts.push(`<text x="${m.l + pw - 4}" y="${(py - 4).toFixed(1)}" text-anchor="end">${esc(r.label)}</text>`);
  }
  parts.push("</svg>");
  return parts.join("");
}

/** A chart slot: <figure> with a caption, an SVG holder and a note line. */
export function figure(title, sub) {
  const holder = h("div", {});
  const note = h("div", { class: "vg-note" });
  const el = h(
    "figure",
    { class: "vg-chart" },
    h("figcaption", {}, title, sub ? h("small", {}, " " + sub) : null),
    holder,
    note
  );
  return { el, holder, note, width: () => holder.clientWidth || el.clientWidth };
}
