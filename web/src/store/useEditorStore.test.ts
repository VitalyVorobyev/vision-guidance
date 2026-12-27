import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { ApiRequestError } from "../lib/apiError";
import { partPlane, withTask } from "../lib/runFamily";
import type { ChangeTaskResponse, KeptSettings, PreviewSceneResponse, ScenarioConfig, Task, TaskChange } from "../types/api";

/** Check requests the test answers by hand, in any order. */
const pending: {
  config: ScenarioConfig;
  resolve: (r: PreviewSceneResponse) => void;
  reject: (e: unknown) => void;
}[] = [];

/** Requests to read JSON text, answered by hand too. */
const reads: { text: string; resolve: (c: ScenarioConfig, leftOut?: string[]) => void; reject: (e: unknown) => void }[] = [];

/** Requests for a preset, answered by hand too. */
const presets: { slug: string; resolve: (c: ScenarioConfig) => void; reject: (e: unknown) => void }[] = [];

/** Changes of the task, answered by hand too. */
const changes: { config: ScenarioConfig; change: TaskChange; kept: KeptSettings; resolve: (r: ChangeTaskResponse) => void }[] = [];

vi.mock("../api/client", () => ({
  api: {
    previewScene: (config: ScenarioConfig) =>
      new Promise((resolve, reject) => pending.push({ config, resolve, reject })),
    readConfig: (text: string) =>
      new Promise((resolve, reject) =>
        reads.push({ text, resolve: (config, left_out = []) => resolve({ config, left_out, notes: [] }), reject }),
      ),
    changeTask: (config: ScenarioConfig, change: TaskChange, kept: KeptSettings) =>
      new Promise((resolve) => changes.push({ config, change, kept, resolve })),
    scenarioConfig: (slug: string) =>
      new Promise((resolve, reject) => presets.push({ slug, resolve, reject })),
  },
}));

const { CHECK_DELAY_MS, buildCliCommand, numbered, slugifyTitle, useEditorStore } = await import("./useEditorStore");

function sampleConfig(): ScenarioConfig {
  return {
    id: "e4_eye_in_hand_contour_follow",
    task: { kind: "planar_contour", fidelity: "synthetic_image" } as Task,
    seed: 501,
    dt_s: 0.01,
    duration_s: 3.2,
    object_motion: { type: "static" },
    timing: {
      camera_fps: 20,
      delay_s: 0.015,
      jitter_s: 0,
      dropout_windows: [],
      random_dropout_prob: 0,
      pixel_noise_std_px: 0.15,
    },
    calibration_mismatch: {
      eih_dx_mm: 0,
      eih_dy_mm: 0,
      eih_dz_mm: 0,
      eih_dyaw_deg: 0,
    },
    actuator: {
      velocity_scale: 0.5,
      accel_scale: 0.6,
      position_margin_rad: 0.05,
      tau_servo_s: 0,
      command_delay_steps: 0,
      repeatability_std_rad: 0,
      joint_bias_rad: [],
    },
    render_occlusion_window: null,
    render: {
      bg_dn: 42,
      fg_dn: 192,
      edge_sigma_mm: 0.24,
      grad_x_dn_per_m: 15,
      noise_std_dn: 2,
      occlusion_rect_px: null,
      fg_texture_amp_dn: 0,
      bg_texture_amp_dn: 0,
      texture_freq_per_mm: 0.25,
      glare_spots: [],
      motion_blur_samples: 1,
      shading: "lit",
    },
    custom_title: "Steep V-Groove Test",
    gate: {
      max_cross_track_rms_mm: 0.6,
      max_final_pos_mm: null,
      max_yaw_rms_deg: 2.5,
      max_standoff_rms_mm: 0.6,
    },
  };
}

describe("useEditorStore helpers", () => {
  it("slugifies titles cleanly and formats reproducible CLI commands", () => {
    expect(slugifyTitle("Steep V-Groove Test!")).toBe("steep_v_groove_test");
    expect(buildCliCommand(sampleConfig())).toBe(
      "cargo run --release -p vg-cli -- run --config steep_v_groove_test.json",
    );
    const stereo = withTask({ ...sampleConfig(), stereo_rig: "wrist_stereo" }, { part_elevation_mm: 60, part_tilt_deg: [6, -4] });
    expect(buildCliCommand(stereo)).toBe(
      "cargo run --release -p vg-cli -- run --config steep_v_groove_test.json --stereo wrist --elevation-mm 60 --tilt-deg 6,-4",
    );
    expect(buildCliCommand(sampleConfig(), { name: "bench-2" })).toMatch(/ --cell bench-2\.json$/);
    const bench = { name: "bench-2", built_in: true };
    expect(buildCliCommand(sampleConfig(), bench)).toMatch(/ --cell assets\/cells\/bench-2\.json$/);
    expect(buildCliCommand(sampleConfig(), { name: "Bob's arm; rm x" })).toMatch(/ --cell 'Bob'\\''s arm; rm x\.json'$/);
  });
});

describe("the server decides whether the draft is valid", () => {
  const accepted = { image_width: 320 } as unknown as PreviewSceneResponse;
  const flush = () => vi.advanceTimersByTimeAsync(0);
  const store = () => useEditorStore.getState();

  beforeEach(() => {
    vi.useFakeTimers();
    pending.length = 0;
    reads.length = 0;
    presets.length = 0;
    useEditorStore.setState({ draft: sampleConfig(), entry: null, preview: null });
    void store().requestPreview();
  });
  afterEach(() => vi.useRealTimers());

  it("is checking until the server answers, then valid with a preview", async () => {
    expect(store().check).toEqual({ state: "checking" });
    pending[0]!.resolve(accepted);
    await flush();
    expect(store().check).toEqual({ state: "valid" });
    expect(store().preview).toBe(accepted);
  });

  it("reports the server's messages for a refused configuration and keeps the last preview", async () => {
    pending[0]!.resolve(accepted);
    await flush();
    store().updateDraft((c) => withTask(c, { part_elevation_mm: 200 }));
    await vi.advanceTimersByTimeAsync(CHECK_DELAY_MS);
    pending[1]!.reject(new ApiRequestError(400, [{ path: "part_elevation_mm", text: "part_elevation_mm is out of range" }, "b"]));
    await flush();
    expect(store().check).toEqual({
      state: "invalid",
      messages: ["part_elevation_mm is out of range", "b"],
      problems: [{ path: "part_elevation_mm", text: "part_elevation_mm is out of range" }, { path: "", text: "b" }],
    });
    expect(store().preview).toBe(accepted);
  });

  it("calls a configuration unchecked, not invalid, when the server fails or is away", async () => {
    for (const status of [null, 403, 429, 500]) {
      void store().requestPreview();
      pending.pop()!.reject(new ApiRequestError(status, ["busy"]));
      await flush();
      expect(store().check).toEqual({ state: "unavailable", messages: ["busy"] });
    }
  });

  it("sends one request for a burst of edits and is not valid meanwhile", async () => {
    pending[0]!.resolve(accepted);
    await flush();
    for (const mm of [10, 20, 30]) store().updateDraft((c) => withTask(c, { part_elevation_mm: mm }));
    expect(store().check).toEqual({ state: "checking" });
    await vi.advanceTimersByTimeAsync(CHECK_DELAY_MS);
    expect(pending).toHaveLength(2);
    expect(partPlane(pending[1]!.config).part_elevation_mm).toBe(30);
  });

  it("ignores an answer about an older draft, even before the new one is sent", async () => {
    store().updateDraft((c) => ({ ...c, duration_s: 99 }));
    pending[0]!.resolve(accepted);
    await flush();
    expect(store().check).toEqual({ state: "checking" });
  });

  it("reads JSON text on the server before it becomes the draft", async () => {
    store().setRawJson('{"id":"x"}');
    expect(store().entry).toEqual({ state: "reading" });
    await vi.advanceTimersByTimeAsync(CHECK_DELAY_MS);
    expect(reads[0]!.text).toBe('{"id":"x"}');
    const read = { ...sampleConfig(), seed: 77 };
    reads[0]!.resolve(read);
    await flush();
    expect(store()).toMatchObject({ draft: read, entry: null, rawJson: '{"id":"x"}', check: { state: "checking" } });
    expect(pending.pop()!.config).toBe(read);
  });

  it("keeps broken text and the draft apart, and lets nothing overwrite the text", async () => {
    const draft = store().draft;
    store().setRawJson("{ broken");
    await vi.advanceTimersByTimeAsync(CHECK_DELAY_MS);
    expect(reads).toHaveLength(0);
    expect(store().entry).toMatchObject({ state: "refused" });
    store().updateDraft((c) => ({ ...c, seed: 1 }));
    store().formatRawJson();
    expect(store().saveCurrent("x")).toBeNull();
    expect(store()).toMatchObject({ rawJson: "{ broken", draft });
  });

  it("ignores what the server read from older text", async () => {
    void store().openText('{"id":"old"}');
    void store().openText('{"id":"new"}');
    reads[1]!.reject(new ApiRequestError(null, ["no server"]));
    reads[0]!.resolve(sampleConfig());
    await flush();
    expect(store().entry).toEqual({ state: "unavailable", messages: ["no server"] });
  });

  it("says why a preset could not be loaded", async () => {
    void store().loadPreset("e4_eye_in_hand_contour_follow");
    presets[0]!.reject(new ApiRequestError(null, ["no server"]));
    await flush();
    expect(store().loadError).toEqual({ slug: "e4_eye_in_hand_contour_follow", messages: ["no server"] });
    expect(store().loadingConfig).toBe(false);
  });

  it("ignores a late refusal of an older draft", async () => {
    store().updateDraft((c) => ({ ...c, duration_s: 2 }));
    await vi.advanceTimersByTimeAsync(CHECK_DELAY_MS);
    pending[1]!.resolve(accepted);
    pending[0]!.reject(new ApiRequestError(400, ["about the older draft"]));
    await flush();
    expect(store().check).toEqual({ state: "valid" });
  });

  it("drops the verdict about the draft once other text is typed", async () => {
    store().setRawJson("{ half typed");
    pending[0]!.resolve(accepted);
    await flush();
    expect(store()).toMatchObject({ check: { state: "checking" }, preview: null });
  });

  it("asks about the draft that saving changed", async () => {
    pending[0]!.resolve(accepted);
    await flush();
    vi.stubGlobal("window", { localStorage: { getItem: () => null, setItem: () => {} } });
    store().saveCurrent("Another title");
    vi.unstubAllGlobals();
    expect(store().check).toEqual({ state: "checking" });
    expect(pending[1]!.config.custom_title).toBe("Another title");
  });

  it("shows the preset picked last, whichever answers first", async () => {
    void store().loadPreset("a");
    void store().loadPreset("b");
    presets[0]!.reject(new ApiRequestError(null, ["late"]));
    await flush();
    expect(store()).toMatchObject({ loadingConfig: true, loadError: null });
    useEditorStore.setState({ notes: ["about the text before"] });
    presets[1]!.resolve({ ...sampleConfig(), id: "b" });
    await flush();
    expect(store()).toMatchObject({ loadingConfig: false, draft: { id: "b" }, notes: [] });
  });

  const newer: Record<string, () => void> = {
    "an imported file": () => void store().openText('{"id":"mine"}'),
    "text being typed": () => store().setRawJson("{ half typed"),
    "an edit in the form": () => store().updateDraft((c) => ({ ...c, seed: 9 })),
  };
  for (const [what, act] of Object.entries(newer)) {
    it(`does not replace ${what} with a preset asked for before`, async () => {
      void store().loadPreset("slow");
      act();
      const { rawJson, draft } = store();
      presets[0]!.resolve({ ...sampleConfig(), id: "slow" });
      await flush();
      expect(store()).toMatchObject({ rawJson, draft, loadingConfig: false });
    });
  }

  it("keeps a preset asked for after the text it replaces", async () => {
    void store().openText('{"id":"mine"}');
    void store().loadPreset("later");
    presets[0]!.resolve({ ...sampleConfig(), id: "later" });
    await flush();
    reads[0]!.resolve({ ...sampleConfig(), id: "mine" });
    await flush();
    expect(store()).toMatchObject({ draft: { id: "later" }, entry: null });
  });

  it("keeps what the server left out or changed in the text, also after an edit in the form", async () => {
    const config = { ...sampleConfig(), seed: 9007199254740992 };
    // None of these can be told from a setting that the server leaves out of its answer as empty.
    const unknown = { warp_drive: null, yaw_deg: 0, distractor_styles: [] };
    const refusals = Object.keys(unknown).map((path) => ({ path, text: `${path} is not a setting` }));
    void store().openText(JSON.stringify({ ...config, ...unknown }).replace("9007199254740992", "9007199254740993"));
    reads[0]!.reject(new ApiRequestError(400, refusals));
    await flush();
    void store().readText(true);
    reads[1]!.resolve(config);
    await flush();
    store().updateDraft((c) => ({ ...c, dt_s: 0.02 }));
    expect(store().notes.slice(0, 3)).toEqual(refusals.map((r) => r.text));
    expect(store().notes).toHaveLength(4);
    expect(store().notes[3]).toContain("seed was read as");
    void store().openText(JSON.stringify(config));
    expect(store().notes).toEqual([]);
  });

  it("names the blocks that an older configuration had and its run never read", async () => {
    void store().openText(JSON.stringify(sampleConfig()));
    reads[0]!.resolve(sampleConfig(), ["custom_scene is left out: this configuration is older."]);
    await flush();
    expect(store().notes).toEqual(["custom_scene is left out: this configuration is older."]);
  });
});

describe("a change of the task", () => {
  const edit = (seed: number) => useEditorStore.getState().updateDraft((c) => ({ ...c, seed }));
  const point = (cfg: ScenarioConfig): ScenarioConfig => ({ ...cfg, task: { kind: "set_point" } as Task });
  const kept: KeptSettings = { tasks: [sampleConfig().task] };
  const flush = () => new Promise((resolve) => setTimeout(resolve));
  const base = sampleConfig();

  beforeEach(() => {
    changes.length = presets.length = reads.length = 0;
    useEditorStore.setState({ draft: base, entry: null, kept: { tasks: [] }, changeError: null });
  });

  it("does not take back what the user edited meanwhile", async () => {
    const done = useEditorStore.getState().changeTask({ kind: "set_point" });
    await flush();
    edit(7);
    changes[0]!.resolve({ config: point(base), kept });
    await flush();
    expect(changes[1]!.config.seed).toBe(7);
    changes[1]!.resolve({ config: point(changes[1]!.config), kept });
    await done;
    expect(useEditorStore.getState()).toMatchObject({ draft: { ...point(base), seed: 7 }, kept });
  });

  it("is made after the one before, on its result", async () => {
    const { changeTask } = useEditorStore.getState();
    void changeTask({ kind: "set_point" });
    const done = changeTask({ kind: "seam" });
    await flush();
    expect(changes).toHaveLength(1);
    changes[0]!.resolve({ config: point(base), kept });
    await flush();
    expect(changes[1]).toMatchObject({ config: point(base), change: { kind: "seam" }, kept });
    changes[1]!.resolve({ config: base, kept: { tasks: [] } });
    await done;
  });

  it("is dropped when another configuration is loaded, and the preset asked for before is", async () => {
    const other = { ...base, id: "other" };
    const done = useEditorStore.getState().changeTask({ kind: "set_point" });
    await flush();
    void useEditorStore.getState().loadPreset("other");
    changes[0]!.resolve({ config: point(base), kept });
    await done;
    expect(useEditorStore.getState().draft).toEqual(base);
    presets[0]!.resolve(other);
    await flush();
    expect(useEditorStore.getState()).toMatchObject({ draft: other, kept: { tasks: [] } });

    void useEditorStore.getState().loadPreset("late");
    const chosen = useEditorStore.getState().changeTask({ kind: "set_point" });
    presets[1]!.resolve({ ...base, id: "late" });
    await flush();
    changes[1]!.resolve({ config: point(other), kept });
    await chosen;
    expect(useEditorStore.getState().draft).toEqual(point(other));
  });
});

describe("saved scenarios in the browser's storage", () => {
  it("lists the usable ones and skips the rest", async () => {
    const good = { id: "a", name: "A", updatedAt: "", config: sampleConfig() };
    const stored = JSON.stringify([null, 3, {}, { id: "b", name: "B", config: null }, good]);
    vi.stubGlobal("window", { localStorage: { getItem: () => stored } });
    vi.resetModules();
    const fresh = await import("./useEditorStore");
    vi.unstubAllGlobals();
    expect(fresh.useEditorStore.getState().savedScenarios).toEqual([good]);
  });

  /** Two tabs with one storage. Without its event, as if it had not arrived yet. */
  async function twoTabs(names: string[] = []) {
    let stored = JSON.stringify(names.map((name) => ({ id: name, name, updatedAt: "", config: sampleConfig() })));
    vi.stubGlobal("window", { localStorage: { getItem: () => stored, setItem: (_: string, v: string) => void (stored = v) } });
    const open = async () => {
      vi.resetModules();
      const { useEditorStore: tab } = await import("./useEditorStore");
      tab.setState({ draft: sampleConfig() });
      return tab.getState();
    };
    return { a: await open(), b: await open(), stored: () => (JSON.parse(stored) as { name: string }[]).map((s) => s.name) };
  }

  it("keeps what another tab has saved or deleted since", async () => {
    const { a, b, stored } = await twoTabs(["old", "older"]);
    a.saveCurrent("from a");
    a.deleteSaved("old");
    b.saveCurrent("from b");
    expect(stored()).toEqual(["from b", "from a", "older"]);
    b.deleteSaved("older");
    expect(stored()).toEqual(["from b", "from a"]);
    vi.unstubAllGlobals();
  });

  it("does not make a long name longer", async () => {
    expect(numbered("part", 2)).toBe("part (2)");
    for (const name of ["x".repeat(80), "x".repeat(77), "🔧".repeat(80)]) {
      expect([...numbered(name, 2)]).toHaveLength([...name].length);
      expect([...numbered(name, 10)]).toHaveLength([...name].length);
    }
    const long = `${"x".repeat(76)}🔧yz`;
    const { a, b, stored } = await twoTabs([]);
    a.saveCurrent(long);
    const short = `${"x".repeat(75)} (2)`;
    expect(b.saveCurrent(long)).toMatchObject({ saved: { name: short, config: { custom_title: short } }, taken: long });
    expect(stored()).toEqual([short, long]);
    vi.unstubAllGlobals();
  });

  it("replaces a scenario of the same name only if this tab knows it", async () => {
    const { a, b, stored } = await twoTabs(["part"]);
    expect(a.saveCurrent("part")).toMatchObject({ saved: { name: "part" }, taken: null });
    expect(stored()).toEqual(["part"]);
    // The one that this tab found when it opened is gone; another edit has its name.
    expect(b.saveCurrent("part")).toMatchObject({ saved: { name: "part (2)" }, taken: "part" });
    expect(b.saveCurrent("part (2)")).toMatchObject({ saved: { name: "part (2)" }, taken: null });
    expect(stored()).toEqual(["part (2)", "part"]);
    vi.unstubAllGlobals();
  });
});
