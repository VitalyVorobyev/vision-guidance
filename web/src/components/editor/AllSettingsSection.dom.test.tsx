// @vitest-environment happy-dom
/** The form of all settings, built from the schema that the server sends. */
import { act, useState } from "react";
import { type Root, createRoot } from "react-dom/client";
import { type JsonSchema, fieldAt, fieldsAt } from "@vitavision/forms";
import { TooltipProvider } from "@vitavision/ui";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import e4 from "../../types/__fixtures__/runResponse.e4";
import g7 from "../../types/__fixtures__/runResponse.g7";
import schema from "../../types/__fixtures__/scenarioSchema";
import { AS_LIST, GROUPS, KIND, LEFT_OUT, fieldMessages, hiddenFields, schemaFor, settingsGroups, unreadSettings } from "../../lib/allSettings";
import { ApiRequestError } from "../../lib/apiError";
import type { ConfigError, RunResponse, ScenarioConfig, TaskKind } from "../../types/api";
import { startPose, withTask } from "../../lib/runFamily";
import { laserOf } from "./shared";

const configOf = (run: unknown) => structuredClone((run as RunResponse).log.config) as unknown as ScenarioConfig;
const contour = configOf(e4);
const platform = configOf(g7);
const laser: ScenarioConfig = { ...contour, task: { kind: "seam", seam_kind: "tilted_plane_seam", laser: laserOf(contour) } as never };
const LAW = { safety: { max_dropout_s: 0.5 }, dls: { lambda_max: 0.1 } };
const line = withTask(contour, { fidelity: "analytical" });
const TARGET = {
  kind: "set_point",
  controller: "ibvs",
  initial_object_pose: startPose(line),
  initial_offset_mm_deg: [0, 0, 0, 0],
  height_m: 0.35,
  pbvs: { gain_pos: 2, gain_rot: 2, converge_pos_mm: 1, converge_rot_deg: 1, ...LAW },
  ibvs: { gain: 1, assumed_depth_m: 0.35, interaction_damping: 0.001, converge_pixel_rms: 1, ...LAW },
};
const target: ScenarioConfig = { ...line, task: TARGET as never };
const poseReach: ScenarioConfig = { ...contour, task: { kind: "pose_reach", law: "pbvs", use_estimator: true } as never };
const SCENARIOS = { contour, "contour, no images": line, target, laser, poseReach, platform };

const answers = { scenarioSchema: vi.fn(), scenarioConfig: vi.fn() };
vi.mock("../../api/client", () => ({
  api: { scenarioSchema: () => answers.scenarioSchema(), scenarioConfig: () => answers.scenarioConfig() },
}));

(globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;

let root: Root;
let page: HTMLElement;
let current: ScenarioConfig;
let unread: string[];
/** Takes another configuration, as a preset or a file does. */
let load: (next: ScenarioConfig) => Promise<void>;

/** Show the form of `draft`, made from `preset`. */
async function open(draft: ScenarioConfig, problems: ConfigError[] = [], preset = draft) {
  answers.scenarioConfig.mockResolvedValue(preset);
  // A new module has not loaded the schema yet.
  vi.resetModules();
  const { AllSettingsSection } = await import("./AllSettingsSection");
  function Form() {
    const [config, setConfig] = useState(draft);
    const [source, setSource] = useState("0");
    current = config;
    load = (next) => {
      answers.scenarioConfig.mockResolvedValue(next);
      return act(async () => {
        setConfig(next);
        setSource((n) => `${n}+`);
      });
    };
    return (
      <AllSettingsSection draft={config} update={setConfig} reset={setConfig} source={source} problems={problems} onUnread={(paths) => (unread = paths)} />
    );
  }
  await act(async () =>
    root.render(
      <TooltipProvider>
        <Form />
      </TooltipProvider>,
    ),
  );
}

const groupOf = (title: string) =>
  [...page.querySelectorAll("details")].find((d) => d.querySelector("summary span")!.textContent === title)!;
async function toggle(title: string) {
  const group = groupOf(title);
  await act(async () => {
    group.open = !group.open;
    group.dispatchEvent(new Event("toggle"));
  });
}
const control = (label: string) => page.querySelector<HTMLInputElement>(`[aria-label="${label}"]`);
async function type(input: HTMLInputElement, text: string) {
  await act(async () => {
    input.focus();
    Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, "value")!.set!.call(input, text);
    input.dispatchEvent(new Event("input", { bubbles: true }));
  });
  await act(async () => input.blur());
}
const button = (name: string) => [...page.querySelectorAll("button")].find((b) => b.textContent === name)!;

beforeEach(() => {
  answers.scenarioSchema.mockReset().mockResolvedValue(schema);
  page = document.body.appendChild(document.createElement("div"));
  root = createRoot(page);
});
afterEach(async () => {
  await act(async () => root.unmount());
  page.remove();
});

it("a setting that the configuration leaves out shows the value in use, and one entry of it can be changed", async () => {
  expect(contour.calibration_mismatch).not.toHaveProperty("ext_d_mm");
  await open(contour);
  await toggle("Stereo and calibration errors");
  expect(page.textContent).toContain("As in the scenario");
  const fields = [...page.querySelectorAll("fieldset")].find((f) => f.querySelector("legend")?.textContent?.startsWith("Shift of the external camera"))!;
  const entries = [...fields.querySelectorAll("input")];
  expect(entries.map((e) => e.value)).toEqual(["0", "0", "0"]);
  await type(entries[1]!, "5");
  expect(current.calibration_mismatch).toHaveProperty("ext_d_mm", [0, 5, 0]);
  expect(page.textContent).toContain("1 value differs");
});

describe("the layout and the schema agree", () => {
  const KINDS: TaskKind[] = ["planar_contour", "seam", "pose_reach", "part_following", "set_point"];
  const groups = (kind: TaskKind, from: JsonSchema = schema) => settingsGroups(from, { task: { kind } } as ScenarioConfig);

  it.each(KINDS)("every setting is in one group, except those left out on purpose: %s", (kind) => {
    const placed = groups(kind).flatMap((g) => g.fields);
    expect(new Set(placed).size).toBe(placed.length);
    expect(groups(kind).map((g) => g.id)).not.toContain("other");
    const own = fieldsAt(schema, "task", schema, { task: { kind } }).map((f) => `task.${f.key}`);
    const all = [...Object.keys(schema.properties!).filter((key) => key !== "task"), ...own, KIND];
    expect([...placed, ...LEFT_OUT].filter((path) => !path.startsWith("task.ibvs.")).sort()).toEqual(all.sort());
  });

  it("what a run does not read is left out for a reason", () => {
    // The scenario itself, and one setting that no run reads.
    expect(LEFT_OUT).toEqual(["id", "task.ibvs.assumed_depth_m"]);
  });

  it("a setting that the layout does not know comes last, one of the task with the task", () => {
    const spec = schema.$defs!.SeamSpec!;
    const newer: JsonSchema = {
      ...schema,
      properties: { ...schema.properties, brand_new: { type: "number" } },
      $defs: { ...schema.$defs, SeamSpec: { ...spec, properties: { ...spec.properties, brand_new: { type: "number" } } } },
    };
    expect(groups("seam", newer).slice(-1)[0]).toEqual({ id: "other", title: "Other settings", fields: ["brand_new"] });
    expect(groups("seam", newer).find((g) => g.id === "laser")!.fields).toEqual(["task.laser", "task.brand_new"]);
  });

  it("every path of the layout leads to a setting", () => {
    const paths = [...LEFT_OUT, ...Object.keys(AS_LIST), ...GROUPS.flatMap((g) => g.fields.filter((path) => path !== KIND)), ...Object.values(SCENARIOS).flatMap((c) => unreadSettings(c))];
    expect(paths.filter((path) => fieldAt(schema, path) === undefined)).toEqual([]);
  });
});

describe("what a run does not read is not offered", () => {
  const LAWS = ["pbvs", "ibvs"];
  const controllers = (cfg: ScenarioConfig) => schemaFor(schema, cfg).$defs!.PlanarContourSpec!.properties!.controller!.oneOf!.map((v) => v.const);

  it("a law for point targets on images", () => {
    expect(controllers(contour)).toEqual(["contour_closed_loop", "open_loop_baseline"]);
    expect(controllers(line)).toEqual(expect.arrayContaining(LAWS));
    // The value in use stays, so that the field does not look empty.
    expect(controllers(withTask(contour, { controller: "pbvs" }))).toContain("pbvs");
  });

  it("the settings of the other kinds of run", () => {
    const hides = (cfg: ScenarioConfig, path: string) => path in hiddenFields(cfg, []);
    expect(["task.contour", "render", "task.external_prior_mode"].filter((p) => hides(contour, p))).toEqual([]);
    expect(["task.initial_offset_mm_deg"].filter((p) => hides(line, p) || !hides(contour, p))).toEqual([]);
    expect(["render", "task.external_prior_mode", "task.shape_preset"].filter((p) => !hides(line, p))).toEqual([]);
    expect(["task.laser", "task.laser.control.search_enabled"].filter((p) => hides(laser, p))).toEqual([]);
    expect(["stereo_rig"].filter((p) => !hides(platform, p))).toEqual([]);
  });

  it.each(Object.entries(SCENARIOS))("no control for a setting without effect: %s", async (_, cfg) => {
    await open(cfg, LEFT_OUT.map((path) => ({ path, text: `${path} is wrong` })));
    const titles = [...page.querySelectorAll("summary span:first-child")].map((s) => s.textContent!);
    for (const title of titles) if (!groupOf(title).open) await toggle(title);
    expect(page.querySelectorAll("input").length).toBeGreaterThan(20);
    expect(control("Assumed depth")).toBeNull();
    expect(control("Id")).toBeNull();
  });
});

/** What `ScenarioConfig::ignored_settings` of `vg-eval` refuses when it is not at its default. */
const photometric = (cfg: ScenarioConfig): ScenarioConfig => ({ ...cfg, render: { ...cfg.render, shading: "photometric" } });
const lit = (cfg: ScenarioConfig): ScenarioConfig => ({ ...cfg, render: { ...cfg.render, shading: "lit", noise_std_dn: 2 }, timing: { ...cfg.timing, pixel_noise_std_px: 0.15 } });
const PART = ["task.part_elevation_mm", "task.part_tilt_deg"];
it.each<[string, ScenarioConfig, string[]]>([
  ["contour", lit(contour), ["timing.pixel_noise_std_px"]],
  ["contour, photometric", photometric(lit(contour)), ["timing.pixel_noise_std_px", "render.noise_std_dn"]],
  ["contour, no images", lit(line), PART],
  ["laser", lit(laser), ["timing.pixel_noise_std_px", "render.shading"]],
  ["platform", lit(platform), ["timing.pixel_noise_std_px"]],
  ["platform, photometric", photometric(lit(platform)), ["timing.pixel_noise_std_px", "render.noise_std_dn"]],
])("a setting that the server refuses because nothing reads it is not offered, but can be put back: %s", (_, cfg, refused) => {
  const unread = unreadSettings(cfg);
  expect(refused.filter((path) => !unread.includes(path))).toEqual([]);
  for (const path of refused) expect(path in hiddenFields(cfg, [{ path, text: `${path} has no effect` }])).toBe(false);
});

describe("a problem stands at its field", () => {
  const at = (cfg: ScenarioConfig, ...paths: string[]) => {
    const problems = paths.map((path) => ({ path, text: `<${path}>` }));
    return fieldMessages(schema, cfg, hiddenFields(cfg, problems), problems);
  };

  it("or at the block or the list that holds it", () => {
    expect(at(contour, "timing.camera_fps")).toEqual({ "timing.camera_fps": "<timing.camera_fps>" });
    expect(at(contour, "render.glare_spots.1.radius_mm")).toEqual({ "render.glare_spots": "<render.glare_spots.1.radius_mm>" });
    const off = { ...contour, timing: { ...contour.timing, pipeline_latency: null } } as ScenarioConfig;
    expect(at(off, "timing.pipeline_latency.transport_s")).toEqual({ "timing.pipeline_latency": "<timing.pipeline_latency.transport_s>" });
  });

  it("two at one field are both said", () => {
    expect(at(contour, "render.glare_spots.0.radius_mm", "render.glare_spots.1.radius_mm")["render.glare_spots"]).toBe(
      "<render.glare_spots.0.radius_mm> <render.glare_spots.1.radius_mm>",
    );
  });

  it("also at one that the run does not read, and at none for a rule between settings", () => {
    expect(at(contour, "task.initial_offset_mm_deg")).toEqual({ "task.initial_offset_mm_deg": "<task.initial_offset_mm_deg>" });
    expect(at(contour, "")).toEqual({});
  });

  it("and opens its group", async () => {
    const text = "timing.camera_fps must be within [1, 200] Hz";
    await open(contour, [{ path: "timing.camera_fps", text }]);
    const group = groupOf("Frame rate, delay and lost frames");
    expect(group.open).toBe(true);
    expect(group.querySelector("summary")!.textContent).toContain("1 problem");
    expect(group.querySelector("[role=alert]")!.textContent).toBe(text);
    expect(control("Camera fps")!.getAttribute("aria-invalid")).toBe("true");
    expect(groupOf("Arm").open).toBe(false);
  });
});

it("an edit changes its own setting, says so, and can be taken back", async () => {
  await open(contour);
  expect(page.textContent).toContain(`As in the scenario ${contour.id}.`);
  await type(control("Duration")!, "7");
  expect(current).toEqual({ ...contour, duration_s: 7 });
  expect(page.textContent).toContain("1 value differs");
  expect(groupOf("Run").querySelector("summary")!.textContent).toContain("1 changed");
  await act(async () => button("Reset all").click());
  expect(current).toEqual(contour);
  expect(control("Duration")!.value).toBe(String(contour.duration_s));
});

it("the name of a saved scenario is no change, and a reset keeps it", async () => {
  const named = { ...contour, custom_title: "Mine", seed: 5 };
  await open(named, [], contour);
  expect(page.textContent).toContain("1 value differs");
  await act(async () => button("Reset all").click());
  expect(current).toEqual({ ...contour, custom_title: "Mine" });
});

it("an absent value is the same as one that was switched off", async () => {
  await open({ ...contour, gate: { ...contour.gate, max_final_pos_mm: null } } as ScenarioConfig, [], {
    ...contour,
    gate: Object.fromEntries(Object.entries(contour.gate).filter(([key]) => key !== "max_final_pos_mm")),
  } as unknown as ScenarioConfig);
  expect(page.textContent).toContain("As in the scenario");
});

it("a number that the page cannot hold is refused at its field", async () => {
  await open(contour);
  await type(control("Seed")!, "9007199254740993");
  expect(current.seed).toBe(contour.seed);
  expect(groupOf("Run").querySelector("[role=alert]")!.textContent).toContain("The largest number this page keeps exactly");
  await type(control("Seed")!, "8");
  expect(current.seed).toBe(8);
  expect(page.querySelector("[role=alert]")).toBeNull();
});

const FRAMES_GROUP = "Frame rate, delay and lost frames";

describe("input that is not used", () => {
  const other = { ...contour, id: "e3_dynamic_sinusoidal", seed: 77 } as ScenarioConfig;

  it("goes when another configuration is loaded", async () => {
    await open(contour);
    await type(control("Seed")!, "-1");
    expect(unread).toEqual(["seed"]);
    expect(control("Seed")!.value).toBe("-1");
    await load(other);
    expect(unread).toEqual([]);
    expect(control("Seed")!.value).toBe("77");
    expect(page.querySelector("[role=alert]")).toBeNull();
  });

  it("can be taken back with all settings when it is the only change", async () => {
    await open(contour);
    expect(button("Reset all").disabled).toBe(true);
    await type(control("Seed")!, "-1");
    await act(async () => button("Reset all").click());
    expect(unread).toEqual([]);
    expect(control("Seed")!.value).toBe(String(contour.seed));
    expect(current).toEqual(contour);
  });

  it("holds the run back also when the page cannot hold the number", async () => {
    await open(contour);
    await type(control("Seed")!, "9007199254740993");
    expect(unread).toEqual(["seed"]);
    await load(other);
    expect(unread).toEqual([]);
    expect(page.textContent).not.toContain("The value is still");
    await type(control("Seed")!, "9007199254740993");
    // Typing the value in use again settles it.
    await type(control("Seed")!, "77");
    expect(unread).toEqual([]);
  });

  it("an emptied field that needs a number keeps the value in use", async () => {
    await open(contour);
    await toggle(FRAMES_GROUP);
    for (const label of ["Duration", "Camera fps"]) {
      const before = control(label)!.value;
      await type(control(label)!, "");
      expect(current).toEqual(contour);
      expect(unread).toHaveLength(1);
      expect(page.querySelector("[role=alert]")!.textContent).toBe(`This setting needs a number. The value in use is still ${before}.`);
      await type(control(label)!, before);
      expect(unread).toEqual([]);
    }
  });

  it("an emptied limit is removed", async () => {
    await open(contour);
    await toggle("Limits for a passed run");
    await type(control("Max tilt rms")!, "");
    expect(current.gate.max_tilt_rms_deg ?? null).toBeNull();
    expect(unread).toEqual([]);
  });
});

it("a limit of an error that the run does not measure is shown while it is set", async () => {
  await open({ ...target, gate: { ...target.gate, max_tilt_rms_deg: 50 } });
  await toggle("Limits for a passed run");
  expect(groupOf("Limits for a passed run").textContent).toContain("This kind of run does not measure this error");
  await type(control("Max tilt rms")!, "");
  expect(control("Max tilt rms")).toBeNull();
  expect(current.gate.max_tilt_rms_deg ?? null).toBeNull();
});

it("a block that is switched on and off again leaves the configuration as it was", async () => {
  const { render_occlusion_window: _, ...without } = contour as unknown as Record<string, unknown>;
  await open(without as unknown as ScenarioConfig);
  await toggle(FRAMES_GROUP);
  const flip = () => {
    const names = [...groupOf(FRAMES_GROUP).querySelectorAll<HTMLElement>('[role="switch"]')];
    const block = names.find((b) => b.closest("label, div")!.textContent!.startsWith("Pipeline latency"))!;
    return act(async () => block.click());
  };
  await flip();
  expect(current.timing.pipeline_latency).toBeTruthy();
  await flip();
  expect(JSON.stringify(current)).toBe(JSON.stringify(without));
});

it("what is not a list does not replace a list", async () => {
  await open(contour);
  await toggle("Images");
  const spots = groupOf("Images").querySelector<HTMLTextAreaElement>('textarea[aria-label="Glare spots"]')!;
  await act(async () => {
    Object.getOwnPropertyDescriptor(HTMLTextAreaElement.prototype, "value")!.set!.call(spots, "5");
    spots.dispatchEvent(new Event("input", { bubbles: true }));
  });
  await act(async () => spots.blur());
  expect(current.render.glare_spots).toEqual(contour.render.glare_spots);
  expect(groupOf("Images").textContent).toContain("This has to be a list");
});

it("a text that is no JSON stays in its field, and the Editor is told", async () => {
  await open(contour);
  await toggle("Images");
  const spots = groupOf("Images").querySelector<HTMLTextAreaElement>('textarea[aria-label="Glare spots"]')!;
  await act(async () => {
    Object.getOwnPropertyDescriptor(HTMLTextAreaElement.prototype, "value")!.set!.call(spots, "[{");
    spots.dispatchEvent(new Event("input", { bubbles: true }));
  });
  expect(unread).toEqual(["render.glare_spots"]);
  expect(current).toEqual(contour);
  // A closed group forgets it: the draft has the value before.
  await toggle("Images");
  expect(unread).toEqual([]);
});

it("a schema that cannot be loaded is said, and can be asked for again", async () => {
  answers.scenarioSchema.mockRejectedValueOnce(new ApiRequestError(null, ["Cannot reach the Studio server."]));
  await open(contour);
  expect(page.textContent).toContain("The list of settings could not be loaded");
  expect(page.textContent).toContain("Cannot reach the Studio server.");
  await act(async () => button("Try again").click());
  expect(groupOf("Run").open).toBe(true);
});
