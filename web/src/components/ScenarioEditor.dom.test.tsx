// @vitest-environment happy-dom
import { type ReactElement, act } from "react";
import { type Root, createRoot } from "react-dom/client";
import { Toaster, TooltipProvider } from "@vitavision/ui";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { ApiRequestError } from "../lib/apiError";
import { withTask } from "../lib/runFamily";
import type { ChangeTaskResponse, ControllerMode, KeptSettings, PreviewSceneResponse, ReadConfigResponse, RunResponse, ScenarioConfig, ScenarioDescriptor, SeamSpec, Surface3D, Task, TaskChange, TaskKind } from "../types/api";
import { laserOf } from "./editor/shared";
import e4 from "../types/__fixtures__/runResponse.e4";
import g7 from "../types/__fixtures__/runResponse.g7";
import schema from "../types/__fixtures__/scenarioSchema";

const configOf = (run: unknown) => structuredClone((run as RunResponse).log.config) as unknown as ScenarioConfig;
const planar = configOf(e4);
const platform = configOf(g7);
const seamTask = (seam: Partial<SeamSpec>): Task => ({
  kind: "seam",
  laser: laserOf(planar),
  laser_mismatch: { normal_tilt_deg: 0, offset_mm: 0 },
  ...seam,
});
/** As the server logs it when the scenario's own surface was used. */
const laserRun: ScenarioConfig = { ...planar, id: "e5_tilted_plane_laser", task: seamTask({ seam_kind: "tilted_plane_seam" }) };
const surface_3d: Surface3D = {
  kind: "tilted_plane_seam",
  origin_world_m: [0.5, 0, 0.015],
  tilt_x_deg: 9,
  tilt_y_deg: -10,
  seam_half_length_m: 0.14,
  groove_depth_m: 0.0035,
  groove_half_width_m: 0.0055,
};
const laser: ScenarioConfig = { ...laserRun, task: seamTask({ surface_3d }) };

/** What the Editor reads of a preview, in the built-in cell. */
const accepted = {
  cell: { id: { name: "built-in", content_hash: "0" } },
  cell_notes: { mismatch: [], ignored: [], unused: [] },
  changes: [],
  notes: [],
} as unknown as PreviewSceneResponse;

/** Requests the tests answer by hand. */
interface Pending<T> {
  sent: unknown;
  resolve: (v: T) => void;
  reject: (e: unknown) => void;
}
const reads: Pending<ReadConfigResponse>[] = [];
const previews: Pending<PreviewSceneResponse>[] = [];
const runs: Pending<RunResponse>[] = [];
const presets: Pending<ScenarioConfig>[] = [];
const changes: Pending<ChangeTaskResponse>[] = [];
const ask = <T,>(queue: Pending<T>[]) => (sent: unknown) =>
  new Promise<T>((resolve, reject) => queue.push({ sent, resolve, reject }));

vi.mock("../api/client", () => ({
  api: {
    readConfig: ask(reads),
    previewScene: ask(previews),
    runConfig: ask(runs),
    scenarioConfig: ask(presets),
    changeTask: (config: ScenarioConfig, change: TaskChange, kept: KeptSettings) => ask(changes)({ config, change, kept }),
    scenarioSchema: async () => schema,
    workpieces: () => new Promise(() => {}),
    robot: () => new Promise(() => {}),
  },
}));
vi.mock("./EditorPreview3D", () => ({ EditorPreview3D: () => null }));

const { useEditorStore } = await import("../store/useEditorStore");
type SavedCustomScenario = import("../store/useEditorStore").SavedCustomScenario;
const { useGuidanceStore } = await import("../store/useGuidanceStore");
const { useCellStore } = await import("../store/useCellStore");
const { ScenarioEditor } = await import("./ScenarioEditor");
const { ComparePanel } = await import("./ComparePanel");
const { SweepPanel } = await import("./SweepPanel");
const { SetupTab } = await import("./SettingsTabs");
const { TaskTab } = await import("./TaskTab");
const { RangeField } = await import("./editor/shared");

(globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;

let root: Root;
let page: HTMLElement;

const show = (el: ReactElement) => act(async () => root.render(<TooltipProvider>{el}</TooltipProvider>));
const button = (name: string) =>
  [...page.querySelectorAll("button")].find((b) => b.textContent?.trim() === name || b.getAttribute("aria-label") === name)!;
const badge = () => page.querySelector('[data-testid="config-check"]')!.textContent!.trim();
const numberInputs = () =>
  [...page.querySelectorAll<HTMLInputElement>("[role=tabpanel] input")].filter((i) => i.type !== "file" && !i.readOnly);
const byLabel = (label: string) => {
  const l = [...page.querySelectorAll("label")].find((x) => x.textContent?.trim() === label);
  return (l?.control ?? page.querySelector(`#${CSS.escape(l?.htmlFor ?? "none")}`)) as HTMLInputElement;
};

async function type(input: HTMLInputElement | HTMLTextAreaElement, text: string) {
  const proto = input instanceof HTMLTextAreaElement ? HTMLTextAreaElement : HTMLInputElement;
  await act(async () => {
    input.focus();
    Object.getOwnPropertyDescriptor(proto.prototype, "value")!.set!.call(input, text);
    input.dispatchEvent(new Event("input", { bubbles: true }));
  });
}

/** The saved scenarios of this browser, as another tab writes them. */
function store(saved: SavedCustomScenario[]) {
  const key = "vg-custom-scenarios-v1";
  localStorage.setItem(key, JSON.stringify(saved));
  window.dispatchEvent(new StorageEvent("storage", { key }));
}

/** Show the Editor with `draft`, judged valid by the server. */
async function openEditor(draft: ScenarioConfig, section: "task" | "scene" | "sensors" | "control" | "all" | "json" = "task") {
  store([{ id: "s1", name: "Saved one", updatedAt: "", config: draft }]);
  useEditorStore.setState({
    draft: structuredClone(draft),
    rawJson: JSON.stringify(draft, null, 2),
    entry: null,
    notes: [],
    remarks: [],
    kept: { tasks: [] },
    changeError: null,
    loadError: null,
    saveError: null,
    activeSection: section,
    check: { state: "valid" },
  });
  await show(<ScenarioEditor />);
}

beforeEach(() => {
  vi.useFakeTimers();
  for (const queue of [reads, previews, runs, presets, changes]) queue.length = 0;
  useGuidanceStore.setState({ running: false, error: null, runData: null });
  page = document.body.appendChild(document.createElement("div"));
  root = createRoot(page);
});
afterEach(async () => {
  await act(async () => root.unmount());
  page.remove();
  vi.useRealTimers();
});

describe("a number the user types", () => {
  for (const [name, draft] of Object.entries({ planar, laser, platform })) {
    for (const section of ["task", "scene", "sensors", "control"] as const) {
      it(`reaches the draft whatever it is, and stays on screen: ${name}, ${section}`, async () => {
        await openEditor(draft, section);
        const count = numberInputs().length;
        for (let i = 0; i < count; i++) {
          const input = numberInputs()[i]!;
          const label = input.labels?.[0]?.textContent ?? input.getAttribute("aria-label") ?? String(i);
          for (const text of ["-98765.5", "98765.5"]) {
            const before = useEditorStore.getState().draft;
            await type(input, text);
            expect(useEditorStore.getState().draft, `${label} = ${text}`).not.toBe(before);
          }
          await act(async () => input.blur());
          expect(numberInputs()[i]!.value, label).toBe("98765.5");
        }
        expect(section === "sensors" || count > 0).toBe(true);
      });
    }
  }

  it("shows the server's message when it is out of range", async () => {
    await openEditor(planar);
    await type(byLabel("Duration (s)"), "99");
    await act(async () => vi.advanceTimersByTime(1000));
    expect((previews[0]!.sent as ScenarioConfig).duration_s).toBe(99);
    await act(async () => previews[0]!.reject(new ApiRequestError(400, ["duration_s must be within [0.2, 30.0] s"])));
    expect(badge()).toBe("Invalid");
    expect(page.textContent).toContain("duration_s must be within [0.2, 30.0] s");
  });
});

it("a refused input of the form of all settings holds the run back until another scenario or cell is there", async () => {
  const seed = () => page.querySelector<HTMLInputElement>('[aria-label="Seed"]')!;
  const other = { ...planar, seed: 77 };
  const refuse = async () => {
    await type(seed(), "-1");
    await act(async () => seed().blur());
    expect(button("Run in Studio").disabled).toBe(true);
    expect(page.textContent).toContain("Correct or reset it before a run: seed.");
  };
  const free = () => {
    expect(seed().value).toBe("77");
    expect(page.textContent).not.toContain("An input is not used");
    expect(button("Run in Studio").disabled).toBe(false);
  };
  await openEditor(planar, "all");
  await refuse();
  void useEditorStore.getState().loadPreset("other");
  await act(async () => presets[presets.length - 1]!.resolve(other));
  await act(async () => previews[previews.length - 1]!.resolve(accepted));
  free();
  await refuse();
  await act(async () => useCellStore.setState({ selected: { name: "bench", content_hash: "1" } as never }));
  // The scenario of the new cell, for the draft and for the comparison with it.
  await act(async () => presets.forEach((p) => p.resolve(other)));
  await act(async () => previews[previews.length - 1]!.resolve(accepted));
  free();
  await act(async () => useCellStore.setState({ selected: null }));
});

describe("a slider", () => {
  const field = (value: number, onChange = vi.fn()) => (
    <RangeField label="Speed" value={value} scale={1000} min={15} max={100} step={5} unit="mm/s" onChange={onChange} />
  );

  it("shows the value it has, also between its steps", async () => {
    await show(field(0.0325));
    expect(page.querySelector('[role="slider"]')!.getAttribute("aria-valuenow")).toBe("32.5");
    expect(page.querySelector('[role="slider"]')!.getAttribute("aria-label")).toBe("Speed");
    expect(page.textContent).toContain("32.5 mm/s");
  });

  it("gives way to a number input outside its track, which changes nothing when touched", async () => {
    const onChange = vi.fn();
    await show(field(0.25, onChange));
    expect(page.querySelector('[role="slider"]')).toBeNull();
    const input = byLabel("Speed (mm/s)");
    expect(input.value).toBe("250");
    await act(async () => {
      input.focus();
      input.blur();
    });
    expect(onChange).not.toHaveBeenCalled();
    await type(input, "50");
    expect(onChange).toHaveBeenCalledWith(0.05);
    // The field stays while the user types on, and is a slider again afterwards.
    await show(field(0.05, onChange));
    expect(byLabel("Speed (mm/s)")).toBe(input);
    await act(async () => input.blur());
    expect(page.querySelector('[role="slider"]')).not.toBeNull();
  });
});

describe("the platform motion", () => {
  const FIELDS = {
    "Conveyor X (mm/s)": "conveyor_vx_mm_s",
    "Conveyor Y (mm/s)": "conveyor_vy_mm_s",
    "Turntable (°/s)": "turntable_deg_s",
    "Wobble roll (°)": "wobble_roll_deg",
    "Wobble pitch (°)": "wobble_pitch_deg",
    "Wobble rate (Hz)": "wobble_freq_hz",
    "Heave (mm)": "heave_amp_mm",
    "Heave rate (Hz)": "heave_freq_hz",
    "Rest height (mm)": "base_height_mm",
    "Moves from (s)": "start_s",
  };

  it("changes the named setting to the typed value and keeps the others", async () => {
    const hidden = { wobble_pitch_phase_deg: 33, pivot_height_mm: -7, ramp_s: 0.4 };
    const motion = { ...platform.object_motion, ...hidden };
    for (const [label, key] of Object.entries(FIELDS)) {
      await openEditor({ ...platform, object_motion: motion as ScenarioConfig["object_motion"] }, "scene");
      await type(byLabel(label), "12.5");
      expect(useEditorStore.getState().draft!.object_motion, label).toEqual({ ...motion, [key]: 12.5 });
    }
  });

  it("does not tell the user to clear the rest height", async () => {
    await openEditor(platform, "scene");
    expect(page.textContent).toContain("keep the rest height");
  });
});

describe("the badge and the actions follow the text on screen", () => {
  const disabled = () => ["Save", "Export", "CLI", "Run in Studio"].map((n) => button(n).disabled);
  const edit = async (text: string) => {
    await type(page.querySelector("textarea")!, text);
    await act(async () => vi.advanceTimersByTime(1000));
  };

  it("offers the actions for a configuration the server accepted, and runs it", async () => {
    await openEditor(planar, "json");
    expect(badge()).toBe("Valid");
    expect(disabled()).toEqual([false, false, false, false]);
    await act(async () => button("Run in Studio").click());
    expect(runs[0]!.sent).toEqual(planar);
  });

  it("says Checking and offers nothing while the text is unread", async () => {
    await openEditor(planar, "json");
    await edit('{"id":"x"}');
    expect(reads[0]!.sent).toBe('{"id":"x"}');
    expect(badge()).toBe("Checking");
    expect(disabled()).toEqual([true, true, true, true]);
    await act(async () => button("Run in Studio").click());
    expect(runs).toHaveLength(0);
  });

  it("says Invalid for text that is not a configuration", async () => {
    await openEditor(planar, "json");
    await edit("{ broken");
    expect(badge()).toBe("Invalid");
    expect(disabled()).toEqual([true, true, true, true]);
  });

  it("says Not checked, never Valid, when the server cannot be asked", async () => {
    await openEditor(planar, "json");
    await edit('{"id":"x"}');
    await act(async () => reads[0]!.reject(new ApiRequestError(null, ["no server"])));
    expect(badge()).toBe("Not checked");
    await openEditor(planar);
    await act(async () => useEditorStore.setState({ check: { state: "unavailable", messages: ["busy"] } }));
    expect(badge()).toBe("Not checked");
    expect(page.textContent).toContain("busy");
  });

  it("says what the server changed, until the text is what runs", async () => {
    await openEditor(planar, "json");
    await edit(JSON.stringify({ ...planar, seed: 0 }).replace('"seed":0', '"seed":1e999'));
    await act(async () => reads[0]!.resolve({ config: planar, left_out: [], notes: [] }));
    await act(async () => previews[0]!.resolve(accepted));
    expect(badge()).toBe("Valid, see note");
    expect(page.textContent).toContain("instead of 1e999");
    await act(async () => button("Replace the text with what runs").click());
    expect(badge()).toBe("Valid");
    expect(page.querySelector("textarea")!.value).not.toContain("1e999");
  });
});

describe("a laser panel from another cell", () => {
  const place = { origin_world_m: [0.4, 0.1, 0.05] as [number, number, number], yaw_deg: 30 };
  const away = { ...accepted, cell: { id: { name: "high table", content_hash: "1" } }, panel_place: place } as PreviewSceneResponse;

  it("is named beside its place in the world, and one button puts it on the table of the cell", async () => {
    await openEditor(laser, "scene");
    await act(async () => useEditorStore.setState({ preview: accepted }));
    expect(page.textContent).toContain("X 500.0, Y 0.0, Z 15.0 mm, yaw 0.0°");
    expect(page.textContent).not.toContain("not at its place");

    await act(async () => useEditorStore.setState({ preview: away }));
    expect(page.textContent).toContain("In the cell high table its place is X 400.0, Y 100.0, Z 50.0 mm, yaw 30.0°.");
    await act(async () => useEditorStore.setState({ check: { state: "checking" } }));
    expect(button("Put the panel on this table").disabled, "the preview may be of another cell").toBe(true);
    await act(async () => useEditorStore.setState({ check: { state: "valid" } }));

    await act(async () => button("Put the panel on this table").click());
    expect(useEditorStore.getState().draft).toEqual({ ...laser, task: { ...laser.task, surface_3d: { ...surface_3d, ...place } } });
    expect(page.querySelector('p[role="status"]')!.textContent).toContain(
      "moved from X 500.0, Y 0.0, Z 15.0 mm, yaw 0.0° to its place",
    );
    expect(page.textContent).toContain("X 400.0, Y 100.0, Z 50.0 mm, yaw 30.0°");
    expect(page.textContent).not.toContain("not at its place");
  });
});

describe("a configuration with other values than its scenario", () => {
  it("says how a saved configuration differs from the scenario that it names", async () => {
    await openEditor(planar);
    const changes = ["Seed: 7 (scenario: 401)"];
    await act(async () => useEditorStore.setState({ preview: { ...accepted, changes }, check: { state: "valid" } }));
    expect(page.textContent).toContain("as it is.Seed: 7 (scenario: 401)");
    await act(async () => useEditorStore.setState({ preview: accepted }));
    expect(page.textContent).not.toContain("as it is.");
  });
});

describe("a configuration the server refused", () => {
  it("cannot be run, and the scene shown is marked as the last accepted one", async () => {
    await openEditor(planar);
    await act(async () =>
      useEditorStore.setState({ preview: accepted, check: { state: "invalid", messages: ["no"], problems: [] } }),
    );
    expect(button("Run in Studio").disabled).toBe(true);
    expect(page.textContent).toContain("Shows the last accepted configuration");
    await act(async () => useEditorStore.setState({ check: { state: "valid" } }));
    expect(button("Run in Studio").disabled).toBe(false);
    expect(page.textContent).not.toContain("Shows the last accepted configuration");
  });
});

describe("Save", () => {
  const full = () =>
    vi.stubGlobal("localStorage", {
      getItem: (key: string) => window.localStorage.getItem(key),
      setItem: () => {
        throw new DOMException("exceeded the quota", "QuotaExceededError");
      },
    });
  const saved = () => useEditorStore.getState().savedScenarios.map((s) => s.name);
  afterEach(() => vi.unstubAllGlobals());

  it("says that nothing was saved when the browser's storage is full, and what to do", async () => {
    await openEditor({ ...planar, custom_title: "My part" });
    const before = useEditorStore.getState().draft;
    full();
    await act(async () => button("Save").click());
    expect(page.textContent).toContain('"My part" was not saved');
    expect(page.textContent).toContain("is full");
    expect(page.textContent).toContain("Export writes this scenario to a file");
    expect(saved()).toEqual(["Saved one"]);
    expect(useEditorStore.getState().draft).toBe(before);

    vi.unstubAllGlobals();
    await act(async () => button("Save").click());
    expect(page.textContent).not.toContain("was not saved");
    expect(saved()).toEqual(["My part", "Saved one"]);
  });

  it("keeps a scenario in the list when it could not be deleted", async () => {
    await openEditor(planar);
    full();
    await act(async () => expect(useEditorStore.getState().deleteSaved("s1")).toBe(false));
    expect(page.textContent).toContain("The saved scenario was not deleted");
    expect(saved()).toEqual(["Saved one"]);
  });

  it("drops none of the scenarios saved before", async () => {
    await openEditor(planar);
    const many = Array.from({ length: 60 }, (_, i) => ({ id: `s${i}`, name: `n${i}`, updatedAt: "", config: planar }));
    await act(async () => store(many));
    await act(async () => button("Save").click());
    expect(saved()).toHaveLength(61);
  });
});

describe("saved scenarios of another tab", () => {
  const list = () => page.querySelector<HTMLSelectElement>('select[aria-label="Load saved custom scenario"]')!;
  const remove = () => page.querySelector('button[title="Delete selected saved scenario"]');
  const names = () => [...list().options].slice(1).map((o) => o.text);
  const of = (id: string, name: string) => ({ id, name, updatedAt: "", config: planar });

  it("are listed at once, and one that was deleted there cannot stay chosen", async () => {
    await openEditor(planar);
    await act(async () => {
      list().value = "s1";
      list().dispatchEvent(new Event("change", { bubbles: true }));
    });
    expect(remove()).not.toBeNull();
    await act(async () => store([of("x", "Other tab")]));
    expect(names()).toEqual([`Other tab · from ${planar.id}`]);
    expect(list().value).toBe("");
    expect(remove()).toBeNull();
  });

  it("are kept by a save with the same name, and the page says so", async () => {
    await openEditor({ ...planar, custom_title: "My part" });
    await show(<><ScenarioEditor /><Toaster /></>);
    await act(async () => store([of("x", "My part")]));
    await act(async () => button("Save").click());
    expect(names()).toEqual([`My part (2) · from ${planar.id}`, `My part · from ${planar.id}`]);
    expect(document.body.textContent).toContain('Another tab has saved a scenario "My part". Both are kept.');
  });
});

describe("the name of the scenario", () => {
  it("is marked where it was typed when the server refuses it", async () => {
    await openEditor({ ...planar, custom_title: "My part" });
    const field = () => page.querySelector('input[aria-label="Custom scenario title"]')!;
    const refuse = (path: string) => {
      const text = `${path} must have at most 80 characters`;
      return act(async () => useEditorStore.setState({ check: { state: "invalid", messages: [text], problems: [{ path, text }] } }));
    };
    await refuse("dt_s");
    expect(field().getAttribute("aria-invalid")).toBe("false");
    await refuse("custom_title");
    expect(field().getAttribute("aria-invalid")).toBe("true");
    expect(page.textContent).toContain("custom_title must have at most 80 characters");
  });
});

describe("a latency given by stages", () => {
  const stages = { exposure_s: 0.008, readout_transfer_s: 0.004, inference_mean_s: 0.018, inference_jitter_s: 0.004, transport_s: 0.003 };
  const slider = (label: string) => page.querySelector(`[role="slider"][aria-label="${label}"]`)!;
  const off = () => ["Delay", "Timing jitter"].map((l) => slider(l).hasAttribute("data-disabled"));

  it("disables Delay and Timing jitter, says why, and can be removed", async () => {
    await openEditor({ ...planar, timing: { ...planar.timing, pipeline_latency: stages } }, "sensors");
    expect(off()).toEqual([true, true]);
    expect(slider("Camera FPS").hasAttribute("data-disabled")).toBe(false);
    const group = page.querySelector("fieldset[disabled]")!;
    const why = page.querySelector(`#${group.getAttribute("aria-describedby")}`)!.textContent!;
    expect(why).toContain("Delay and Timing jitter have no effect");
    expect(why).toContain("inference 18 ms ± 4 ms");

    await act(async () => button("Remove the stages and use Delay and Timing jitter").click());
    expect(useEditorStore.getState().draft!.timing).toEqual(planar.timing);
    expect(off()).toEqual([false, false]);
    expect(page.textContent).not.toContain("have no effect");
  });
});

describe("Export", () => {
  it("writes the configuration that runs, not the text it was read from", async () => {
    const files: Blob[] = [];
    vi.spyOn(URL, "createObjectURL").mockImplementation((b) => (files.push(b as Blob), "blob:x"));
    vi.spyOn(URL, "revokeObjectURL").mockImplementation(() => {});
    vi.spyOn(HTMLAnchorElement.prototype, "click").mockImplementation(() => {});
    await openEditor(planar);
    await act(async () => useEditorStore.setState({ rawJson: JSON.stringify({ ...planar, part_elevation: 60 }) }));
    await act(async () => button("Export").click());
    vi.restoreAllMocks();
    expect(JSON.parse(await files[0]!.text())).toEqual(planar);
  });
});

describe("the choices of the form", () => {
  const radio = (name: string) =>
    [...page.querySelectorAll<HTMLButtonElement>('[role="radio"]')].find((r) => r.textContent?.includes(name))!;

  it("do not offer tier A for a laser scenario, which would only mislabel its log", async () => {
    await openEditor(laser);
    expect(radio("Tier A").disabled).toBe(true);
    await openEditor(planar);
    expect(radio("Tier A").disabled).toBe(false);
  });

  it("give a 3D part with a table-plane motion the motion of a platform", async () => {
    const part: ScenarioConfig = { ...platform, object_motion: { type: "static" } };
    await openEditor(part, "scene");
    await act(async () => button("Use the motion of a platform").click());
    expect(changes[0]!.sent).toEqual({ config: part, change: { kind: "part_following" }, kept: { tasks: [] } });
    const kept: KeptSettings = { tasks: [], object_motion: { type: "static" } };
    await act(async () => changes[0]!.resolve({ config: platform, kept }));
    expect(useEditorStore.getState().draft).toEqual(platform);
    expect(page.textContent).toContain("Kept while the task is part_following");
    expect(page.textContent).toContain("object_motion static: task part_following needs rigid6_dof");
  });

  it("refuse a seed the page cannot hold, with the reason", async () => {
    await openEditor(planar);
    await type(byLabel("Seed"), "9007199254740993");
    expect(useEditorStore.getState().draft!.seed).toBe(planar.seed);
    expect(page.textContent).toContain(`The largest seed this page keeps exactly is 9007199254740991. The seed is still ${planar.seed}.`);
    expect(byLabel("Seed").getAttribute("aria-invalid")).toBe("true");
    await type(byLabel("Seed"), "9007199254740991");
    expect(useEditorStore.getState().draft!.seed).toBe(9007199254740991);
    expect(page.textContent).not.toContain("The largest seed");
  });
});

describe("a configuration from elsewhere is read by the server first", () => {
  it("from a file", async () => {
    await openEditor(planar);
    const before = useEditorStore.getState().draft;
    const input = page.querySelector<HTMLInputElement>('input[type="file"]')!;
    const text = '{ "id": "from a file" }';
    Object.defineProperty(input, "files", { value: [new File([text], "a.json")] });
    await act(async () => {
      input.dispatchEvent(new Event("change", { bubbles: true }));
      await vi.advanceTimersByTimeAsync(10);
    });
    expect(reads[0]!.sent).toBe(text);
    expect(useEditorStore.getState().draft).toBe(before);
  });

  it("from the saved scenarios", async () => {
    await openEditor(planar);
    const select = page.querySelector<HTMLSelectElement>('[aria-label="Load saved custom scenario"]')!;
    const before = useEditorStore.getState().draft;
    await act(async () => {
      select.value = "s1";
      select.dispatchEvent(new Event("change", { bubbles: true }));
    });
    expect(JSON.parse(reads[0]!.sent as string)).toEqual(planar);
    expect(useEditorStore.getState().draft).toBe(before);
  });

  it("names a setting that does not exist, and opens the scenario without it when asked", async () => {
    await openEditor(planar);
    const saved = { ...planar, part_elevation: 60 } as ScenarioConfig;
    store([{ id: "s1", name: "Saved one", updatedAt: "", config: saved }]);
    await act(async () => void useEditorStore.getState().openSaved("s1"));
    const text = "part_elevation is not a setting that this version knows (did you mean part_elevation_mm?)";
    await act(async () => reads[0]!.reject(new ApiRequestError(400, [{ path: "part_elevation", text }])));
    expect(badge()).toBe("Invalid");
    expect(page.textContent).toContain(text);
    expect(button("Run in Studio").disabled).toBe(true);
    // It can be corrected by hand.
    await act(async () => button("Open the JSON section").click());
    expect(page.querySelector("textarea")!.value).toContain('"part_elevation": 60');

    await act(async () => button("Open without them").click());
    expect(reads).toHaveLength(2);
    await act(async () => reads[1]!.resolve({ config: planar, left_out: [], notes: [] }));
    await act(async () => previews[0]!.resolve(accepted));
    expect(useEditorStore.getState().draft).toEqual(planar);
    expect(badge()).toBe("Valid, see note");
    expect(page.textContent).toContain(text);
  });

  it("offers no such way out for text that the server cannot read", async () => {
    await openEditor(planar, "json");
    await act(async () => void useEditorStore.getState().openText("{}"));
    await act(async () => reads[0]!.reject(new ApiRequestError(422, ["missing field `id`"])));
    expect(page.textContent).toContain("missing field `id`");
    expect(button("Open without them")).toBeUndefined();
  });

  it("from a run, with Edit in Scenario Editor", async () => {
    useEditorStore.setState({ draft: null, entry: null });
    useGuidanceStore.setState({
      runData: { log: { config: laserRun } } as unknown as RunResponse,
      activeScenario: laser.id,
      scenarios: [{ slug: laser.id, id: laser.id, title: "x", fidelity: "synthetic_image" } as ScenarioDescriptor],
    });
    await show(<SetupTab />);
    await act(async () => button("Edit in Scenario Editor").click());
    expect(JSON.parse(reads[0]!.sent as string)).toEqual(laserRun);
    expect(useEditorStore.getState().draft).toBeNull();
  });

  it("opens a run that belongs to no scenario of the catalogue, and names it", async () => {
    const id = "e6_prior_guided_acquisition_moved";
    const scenarios = [{ slug: laser.id, id: laser.id, title: "x", fidelity: "synthetic_image" } as ScenarioDescriptor];
    useGuidanceStore.setState({
      runData: { log: { config: { ...planar, id } } } as unknown as RunResponse,
      activeScenario: id,
      scenarios,
    });
    await show(<SetupTab />);
    expect(page.textContent).toContain(id);
    await act(async () => button("Edit in Scenario Editor").click());
    expect(JSON.parse(reads[0]!.sent as string)).toEqual({ ...planar, id });

    await openEditor({ ...planar, id });
    const list = page.querySelector<HTMLSelectElement>("#editor-preset-select")!;
    expect(list.selectedOptions[0]!.textContent).toBe(id);
  });
});

describe("another task", () => {
  const own = withTask(planar, { external_prior_mode: { mode: "straight_line" }, custom_scene: { shape: "x" } });
  const line = withTask(own, { fidelity: "analytical" });
  const point: ScenarioConfig = { ...planar, task: { kind: "set_point", controller: "pbvs", height_m: 0.35 } as Task };
  const kept: KeptSettings = { tasks: [line.task] };
  const last = <T,>(queue: Pending<T>[]) => queue[queue.length - 1]!;
  const answer = (config: ScenarioConfig, k: KeptSettings = { tasks: [] }) => act(async () => last(changes).resolve({ config, kept: k }));
  const choose = (name: string) =>
    act(async () => [...page.querySelectorAll<HTMLElement>('[role="radio"]')].find((r) => r.textContent!.includes(name))!.click());
  /** The form of all settings of `draft`, whose scenario is `planar`. */
  async function openAll(draft: ScenarioConfig) {
    await openEditor(draft, "all");
    await act(async () => last(presets).resolve(planar));
  }
  const toSetPoint = async () => {
    await act(async () => void useEditorStore.getState().changeTask({ controller: "pbvs" }));
    await answer(point, kept);
  };

  it("by the tier and the controller comes from the server, which hears of the settings that were kept", async () => {
    await openEditor(own);
    await choose("Tier A");
    expect(changes[0]!.sent).toEqual({ config: own, change: { fidelity: "analytical" }, kept: { tasks: [] } });
    await answer(line);
    await act(async () => useEditorStore.setState({ activeSection: "control" }));
    await choose("PBVS");
    expect(changes[1]!.sent).toEqual({ config: line, change: { controller: "pbvs" }, kept: { tasks: [] } });
    await answer(point, kept);
    expect(useEditorStore.getState().draft).toEqual(point);
    expect(page.textContent).toContain("Kept while the task is set_point");
    expect(page.textContent).toContain("The settings of task planar_contour come back with it.");
    await choose("Open loop");
    expect(changes[2]!.sent).toEqual({ config: point, change: { controller: "open_loop_baseline" }, kept });
    await answer(line);
    expect(page.textContent).not.toContain("Kept while");
  });

  it("that the server refuses is said, and the draft stays", async () => {
    await openEditor(line, "control");
    await choose("PBVS");
    await act(async () => changes[0]!.reject(new ApiRequestError(null, ["Cannot reach the Studio server."])));
    const alert = page.querySelector("[role=alert]")!;
    expect(alert.textContent).toContain("This choice could not be made");
    expect(alert.textContent).toContain("Cannot reach the Studio server.");
    expect(useEditorStore.getState().draft).toEqual(line);
    await choose("PBVS");
    await answer(point, kept);
    expect(page.textContent).not.toContain("This choice could not be made");
  });

  it("in the form of all settings by its name, its controller and its fidelity", async () => {
    await openAll(planar);
    const pick = async (label: string, option: string) => {
      await act(async () => page.querySelector<HTMLElement>(`[role=combobox][aria-label="${label}"]`)!.click());
      const options = [...document.querySelectorAll<HTMLElement>("[role=option]")];
      await act(async () => options.find((o) => o.textContent!.toLowerCase().startsWith(option))!.click());
      await act(async () => vi.advanceTimersByTime(1000));
      return (last(changes).sent as { change: TaskChange }).change;
    };
    expect(await pick("Task", "set")).toEqual({ kind: "set_point" });
    await answer(point, kept);
    expect(page.textContent).toContain("Its task is another one, so the settings of the task are not compared.");
    expect(page.textContent).toContain("1 value differs");
    expect(await pick("Controller", "open")).toEqual({ controller: "open_loop_baseline" });
    await answer(line);
    expect(page.textContent).not.toContain("Its task is another one");
    expect(await pick("Fidelity", "synthetic")).toEqual({ fidelity: "synthetic_image" });
    await answer(own);
  });

  it("a reset of all settings gives the scenario, and nothing is kept", async () => {
    await openAll(own);
    await toSetPoint();
    await act(async () => button("Reset all").click());
    expect(useEditorStore.getState().draft).toEqual(planar);
    expect(useEditorStore.getState().kept).toEqual({ tasks: [] });
    expect(button("Reset all").disabled).toBe(true);
  });

  it("a reset clears what is kept also when nothing else differs", async () => {
    await openAll(planar);
    await act(async () => useEditorStore.setState({ kept }));
    await act(async () => button("Reset all").click());
    expect(useEditorStore.getState().kept).toEqual({ tasks: [] });
  });

  it("a reset of the task alone asks for the one of the scenario, with the user's own settings", async () => {
    await openAll(own);
    await toSetPoint();
    await act(async () => page.querySelector<HTMLElement>('button[aria-label^="Reset Task"]')!.click());
    expect(last(changes).sent).toEqual({ config: point, change: { kind: "planar_contour" }, kept });
    await answer(own);
  });

  it("saving says which settings are not in the saved scenario", async () => {
    await openEditor(own);
    await show(<><ScenarioEditor /><Toaster /></>);
    const text = "is not in it";
    await act(async () => button("Save").click());
    expect(document.body.textContent).not.toContain(text);
    await toSetPoint();
    await act(async () => button("Save").click());
    expect(document.body.textContent).toContain(`What is kept while the task is set_point ${text}: the settings of task planar_contour.`);
  });
});

it("a remark of the server about the configuration stands above the form until it is about another one", async () => {
  const note = "render.lit_lens_psf has no effect in this run";
  await openEditor(planar);
  await type(byLabel("Duration (s)"), "7");
  await act(async () => vi.advanceTimersByTime(1000));
  await act(async () => previews[0]!.resolve({ ...accepted, notes: [note] }));
  expect(page.textContent).toContain("This may not be what you want");
  expect(page.textContent).toContain(note);
  await type(byLabel("Duration (s)"), "99");
  await act(async () => vi.advanceTimersByTime(1000));
  await act(async () => previews[1]!.reject(new ApiRequestError(400, ["duration_s must be within [0.2, 30.0] s"])));
  expect(page.textContent).not.toContain(note);
});

describe("the result of a run", () => {
  /** Name, value and limit of the gate rows of a planar run with this gate and summary. */
  async function rows(gate: object, change: (run: RunResponse) => void) {
    const run = structuredClone(e4) as unknown as RunResponse;
    Object.assign((run.log.config as unknown as ScenarioConfig).gate, gate);
    change(run);
    await act(async () => useGuidanceStore.setState({ runData: run }));
    await show(<TaskTab />);
    const table = [...page.querySelectorAll("table")].find((t) => t.textContent!.includes("Cross-track RMS"))!;
    const texts = [...table.querySelectorAll("tr")].map((r) =>
      [...r.querySelectorAll("td")].slice(0, 3).map((c) => c.textContent),
    );
    await act(async () => useGuidanceStore.setState({ runData: null }));
    return texts;
  }

  it("shows a limit whose value was not measured", async () => {
    const limits = { max_cross_track_rms_mm: 1, max_standoff_rms_mm: 2, max_final_pos_mm: 3 };
    const shown = await rows(limits, (run) => {
      delete run.log.summary.cross_track_rms_mm;
      delete run.log.summary.standoff_rms_mm;
      for (const s of run.log.steps) delete s.error.pose_pos_mm;
    });
    expect(shown).toContainEqual(["Cross-track RMS", "not measured", "≤ 1 mm"]);
    expect(shown).toContainEqual(["Standoff RMS", "not measured", "≤ 2 mm"]);
    expect(shown).toContainEqual(["Final position", "not measured", "≤ 3 mm"]);
  });
});

describe("the comparison", () => {
  const run = (summary: object, controller: ControllerMode = "contour_closed_loop") => ({
    log: {
      scenario_id: "x",
      config: { id: "x", task: { kind: "planar_contour", controller } },
      steps: [],
      summary: {
        cross_track_rms_mm: 0,
        cross_track_max_mm: 0,
        tracking_coverage_pct: 100,
        total_wall_time_ms: 1,
        success: true,
        failure_reasons: [],
        uncertainty_coverage_95_pct: 12,
        ...summary,
      },
    },
    cell_notes: { mismatch: [], ignored: [], unused: [] },
  });

  /** The baseline, candidate and delta cells of the row called `name`. */
  async function cells(baseline: object, candidate: object, name: string, before?: ControllerMode) {
    const compareData = {
      baseline: run(baseline, before),
      candidate: run(candidate),
      comparison: {
        delta_cross_track_rms_mm: 0,
        delta_cross_track_max_mm: 0,
        cross_track_improvement_factor: 1,
      },
    } as unknown as ReturnType<typeof useGuidanceStore.getState>["compareData"];
    await act(async () => useGuidanceStore.setState({ compareData, compareError: null }));
    await show(<ComparePanel />);
    const row = [...page.querySelectorAll("tr")].find((r) => r.textContent!.startsWith(name));
    const texts = row && [...row.querySelectorAll("td")].slice(1).map((c) => c.textContent);
    await act(async () => useGuidanceStore.setState({ compareData: null }));
    return texts;
  }

  it("shows the joint coverage on its scale and a dash for what was not measured", async () => {
    const pose = { nees_mean: 7.657, nees_scale: "chi2_dof6", joint_coverage_95_pct: 99.6 };
    expect(await cells(pose, { nees_mean: 0.5 }, "Mean NEES")).toEqual([
      "7.66 (ideal 6) / 99.6%",
      "0.50 (ideal 1) / —",
      "—",
    ]);
  });

  it("shows no coverage for a run that uses no observation", async () => {
    expect(await cells({}, {}, "Tracking Coverage")).toEqual(["100.0", "100.0", "0.0%"]);
    expect(await cells({}, {}, "Tracking Coverage", "open_loop_baseline")).toEqual(["—", "100.0", "—"]);
  });

  it("names the two angles of a laser run and shows the change of its normal error", async () => {
    const [a, b] = [{ yaw_rms_deg: 0.047, normal_rms_deg: 0.011 }, { yaw_rms_deg: 47.97, normal_rms_deg: 0.203 }];
    expect(await cells(a, b, "Rotation About the Normal")).toEqual(["0.047", "47.970", "—"]);
    expect(await cells(a, b, "Normal Error")).toEqual(["0.011", "0.203", "+0.192"]);
    expect(await cells(a, { yaw_rms_deg: 1 }, "Normal Error")).toEqual(["0.011", "—", "—"]);
    expect(await cells({ yaw_rms_deg: 1 }, { yaw_rms_deg: 2 }, "Yaw RMS")).toEqual(["1.000", "2.000", "—"]);
    expect(await cells({ yaw_rms_deg: 1 }, { yaw_rms_deg: 2 }, "Normal Error")).toBeUndefined();
  });

  it("shows the tilt of the tool for contour runs", async () => {
    const [a, b] = [{ yaw_rms_deg: 1, tilt_rms_deg: 0.5 }, { yaw_rms_deg: 2, tilt_rms_deg: 1.5 }];
    expect(await cells(a, b, "Yaw RMS")).toEqual(["1.000", "2.000", "—"]);
    expect(await cells(a, b, "Tilt of the Tool")).toEqual(["0.500", "1.500", "+1.000"]);
    expect(await cells({ yaw_rms_deg: 1 }, { yaw_rms_deg: 2 }, "Tilt of the Tool")).toBeUndefined();
  });

  it("shows the error in height, whatever its sign", async () => {
    const row = await cells({ final_standoff_mm: 1 }, { final_standoff_mm: -3.2 }, "Final Standoff");
    expect(row).toEqual(["1.000", "3.200", "+2.200"]);
    expect(await cells({}, {}, "Final Standoff")).toBeUndefined();
  });

  it("compares runs to a pose by their pose errors, not by one axis of them", async () => {
    const task = (task: TaskKind) => ({ ...run({}).log, config: { task: { kind: task } } });
    const reach = (final_pos_err_mm: number) => ({
      log: task("pose_reach"),
      pose_reach: { metrics: { final_pos_err_mm, final_rot_err_deg: 0.5 }, time_s: [0], pos_err_mm: [9] },
    });
    const follow = (rms_mm: number) => ({
      log: task("part_following"),
      object_follow: {
        follow: { n: 3, rms_mm, rms_deg: 0.1, max_mm: 2 * rms_mm },
        time_s: [0],
        follow_pos_mm: [null],
      },
    });
    const table = async (a: object, b: object) => {
      const compareData = {
        baseline: { ...run({ cross_track_rms_mm: 80, yaw_rms_deg: 5 }), changes: ["Seed: 7 (scenario: 1)"], ...a },
        candidate: { ...run({ cross_track_rms_mm: 16, failure_reasons: ["too far"] }), changes: [], ...b },
        comparison: { delta_cross_track_rms_mm: -64, cross_track_improvement_factor: 5 },
      } as unknown as ReturnType<typeof useGuidanceStore.getState>["compareData"];
      await act(async () => useGuidanceStore.setState({ compareData, compareError: null }));
      await show(<ComparePanel />);
      const text = page.textContent!;
      await act(async () => useGuidanceStore.setState({ compareData: null }));
      return text;
    };
    const g1 = await table(reach(3), reach(1));
    expect(g1).toContain("Final Position Error (mm)3.0001.000-2.000");
    expect(g1).toContain("Final Orientation Error (deg)0.5000.500");
    expect(g1).toContain("Baseline: x, changed: Seed: 7 (scenario: 1)");
    expect(g1).toContain("Candidate: x");
    const g7 = await table(follow(1), follow(2));
    expect(g7).toContain("Steady Follow Position Error (mm)1.0002.000+1.000");
    expect(g7).toContain("Largest Steady Follow Position Error (mm)2.0004.000+2.000");
    // A run without images goes to a pose with a guidance law, and has no report.
    expect(await table({}, {})).toContain("Candidate: xFailed: too far");
    const setPoint = (mm: number) => {
      const steps = [2 * mm, mm].map((e, i) => ({ sim_time_s: i, error: { pose_pos_mm: e, pose_rot_deg: 0.1 } }));
      const { log } = run({ cross_track_rms_mm: 6 });
      return { log: { ...log, steps, config: { task: { kind: "set_point" }, controller: "pbvs", fidelity: "analytical" } } };
    };
    const e0 = await table(setPoint(0.483), setPoint(0.04));
    expect(e0).toContain("Final Position Error (mm)0.4830.040-0.443");
    for (const text of [g1, g7, e0]) expect(text).not.toMatch(/cross.track|improvement|yaw/i);
    expect(await table({}, {})).toMatch(/Cross-Track Improvement/);
  });

  it("does not let a run too short for a jerk win on it", async () => {
    const jerk = { control_jerk_rms_rad_s3: 120 };
    expect(await cells(jerk, {}, "Joint Jerk")).toEqual(["120.0", "—", "—"]);
    expect(await cells(jerk, { control_jerk_rms_rad_s3: 100 }, "Joint Jerk")).toEqual(["120.0", "100.0", "-20.0"]);
  });
});

describe("a failure is shown where it was caused", () => {
  it("in the comparison and in the sweep", async () => {
    useGuidanceStore.setState({ compareError: ["compare says no"], sweepError: ["sweep says no"] });
    await show(<ComparePanel />);
    expect(page.textContent).toContain("compare says no");
    await show(<SweepPanel />);
    expect(page.textContent).toContain("sweep says no");
  });

  it("above the Editor for a failed run", async () => {
    await openEditor(planar);
    await act(async () => useGuidanceStore.setState({ error: { source: "editor", messages: ["run says no"] } }));
    expect(page.textContent).toContain("run says no");
    await type(byLabel("Duration (s)"), "5");
    expect(page.textContent, "while the user repairs it").toContain("run says no");
    const saved = page.querySelector<HTMLSelectElement>('[aria-label="Load saved custom scenario"]')!;
    await act(async () => {
      saved.value = "s1";
      saved.dispatchEvent(new Event("change", { bubbles: true }));
    });
    expect(page.textContent, "for another configuration").not.toContain("run says no");
  });

  it("and not above the preset opened after it", async () => {
    await openEditor(planar);
    const scenarios = [{ slug: laser.id, id: laser.id, title: "x", fidelity: "synthetic_image" } as ScenarioDescriptor];
    await act(async () => useGuidanceStore.setState({ scenarios, error: { source: "editor", messages: ["run says no"] } }));
    const list = page.querySelector<HTMLSelectElement>("#editor-preset-select")!;
    await act(async () => {
      list.value = laser.id;
      list.dispatchEvent(new Event("change", { bubbles: true }));
    });
    expect(presets[0]!.sent).toBe(laser.id);
    expect(page.textContent).not.toContain("run says no");
  });
});
