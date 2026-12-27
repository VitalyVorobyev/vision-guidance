import { create } from "zustand";
import { partPlane } from "../lib/runFamily";
import { api } from "../api/client";
import { ApiRequestError, errorMessages } from "../lib/apiError";
import { readNotes } from "../lib/readNotes";
import { checkSelectedCell, useCellStore } from "./useCellStore";
import type { ConfigError, KeptSettings, PreviewSceneResponse, ScenarioConfig, TaskChange } from "../types/api";

export type EditorSection = "task" | "scene" | "sensors" | "control" | "all" | "json";

export interface SavedCustomScenario {
  id: string;
  name: string;
  updatedAt: string;
  config: ScenarioConfig;
}

/**
 * The server's verdict on the draft on screen. `problems` are its `messages`, each with the setting
 * that it is about. `unavailable`: it could not be asked, or failed
 * while answering, so nothing is known about the draft.
 */
export type ConfigCheck =
  | { state: "checking" }
  | { state: "valid" }
  | { state: "invalid"; messages: string[]; problems: ConfigError[] }
  | { state: "unavailable"; messages: string[] };

/**
 * JSON text that is not the draft (yet): the server is reading it, cannot read it, or could not
 * be asked. Only a configuration the server returned becomes the draft, so the form always gets
 * a complete one.
 */
export type TextEntry =
  | { state: "reading" }
  /** `unknownFields`: only for settings that the server does not know; it can leave them out. */
  | { state: "refused"; messages: string[]; unknownFields?: true }
  | { state: "unavailable"; messages: string[] };

/** Quiet time after an edit before the draft is sent to the server. */
export const CHECK_DELAY_MS = 240;

const STORAGE_KEY = "vg-custom-scenarios-v1";

/** Enough of a saved scenario to list it; the server reads its configuration when it is opened. */
function isSaved(v: unknown): v is SavedCustomScenario {
  const s = v as Partial<SavedCustomScenario> | null;
  return typeof s?.id === "string" && typeof s.name === "string" && typeof s.config === "object" && s.config !== null;
}

function loadSavedFromStorage(): SavedCustomScenario[] {
  if (typeof window === "undefined") return [];
  try {
    const raw = window.localStorage.getItem(STORAGE_KEY);
    if (!raw) return [];
    const parsed = JSON.parse(raw);
    return Array.isArray(parsed) ? parsed.filter(isSaved) : [];
  } catch {
    return [];
  }
}

/**
 * The saved scenarios that this tab found when it opened, saved or opened. A save with the same
 * name replaces one of these, but never one that only another tab knows.
 */
const known = new Set<string>();

/** Write the list to the browser's storage; null, or why it was not written. */
function persistSaved(list: SavedCustomScenario[]): string | null {
  try {
    window.localStorage.setItem(STORAGE_KEY, JSON.stringify(list));
    return null;
  } catch (err) {
    return err instanceof DOMException && err.name === "QuotaExceededError"
      ? "The storage that this browser gives the page is full."
      : `This browser does not let the page store anything. ${errorMessages(err).join(" ")}`;
  }
}

export function slugifyTitle(title: string): string {
  const cleaned = title
    .toLowerCase()
    .replace(/[^a-z0-9]+/g, "_")
    .replace(/^_+|_+$/g, "");
  return cleaned || "custom_scenario";
}

function cliStereoSlug(mode: ScenarioConfig["stereo_rig"]): string | null {
  switch (mode) {
    case "wrist_stereo":
      return "wrist";
    case "ceiling_stereo":
      return "ceiling";
    case "dual_stereo":
      return "dual";
    default:
      return null;
  }
}

/** Longer names keep their length when a number is added: the server limits the length of a name. */
const LONG_NAME = 40;

/** `name` with ` (n)` behind it. */
export function numbered(name: string, n: number): string {
  const ending = ` (${n})`;
  // By characters, as the server counts them.
  const letters = [...name];
  if (letters.length <= LONG_NAME) return name + ending;
  return letters.slice(0, -ending.length).join("").trimEnd() + ending;
}

/** `text` as one word of a shell command. */
function shellWord(text: string): string {
  return /^[\w./-]+$/.test(text) ? text : `'${text.replaceAll("'", "'\\''")}'`;
}

/** `cell`: name of the chosen cell, and whether the program has it; null for the one that the scenario names. */
export function buildCliCommand(cfg: ScenarioConfig, cell: { name: string; built_in?: boolean } | null = null): string {
  const filename = `${slugifyTitle(cfg.custom_title?.trim() || cfg.id)}.json`;
  const parts = [`cargo run --release -p vg-cli -- run --config ${filename}`];
  if (cell) parts.push(`--cell ${shellWord(`${cell.built_in ? "assets/cells/" : ""}${cell.name}.json`)}`);
  const stereo = cliStereoSlug(cfg.stereo_rig);
  if (stereo) parts.push(`--stereo ${stereo}`);
  const plane = partPlane(cfg);
  if (plane.part_elevation_mm != null && Math.abs(plane.part_elevation_mm) > 1e-6) {
    parts.push(`--elevation-mm ${plane.part_elevation_mm}`);
  }
  if (
    plane.part_tilt_deg != null &&
    (Math.abs(plane.part_tilt_deg[0]) > 1e-6 || Math.abs(plane.part_tilt_deg[1]) > 1e-6)
  ) {
    parts.push(`--tilt-deg ${plane.part_tilt_deg[0]},${plane.part_tilt_deg[1]}`);
  }
  return parts.join(" ");
}

interface EditorState {
  /** Always complete, as the server returned it or the form changed it. */
  draft: ScenarioConfig | null;
  /** The JSON section's text: the draft's, unless `entry` says otherwise. */
  rawJson: string;
  /** Counts the configurations taken as a whole; input that a form still holds belongs to the one before. */
  loads: number;
  entry: TextEntry | null;
  /** What the server left out of the JSON the draft came from, in its words, or changed (`readNotes`). */
  notes: string[];
  /** What the server says of the draft in use (`RunResponse.notes`). */
  remarks: string[];
  /** The settings of the user that the task of the draft has no place for. */
  kept: KeptSettings;
  /** Why the last choice of a task, a controller or a fidelity was not made. */
  changeError: string[] | null;
  loadingConfig: boolean;
  /** The preset that could not be loaded, and why. */
  loadError: { slug: string; messages: string[] } | null;
  activeSection: EditorSection;
  savedScenarios: SavedCustomScenario[];
  /** Why the last change of the saved scenarios failed; they are as they were before it. */
  saveError: { title: string; messages: string[] } | null;
  /** The scene of the last draft the server accepted. */
  preview: PreviewSceneResponse | null;
  check: ConfigCheck;

  setActiveSection: (s: EditorSection) => void;
  loadPreset: (slug: string) => Promise<void>;
  /** Take a saved or imported configuration, as JSON text. */
  openText: (text: string) => Promise<void>;
  updateDraft: (mutator: (prev: ScenarioConfig) => ScenarioConfig) => void;
  /**
   * Another task, controller or fidelity. The server answers with a complete configuration, because
   * the choice can lead to another block of settings.
   */
  changeTask: (change: TaskChange) => Promise<void>;
  /** Make `config` the draft and forget what is `kept`. */
  resetDraft: (config: ScenarioConfig) => void;
  /** The JSON section's text changed; the server reads it after a pause. */
  setRawJson: (text: string) => void;
  /**
   * Have the server read the JSON text; what it returns becomes the draft. With `ignoreUnknown` it
   * leaves out the settings that it does not know; `notes` keeps the refusal that named them.
   */
  readText: (ignoreUnknown?: boolean) => Promise<void>;
  /** Replace the JSON text with the draft's. */
  formatRawJson: () => void;
  /** Open the saved scenario with this id. */
  openSaved: (id: string) => Promise<void>;
  /**
   * Null when nothing was saved; `saveError` says why when the browser refused. `taken` is the
   * name that was asked for, if another tab has saved a scenario under it; that one is kept, and
   * this one gets another name.
   */
  saveCurrent: (name?: string) => { saved: SavedCustomScenario; taken: string | null } | null;
  /** False when the browser refused; `saveError` says why. */
  deleteSaved: (id: string) => boolean;
  /** Send the draft to the server; its answer is both the verdict (`check`) and the preview. */
  requestPreview: () => Promise<void>;
}

let checkTimer: ReturnType<typeof setTimeout> | null = null;
let checkSeq = 0;
/** Counts what the user did that decides the draft; a preset that arrives after a later one is dropped. */
let sourceSeq = 0;
/** The preset the draft was loaded from, and its text then: equal text means no edits yet. */
let preset: { slug: string; text: string } | null = null;
/** The preset that is loading. */
let loadingSlug: string | null = null;

/** Forget any pending or running check: its answer is about an older draft. */
function supersedeCheck(): void {
  if (checkTimer) clearTimeout(checkTimer);
  checkTimer = null;
  checkSeq++;
}

function scheduleCheck(): void {
  supersedeCheck();
  useEditorStore.setState({ check: { state: "checking" } });
  checkTimer = setTimeout(() => {
    void useEditorStore.getState().requestPreview();
  }, CHECK_DELAY_MS);
}

/** The draft that `remarks` are about. */
let remarksOf: ScenarioConfig | null = null;

const NOTHING_KEPT: KeptSettings = { tasks: [] };

/** The choices for one draft, one after the other: each is made on the draft that the one before gave. */
let changes: Promise<void> = Promise.resolve();
/** Counts what replaces the draft as a whole; a choice made for the one before ends. */
let bases = 0;

/** The draft is replaced as a whole. Nothing waits any more for a choice made for the one before. */
function newBase(): void {
  bases++;
  changes = Promise.resolve();
}

/** The form has made `draft`, and keeps `kept`. */
function putDraft(draft: ScenarioConfig, kept: KeptSettings): void {
  sourceSeq++;
  const rawJson = JSON.stringify(draft, null, 2);
  useEditorStore.setState({ draft, kept, rawJson, loadError: null, loadingConfig: false, changeError: null });
  scheduleCheck();
}

const found = loadSavedFromStorage();
for (const s of found) known.add(s.id);

export const useEditorStore = create<EditorState>((set, get) => ({
  draft: null,
  rawJson: "",
  loads: 0,
  entry: null,
  notes: [],
  remarks: [],
  kept: NOTHING_KEPT,
  changeError: null,
  loadingConfig: false,
  loadError: null,
  activeSection: "task",
  savedScenarios: found,
  saveError: null,
  preview: null,
  check: { state: "checking" },

  setActiveSection: (activeSection) => set({ activeSection }),

  loadPreset: async (slug) => {
    const seq = ++sourceSeq;
    newBase();
    loadingSlug = slug;
    set({ loadingConfig: true, loadError: null, saveError: null });
    try {
      const cfg = await api.scenarioConfig(slug, useCellStore.getState().selected);
      if (seq !== sourceSeq) return;
      preset = { slug, text: JSON.stringify(cfg, null, 2) };
      set({
        draft: cfg,
        loads: get().loads + 1,
        rawJson: preset.text,
        entry: null,
        notes: [],
        remarks: [],
        kept: NOTHING_KEPT,
        changeError: null,
        loadingConfig: false,
      });
      void get().requestPreview();
    } catch (err) {
      if (seq !== sourceSeq) return;
      set({ loadingConfig: false, loadError: { slug, messages: errorMessages(err) } });
      checkSelectedCell();
    }
  },

  openText: async (text) => {
    sourceSeq++;
    set({ rawJson: text, notes: [], loadError: null, saveError: null, loadingConfig: false });
    await get().readText();
  },

  openSaved: async (id) => {
    const saved = get().savedScenarios.find((s) => s.id === id);
    if (!saved) return;
    known.add(id);
    await get().openText(JSON.stringify(saved.config, null, 2));
  },

  updateDraft: (mutator) => {
    const { draft: cur, entry } = get();
    // The draft's text would replace the text the user is still working on.
    if (!cur || entry) return;
    putDraft(mutator(cur), get().kept);
  },

  changeTask: (change) => {
    if (get().draft && !get().entry) {
      // As with an edit, a preset that is loading is not wanted any more.
      sourceSeq++;
      set({ loadingConfig: false });
    }
    const base = bases;
    const isCurrent = () => bases === base && get().entry === null;
    const make = async (): Promise<void> => {
      const { draft, kept } = get();
      if (!draft || !isCurrent()) return;
      const cell = useCellStore.getState().selected;
      try {
        const changed = await api.changeTask(draft, change, kept, cell);
        if (!isCurrent()) return;
        // The user went on editing, or chose another cell.
        if (get().draft !== draft || useCellStore.getState().selected !== cell) return make();
        putDraft(changed.config, changed.kept);
      } catch (err) {
        if (!isCurrent()) return;
        set({ changeError: errorMessages(err) });
        checkSelectedCell();
      }
    };
    changes = changes.then(make);
    return changes;
  },

  resetDraft: (config) => {
    if (!get().draft || get().entry) return;
    newBase();
    putDraft(config, NOTHING_KEPT);
  },

  setRawJson: (text) => {
    sourceSeq++;
    supersedeCheck();
    set({ rawJson: text, entry: { state: "reading" }, notes: [], loadingConfig: false });
    checkTimer = setTimeout(() => void get().readText(), CHECK_DELAY_MS);
  },

  readText: async (ignoreUnknown = false) => {
    supersedeCheck();
    const seq = checkSeq;
    const { rawJson: text, entry: before } = get();
    const leftOut = ignoreUnknown && before?.state === "refused" ? before.messages : [];
    try {
      JSON.parse(text);
    } catch (err) {
      set({ entry: { state: "refused", messages: [`This is not valid JSON. ${errorMessages(err).join(" ")}`] } });
      return;
    }
    set({ entry: { state: "reading" } });
    try {
      const { config: draft, left_out: unused, notes: remarks } = await api.readConfig(text, useCellStore.getState().selected, ignoreUnknown);
      if (seq !== checkSeq) return;
      newBase();
      remarksOf = draft;
      set({
        draft,
        loads: get().loads + 1,
        entry: null,
        remarks,
        kept: NOTHING_KEPT,
        changeError: null,
        notes: [...leftOut, ...unused, ...readNotes(text, draft, unused)],
        loadError: null,
      });
      await get().requestPreview();
    } catch (err) {
      if (seq !== checkSeq) return;
      const messages = errorMessages(err);
      if (err instanceof ApiRequestError && err.refusesContent) {
        // Reading judges no values, so a problem of one setting is that the server does not know it.
        const unknown = err.problems.some((p) => p.path !== "");
        set({ entry: { state: "refused", messages, ...(unknown && { unknownFields: true as const }) } });
      } else {
        set({ entry: { state: "unavailable", messages } });
      }
      checkSelectedCell();
    }
  },

  formatRawJson: () => {
    const { draft, entry } = get();
    if (!draft || entry) return;
    set({ rawJson: JSON.stringify(draft, null, 2), notes: [] });
  },

  saveCurrent: (name) => {
    const cur = get().draft;
    if (!cur || get().entry) return null;
    const asked = name?.trim() || cur.custom_title?.trim() || `${cur.id} copy`;
    // Another tab may have changed the list since this one read it.
    const stored = loadSavedFromStorage();
    const isTaken = (n: string) => stored.some((s) => s.name === n && !known.has(s.id));
    let trimmed = asked;
    for (let i = 2; isTaken(trimmed); i++) trimmed = numbered(asked, i);
    const copy: ScenarioConfig = { ...JSON.parse(JSON.stringify(cur)), custom_title: trimmed };
    const id = `${slugifyTitle(trimmed)}_${Date.now().toString(36)}`;
    const entry: SavedCustomScenario = {
      id,
      name: trimmed,
      updatedAt: new Date().toISOString(),
      config: copy,
    };
    const existing = stored.filter((s) => s.name !== trimmed);
    const next = [entry, ...existing];
    const refused = persistSaved(next);
    if (refused) {
      set({
        saveError: {
          title: `"${trimmed}" was not saved`,
          messages: [refused, "Export writes this scenario to a file. Deleting a saved scenario makes room for another one."],
        },
      });
      return null;
    }
    known.add(id);
    set({
      saveError: null,
      draft: copy,
      rawJson: JSON.stringify(copy, null, 2),
      savedScenarios: next,
    });
    void get().requestPreview();
    return { saved: entry, taken: trimmed === asked ? null : asked };
  },

  deleteSaved: (id) => {
    const next = loadSavedFromStorage().filter((s) => s.id !== id);
    const refused = persistSaved(next);
    set(
      refused
        ? { saveError: { title: "The saved scenario was not deleted", messages: [refused] } }
        : { savedScenarios: next, saveError: null },
    );
    return !refused;
  },

  requestPreview: async () => {
    const { draft, entry } = get();
    if (!draft || entry) return;
    supersedeCheck();
    const seq = checkSeq;
    set({ check: { state: "checking" } });
    try {
      const preview = await api.previewScene(draft, useCellStore.getState().selected);
      if (seq !== checkSeq) return;
      remarksOf = draft;
      set({ preview, remarks: preview.notes, check: { state: "valid" } });
    } catch (err) {
      if (seq !== checkSeq) return;
      const messages = errorMessages(err);
      set({
        ...(remarksOf !== draft && { remarks: [] }),
        check:
          err instanceof ApiRequestError && err.refusesContent
            ? { state: "invalid", messages, problems: err.problems }
            : { state: "unavailable", messages },
      });
      checkSelectedCell();
    }
  },
}));

// The browser sends this event to the other tabs only. It has no key when the storage was cleared.
if (typeof window !== "undefined") {
  window.addEventListener?.("storage", (e) => {
    if (e.key === STORAGE_KEY || e.key === null) useEditorStore.setState({ savedScenarios: loadSavedFromStorage() });
  });
}

/**
 * Another cell was chosen. A preset without edits is loaded again, because the server writes its
 * geometry for the cell; anything the user wrote stays and is only judged again.
 */
async function followCell(): Promise<void> {
  const { draft, entry, rawJson, loadingConfig, loadError, loadPreset, readText, requestPreview } =
    useEditorStore.getState();
  const slug =
    loadingConfig ? loadingSlug
    : loadError ? loadError.slug
    : draft && !entry && preset?.text === rawJson ? preset.slug
    : null;
  if (slug) {
    supersedeCheck();
    useEditorStore.setState({ check: { state: "checking" } });
    await loadPreset(slug);
    // Not loaded: the older draft is still there, and its verdict is about the previous cell.
    if (!useEditorStore.getState().loadError) return;
  }
  if (entry) await readText();
  else await requestPreview();
}

useCellStore.subscribe((s, prev) => {
  if (s.selected !== prev.selected) void followCell();
});
