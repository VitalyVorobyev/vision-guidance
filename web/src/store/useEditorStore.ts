import { create } from "zustand";
import { api } from "../api/client";
import type { PreviewSceneResponse, ScenarioConfig } from "../types/api";

export type EditorSection = "task" | "scene" | "sensors" | "control" | "json";

export interface SavedCustomScenario {
  id: string;
  name: string;
  updatedAt: string;
  config: ScenarioConfig;
}

const STORAGE_KEY = "vg-custom-scenarios-v1";

function loadSavedFromStorage(): SavedCustomScenario[] {
  if (typeof window === "undefined") return [];
  try {
    const raw = window.localStorage.getItem(STORAGE_KEY);
    if (!raw) return [];
    const parsed = JSON.parse(raw);
    return Array.isArray(parsed) ? (parsed as SavedCustomScenario[]) : [];
  } catch {
    return [];
  }
}

function persistSaved(list: SavedCustomScenario[]): void {
  if (typeof window === "undefined") return;
  try {
    window.localStorage.setItem(STORAGE_KEY, JSON.stringify(list));
  } catch {
    // Ignore storage quota errors cleanly.
  }
}

/** Client-side mirror of `ScenarioConfig::validate()` for instant validation feedback. */
export function validateDraftLocal(cfg: ScenarioConfig): string[] {
  const errors: string[] = [];
  if (!Number.isFinite(cfg.dt_s) || cfg.dt_s < 0.001 || cfg.dt_s > 0.1) {
    errors.push("dt_s must be within [0.001, 0.1] s");
  }
  if (!Number.isFinite(cfg.duration_s) || cfg.duration_s < 0.2 || cfg.duration_s > 30) {
    errors.push("duration_s must be within [0.2, 30.0] s");
  }
  if (!Number.isFinite(cfg.timing.camera_fps) || cfg.timing.camera_fps < 0.5 || cfg.timing.camera_fps > 200) {
    errors.push("timing.camera_fps must be within [0.5, 200] Hz");
  }
  if (!Number.isFinite(cfg.timing.delay_s) || cfg.timing.delay_s < 0) {
    errors.push("timing.delay_s must be >= 0");
  }
  if (!Number.isFinite(cfg.timing.jitter_s) || cfg.timing.jitter_s < 0) {
    errors.push("timing.jitter_s must be >= 0");
  }
  if (!Number.isFinite(cfg.timing.pixel_noise_std_px) || cfg.timing.pixel_noise_std_px < 0) {
    errors.push("timing.pixel_noise_std_px must be >= 0");
  }
  if (
    !Number.isFinite(cfg.timing.random_dropout_prob) ||
    cfg.timing.random_dropout_prob < 0 ||
    cfg.timing.random_dropout_prob > 1
  ) {
    errors.push("timing.random_dropout_prob must be in [0, 1]");
  }
  if (cfg.render_occlusion_window) {
    const [a, b] = cfg.render_occlusion_window;
    if (!Number.isFinite(a) || !Number.isFinite(b) || a < 0 || b <= a) {
      errors.push("render_occlusion_window must satisfy 0 <= start < end");
    }
  }
  for (let i = 0; i < cfg.timing.dropout_windows.length; i++) {
    const [a, b] = cfg.timing.dropout_windows[i]!;
    if (!Number.isFinite(a) || !Number.isFinite(b) || a < 0 || b <= a) {
      errors.push(`timing.dropout_windows[${i}] must satisfy 0 <= start < end`);
    }
  }
  if (
    !Number.isFinite(cfg.actuator.velocity_scale) ||
    cfg.actuator.velocity_scale < 0.01 ||
    cfg.actuator.velocity_scale > 2
  ) {
    errors.push("actuator.velocity_scale must be in [0.01, 2.0]");
  }
  if (
    !Number.isFinite(cfg.actuator.accel_scale) ||
    cfg.actuator.accel_scale < 0.01 ||
    cfg.actuator.accel_scale > 2
  ) {
    errors.push("actuator.accel_scale must be in [0.01, 2.0]");
  }
  if (
    !Number.isFinite(cfg.contour.desired_standoff_m) ||
    cfg.contour.desired_standoff_m < 0.1 ||
    cfg.contour.desired_standoff_m > 1.0
  ) {
    errors.push("contour.desired_standoff_m must be in [0.10, 1.0] m");
  }
  if (cfg.surface_3d) {
    const s = cfg.surface_3d;
    if (!Number.isFinite(s.seam_half_length_m) || s.seam_half_length_m <= 0.01) {
      errors.push("surface_3d.seam_half_length_m must be > 0.01 m");
    }
    if (s.kind === "cylindrical_fillet_seam") {
      if (!Number.isFinite(s.radius_m) || s.radius_m < 0.05 || s.radius_m > 5.0) {
        errors.push("surface_3d.radius_m must be in [0.05, 5.0] m");
      }
      if (Math.abs(s.roll_deg) > 45) {
        errors.push("surface_3d.roll_deg must be within [-45, 45] deg");
      }
    } else {
      if (Math.abs(s.tilt_x_deg) > 45 || Math.abs(s.tilt_y_deg) > 45) {
        errors.push("surface_3d tilt angles must be within [-45, 45] deg");
      }
    }
    if (s.kind === "tilted_plane_seam" || s.kind === "cylindrical_fillet_seam") {
      if (!Number.isFinite(s.groove_depth_m) || s.groove_depth_m < 0 || s.groove_depth_m > 0.03) {
        errors.push("surface_3d.groove_depth_m must be in [0, 0.03] m");
      }
      if (
        !Number.isFinite(s.groove_half_width_m) ||
        s.groove_half_width_m < 0.0005 ||
        s.groove_half_width_m > 0.05
      ) {
        errors.push("surface_3d.groove_half_width_m must be in [0.0005, 0.05] m");
      }
    } else if (s.kind === "lap_joint_seam") {
      if (!Number.isFinite(s.step_height_m) || s.step_height_m < 0.001 || s.step_height_m > 0.025) {
        errors.push("surface_3d.step_height_m must be in [0.001, 0.025] m");
      }
    } else if (s.kind === "fillet_corner_seam") {
      if (!Number.isFinite(s.dihedral_deg) || s.dihedral_deg < 85 || s.dihedral_deg > 155) {
        errors.push("surface_3d.dihedral_deg must be in [85, 155] deg");
      }
    } else if (s.kind === "curved_variable_gap_seam") {
      if (Math.abs(s.lateral_amp_m) > 0.04) {
        errors.push("surface_3d.lateral_amp_m must be in [-0.04, 0.04] m");
      }
      if (!Number.isFinite(s.lateral_wavelength_m) || s.lateral_wavelength_m < 0.03) {
        errors.push("surface_3d.lateral_wavelength_m must be >= 0.03 m");
      }
    }
  }
  if (cfg.laser) {
    if (cfg.laser.control.tool_lookahead_m < 0 || cfg.laser.control.tool_lookahead_m > 0.08) {
      errors.push("laser.control.tool_lookahead_m must be in [0, 0.08] m");
    }
    if (
      cfg.laser.hazards.ghost_reflection_strength < 0 ||
      cfg.laser.hazards.ghost_reflection_strength > 1
    ) {
      errors.push("laser.hazards.ghost_reflection_strength must be in [0, 1]");
    }
  }
  const gates: [string, number | null | undefined][] = [
    ["gate.max_cross_track_rms_mm", cfg.gate.max_cross_track_rms_mm],
    ["gate.max_final_pos_mm", cfg.gate.max_final_pos_mm],
    ["gate.max_yaw_rms_deg", cfg.gate.max_yaw_rms_deg],
    ["gate.max_standoff_rms_mm", cfg.gate.max_standoff_rms_mm],
  ];
  for (const [k, v] of gates) {
    if (v != null && (!Number.isFinite(v) || v <= 0)) {
      errors.push(`${k} must be > 0`);
    }
  }
  if (cfg.part_elevation_mm != null) {
    if (!Number.isFinite(cfg.part_elevation_mm) || cfg.part_elevation_mm < -20 || cfg.part_elevation_mm > 150) {
      errors.push("part_elevation_mm must be in [-20, 150] mm");
    }
  }
  if (cfg.part_tilt_deg != null) {
    const [r, p] = cfg.part_tilt_deg;
    if (!Number.isFinite(r) || !Number.isFinite(p) || Math.abs(r) > 25 || Math.abs(p) > 25) {
      errors.push("part_tilt_deg roll and pitch must be within [-25, 25] deg");
    }
  }
  return errors;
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

export function buildCliCommand(cfg: ScenarioConfig): string {
  const filename = `${slugifyTitle(cfg.custom_title?.trim() || cfg.id)}.json`;
  const parts = [`cargo run --release -p vg-cli -- run --config ${filename}`];
  const stereo = cliStereoSlug(cfg.stereo_rig);
  if (stereo) parts.push(`--stereo ${stereo}`);
  if (cfg.part_elevation_mm != null && Math.abs(cfg.part_elevation_mm) > 1e-6) {
    parts.push(`--elevation-mm ${cfg.part_elevation_mm}`);
  }
  if (
    cfg.part_tilt_deg != null &&
    (Math.abs(cfg.part_tilt_deg[0]) > 1e-6 || Math.abs(cfg.part_tilt_deg[1]) > 1e-6)
  ) {
    parts.push(`--tilt-deg ${cfg.part_tilt_deg[0]},${cfg.part_tilt_deg[1]}`);
  }
  return parts.join(" ");
}

interface EditorState {
  draft: ScenarioConfig | null;
  rawJson: string;
  jsonError: string | null;
  loadingConfig: boolean;
  activeSection: EditorSection;
  savedScenarios: SavedCustomScenario[];
  preview: PreviewSceneResponse | null;
  previewLoading: boolean;
  previewError: string | null;

  setActiveSection: (s: EditorSection) => void;
  loadPreset: (slug: string) => Promise<void>;
  loadConfig: (cfg: ScenarioConfig) => void;
  updateDraft: (mutator: (prev: ScenarioConfig) => ScenarioConfig) => void;
  setRawJson: (text: string) => void;
  formatRawJson: () => void;
  saveCurrent: (name?: string) => SavedCustomScenario | null;
  deleteSaved: (id: string) => void;
  requestPreview: () => Promise<void>;
}

let previewTimer: ReturnType<typeof setTimeout> | null = null;
let previewSeq = 0;

function schedulePreview(): void {
  if (previewTimer) clearTimeout(previewTimer);
  previewTimer = setTimeout(() => {
    void useEditorStore.getState().requestPreview();
  }, 240);
}

export const useEditorStore = create<EditorState>((set, get) => ({
  draft: null,
  rawJson: "",
  jsonError: null,
  loadingConfig: false,
  activeSection: "task",
  savedScenarios: loadSavedFromStorage(),
  preview: null,
  previewLoading: false,
  previewError: null,

  setActiveSection: (activeSection) => set({ activeSection }),

  loadPreset: async (slug) => {
    set({ loadingConfig: true, previewError: null });
    try {
      const cfg = await api.scenarioConfig(slug);
      set({
        draft: cfg,
        rawJson: JSON.stringify(cfg, null, 2),
        jsonError: null,
        loadingConfig: false,
      });
      void get().requestPreview();
    } catch (err) {
      set({
        loadingConfig: false,
        previewError: err instanceof Error ? err.message : String(err),
      });
    }
  },

  loadConfig: (cfg) => {
    const clone = JSON.parse(JSON.stringify(cfg)) as ScenarioConfig;
    set({
      draft: clone,
      rawJson: JSON.stringify(clone, null, 2),
      jsonError: null,
      previewError: null,
    });
    void get().requestPreview();
  },

  updateDraft: (mutator) => {
    const cur = get().draft;
    if (!cur) return;
    const next = mutator(cur);
    set({
      draft: next,
      rawJson: JSON.stringify(next, null, 2),
      jsonError: null,
    });
    schedulePreview();
  },

  setRawJson: (text) => {
    set({ rawJson: text });
    try {
      const parsed = JSON.parse(text) as ScenarioConfig;
      if (!parsed || typeof parsed !== "object" || typeof parsed.id !== "string") {
        set({ jsonError: "JSON must represent a valid ScenarioConfig with an `id` field." });
        return;
      }
      set({ draft: parsed, jsonError: null });
      schedulePreview();
    } catch (err) {
      set({ jsonError: err instanceof Error ? err.message : String(err) });
    }
  },

  formatRawJson: () => {
    const cur = get().draft;
    if (!cur) return;
    set({ rawJson: JSON.stringify(cur, null, 2), jsonError: null });
  },

  saveCurrent: (name) => {
    const cur = get().draft;
    if (!cur) return null;
    const trimmed = name?.trim() || cur.custom_title?.trim() || `${cur.id} copy`;
    const copy: ScenarioConfig = { ...JSON.parse(JSON.stringify(cur)), custom_title: trimmed };
    const id = `${slugifyTitle(trimmed)}_${Date.now().toString(36)}`;
    const entry: SavedCustomScenario = {
      id,
      name: trimmed,
      updatedAt: new Date().toISOString(),
      config: copy,
    };
    const existing = get().savedScenarios.filter((s) => s.name !== trimmed);
    const next = [entry, ...existing].slice(0, 40);
    persistSaved(next);
    set({
      draft: copy,
      rawJson: JSON.stringify(copy, null, 2),
      savedScenarios: next,
    });
    return entry;
  },

  deleteSaved: (id) => {
    const next = get().savedScenarios.filter((s) => s.id !== id);
    persistSaved(next);
    set({ savedScenarios: next });
  },

  requestPreview: async () => {
    const { draft, jsonError } = get();
    if (!draft || jsonError) return;
    const localErrors = validateDraftLocal(draft);
    if (localErrors.length > 0) {
      set({ previewError: localErrors[0] ?? "Invalid configuration", previewLoading: false });
      return;
    }
    const seq = ++previewSeq;
    set({ previewLoading: true, previewError: null });
    try {
      const preview = await api.previewScene(draft);
      if (seq !== previewSeq) return;
      set({ preview, previewLoading: false, previewError: null });
    } catch (err) {
      if (seq !== previewSeq) return;
      set({
        previewLoading: false,
        previewError: err instanceof Error ? err.message : String(err),
      });
    }
  },
}));
