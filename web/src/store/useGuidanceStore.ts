import { create } from "zustand";
import { api } from "../api/client";
import type {
  CompareResponse,
  ControllerMode,
  FrameResponse,
  RunRequest,
  RunResponse,
  ScenarioDescriptor,
  ShapePreset,
  SweepPoint,
} from "../types/api";

export type WorkspaceTab = "studio" | "compare" | "sweep";

export type ComparePresetId =
  | "e4_feedback_vs_open"
  | "e4_uncertainty_ablation"
  | "e3_ekf_vs_no_ekf"
  | "e2_coarse_vs_hybrid"
  | "e5_nominal_vs_calib_mismatch"
  | "active_view_vs_fixed"
  | "e0_pbvs_vs_ibvs"
  | "e0_calib_mismatch";

interface GuidanceState {
  workspaceTab: WorkspaceTab;
  setWorkspaceTab: (t: WorkspaceTab) => void;

  scenarios: ScenarioDescriptor[];
  activeScenario: string;
  seed: number;
  shapePreset: ShapePreset;
  controllerOverride: ControllerMode;
  disturbanceMm: number;
  disturbanceYawDeg: number;
  delayMs: number;
  dropoutEnabled: boolean;
  calibMismatchMm: number;
  calibMismatchDeg: number;

  setParams: (patch: Partial<GuidanceParamsPatch>) => void;
  selectScenario: (slug: string) => void;

  runData: RunResponse | null;
  running: boolean;
  error: string | null;
  runSimulation: () => Promise<void>;

  stepIndex: number;
  setStepIndex: (idx: number) => void;
  playing: boolean;
  setPlaying: (p: boolean) => void;
  playbackSpeed: 0.25 | 1 | 2;
  setPlaybackSpeed: (s: 0.25 | 1 | 2) => void;

  activeCamera: "eih" | "ext";
  setActiveCamera: (c: "eih" | "ext") => void;
  frameData: FrameResponse | null;
  loadingFrame: boolean;
  fetchFrame: (idx?: number, cam?: "eih" | "ext") => Promise<void>;

  comparePreset: ComparePresetId;
  compareData: CompareResponse | null;
  loadingCompare: boolean;
  runCompare: (preset?: ComparePresetId) => Promise<void>;

  sweepData: SweepPoint[];
  loadingSweep: boolean;
  runLatencySweep: () => Promise<void>;

  init: () => Promise<void>;
}

export interface GuidanceParamsPatch {
  seed: number;
  shapePreset: ShapePreset;
  controllerOverride: ControllerMode;
  disturbanceMm: number;
  disturbanceYawDeg: number;
  delayMs: number;
  dropoutEnabled: boolean;
  calibMismatchMm: number;
  calibMismatchDeg: number;
}

function defaultsForSlug(slug: string): Partial<GuidanceParamsPatch> {
  if (slug === "e4_eye_in_hand_contour_follow") {
    return {
      seed: 401,
      shapePreset: "kidney",
      controllerOverride: "contour_closed_loop",
      disturbanceMm: 4.5,
      disturbanceYawDeg: 2.0,
      delayMs: 15,
      dropoutEnabled: false,
      calibMismatchMm: 0,
      calibMismatchDeg: 0,
    };
  }
  if (slug === "e4_open_loop_baseline") {
    return {
      seed: 401,
      shapePreset: "kidney",
      controllerOverride: "open_loop_baseline",
      disturbanceMm: 4.5,
      disturbanceYawDeg: 2.0,
      delayMs: 15,
      dropoutEnabled: false,
      calibMismatchMm: 0,
      calibMismatchDeg: 0,
    };
  }
  if (slug === "e4_occlusion_hold_stop") {
    return {
      seed: 403,
      shapePreset: "kidney",
      controllerOverride: "contour_closed_loop",
      disturbanceMm: 0,
      disturbanceYawDeg: 0,
      delayMs: 15,
      dropoutEnabled: true,
      calibMismatchMm: 0,
      calibMismatchDeg: 0,
    };
  }
  if (slug === "e0_pbvs_converge") {
    return {
      seed: 101,
      shapePreset: "straight_edge",
      controllerOverride: "pbvs",
      disturbanceMm: 0,
      disturbanceYawDeg: 0,
      delayMs: 0,
      dropoutEnabled: false,
      calibMismatchMm: 0,
      calibMismatchDeg: 0,
    };
  }
  if (slug === "e0_ibvs_converge") {
    return {
      seed: 102,
      shapePreset: "straight_edge",
      controllerOverride: "ibvs",
      disturbanceMm: 0,
      disturbanceYawDeg: 0,
      delayMs: 0,
      dropoutEnabled: false,
      calibMismatchMm: 0,
      calibMismatchDeg: 0,
    };
  }
  if (slug === "e0_line_follow_disturbance") {
    return {
      seed: 103,
      shapePreset: "straight_edge",
      controllerOverride: "contour_closed_loop",
      disturbanceMm: 6.0,
      disturbanceYawDeg: 2.5,
      delayMs: 20,
      dropoutEnabled: false,
      calibMismatchMm: 0,
      calibMismatchDeg: 0,
    };
  }
  if (slug === "e0_calibration_mismatch") {
    return {
      seed: 104,
      shapePreset: "straight_edge",
      controllerOverride: "contour_closed_loop",
      disturbanceMm: 0,
      disturbanceYawDeg: 0,
      delayMs: 0,
      dropoutEnabled: false,
      calibMismatchMm: 3.0,
      calibMismatchDeg: 1.5,
    };
  }
  if (slug === "e0_lost_observation_stop") {
    return {
      seed: 105,
      shapePreset: "straight_edge",
      controllerOverride: "contour_closed_loop",
      disturbanceMm: 0,
      disturbanceYawDeg: 0,
      delayMs: 0,
      dropoutEnabled: true,
      calibMismatchMm: 0,
      calibMismatchDeg: 0,
    };
  }
  return {
    seed: 201,
    shapePreset: slug === "e1_external_line_open_loop" ? "straight_edge" : "kidney",
    controllerOverride: "open_loop_baseline",
    disturbanceMm: 0,
    disturbanceYawDeg: 0,
    delayMs: 0,
    dropoutEnabled: false,
    calibMismatchMm: 0,
    calibMismatchDeg: 0,
  };
}

export const useGuidanceStore = create<GuidanceState>((set, get) => ({
  workspaceTab: "studio",
  setWorkspaceTab: (workspaceTab) => set({ workspaceTab }),

  scenarios: [],
  activeScenario: "e4_eye_in_hand_contour_follow",
  seed: 401,
  shapePreset: "kidney",
  controllerOverride: "contour_closed_loop",
  disturbanceMm: 4.5,
  disturbanceYawDeg: 2.0,
  delayMs: 15,
  dropoutEnabled: false,
  calibMismatchMm: 0,
  calibMismatchDeg: 0,

  setParams: (patch) => set((s) => ({ ...s, ...patch })),

  selectScenario: (slug) => {
    const defaults = defaultsForSlug(slug);
    set((s) => ({ ...s, activeScenario: slug, ...defaults }));
    void get().runSimulation();
  },

  runData: null,
  running: false,
  error: null,

  runSimulation: async () => {
    const s = get();
    set({ running: true, error: null, playing: false });
    const req: RunRequest = {
      scenario: s.activeScenario,
      seed: s.seed,
      shape_preset: s.shapePreset,
      controller: s.controllerOverride,
      disturbance_mm: s.disturbanceMm,
      disturbance_yaw_deg: s.disturbanceYawDeg,
      delay_ms: s.delayMs,
      dropout_enabled: s.dropoutEnabled,
      calib_mismatch_mm: s.calibMismatchMm,
      calib_mismatch_deg: s.calibMismatchDeg,
    };
    try {
      const data = await api.run(req);
      set({ runData: data, stepIndex: 0, running: false });
      await get().fetchFrame(0, s.activeCamera);
    } catch (err) {
      set({
        running: false,
        error: err instanceof Error ? err.message : String(err),
      });
    }
  },

  stepIndex: 0,
  setStepIndex: (idx) => {
    const maxIdx = (get().runData?.log.steps.length ?? 1) - 1;
    const clamped = Math.max(0, Math.min(maxIdx, idx));
    set({ stepIndex: clamped });
    void get().fetchFrame(clamped, get().activeCamera);
  },
  playing: false,
  setPlaying: (playing) => set({ playing }),
  playbackSpeed: 1,
  setPlaybackSpeed: (playbackSpeed) => set({ playbackSpeed }),

  activeCamera: "eih",
  setActiveCamera: (activeCamera) => {
    set({ activeCamera });
    void get().fetchFrame(get().stepIndex, activeCamera);
  },
  frameData: null,
  loadingFrame: false,
  fetchFrame: async (idx, cam) => {
    const s = get();
    if (!s.runData) return;
    const targetIdx = idx ?? s.stepIndex;
    const targetCam = cam ?? s.activeCamera;
    set({ loadingFrame: true });
    try {
      const frame = await api.frame(s.runData.run_id, targetIdx, targetCam);
      // Avoid stale overwrites when scrubbing rapidly.
      if (get().stepIndex === targetIdx && get().activeCamera === targetCam) {
        set({ frameData: frame, loadingFrame: false });
      } else {
        set({ loadingFrame: false });
      }
    } catch {
      set({ loadingFrame: false });
    }
  },

  comparePreset: "e4_feedback_vs_open",
  compareData: null,
  loadingCompare: false,
  runCompare: async (preset) => {
    const p = preset ?? get().comparePreset;
    set({ comparePreset: p, loadingCompare: true });
    try {
      const data = await api.comparePreset(p);
      set({ compareData: data, loadingCompare: false });
    } catch (err) {
      set({
        loadingCompare: false,
        error: err instanceof Error ? err.message : String(err),
      });
    }
  },

  sweepData: [],
  loadingSweep: false,
  runLatencySweep: async () => {
    const s = get();
    set({ loadingSweep: true });
    try {
      const pts = await api.sweep(s.activeScenario, [0, 20, 40, 60, 80, 100, 120], s.seed);
      set({ sweepData: pts, loadingSweep: false });
    } catch (err) {
      set({
        loadingSweep: false,
        error: err instanceof Error ? err.message : String(err),
      });
    }
  },

  init: async () => {
    try {
      const scenarios = await api.scenarios();
      set({ scenarios });
    } catch {
      // Initial scenarios fetch failure surfaces on first run.
    }
    await get().runSimulation();
    void get().runCompare("e4_feedback_vs_open");
  },
}));
