import { create } from "zustand";
import { api } from "../api/client";
import { errorMessages } from "../lib/apiError";
import { Latest } from "../lib/latest";
import { checkSelectedCell, useCellStore } from "./useCellStore";
import type { McResponse, PoseCompareResponse } from "../types/api";

export type McEstimator = "off" | "on" | "both";

interface PoseReachState {
  // Law comparison
  cmpScenario: string;
  cmpLaws: string[];
  /** The target pose filter, if the user has chosen; else the scenario decides. */
  cmpEstimator: boolean | null;
  cmpSeedOverride: number | null;
  cmpData: PoseCompareResponse | null;
  cmpLoading: boolean;
  cmpError: string[] | null;
  setCmp: (patch: Partial<Pick<PoseReachState, "cmpScenario" | "cmpLaws" | "cmpEstimator" | "cmpSeedOverride">>) => void;
  runCmp: () => Promise<void>;

  // Monte Carlo
  mcScenario: string;
  mcLaws: string[];
  mcEstimator: McEstimator;
  mcTrials: number;
  mcBaseSeed: number;
  mcData: McResponse | null;
  mcLoading: boolean;
  mcError: string | null;
  mcStartedAt: number | null;
  setMc: (
    patch: Partial<Pick<PoseReachState, "mcScenario" | "mcLaws" | "mcEstimator" | "mcTrials" | "mcBaseSeed">>,
  ) => void;
  runMc: () => Promise<void>;
}

const msg = (e: unknown) => (e instanceof Error ? e.message : String(e));

/** The last comparison, until the cell changes. */
const latestCmp = new Latest();

export const usePoseReachStore = create<PoseReachState>((set, get) => ({
  cmpScenario: "g1_pose_reach_calib_mismatch",
  cmpLaws: ["look_then_move", "pbvs", "ibvs", "hybrid_2_5d"],
  cmpEstimator: null,
  cmpSeedOverride: null,
  cmpData: null,
  cmpLoading: false,
  cmpError: null,
  setCmp: (patch) => set(patch),
  runCmp: async () => {
    const s = get();
    const signal = latestCmp.start();
    const cell = useCellStore.getState().selected;
    set({ cmpLoading: true, cmpError: null });
    try {
      const data = await api.poseCompare({
        scenario: s.cmpScenario,
        laws: s.cmpLaws,
        ...(s.cmpEstimator != null ? { use_estimator: s.cmpEstimator } : {}),
        ...(s.cmpSeedOverride != null ? { seed: s.cmpSeedOverride } : {}),
        ...(cell ? { cell } : {}),
      }, signal);
      if (!signal.aborted) set({ cmpData: data, cmpLoading: false });
    } catch (e) {
      if (signal.aborted) return;
      set({ cmpLoading: false, cmpError: errorMessages(e) });
      checkSelectedCell();
    }
  },

  mcScenario: "g1_pose_reach_wide_start",
  mcLaws: ["look_then_move", "pbvs", "ibvs", "hybrid_2_5d"],
  mcEstimator: "off",
  mcTrials: 200,
  mcBaseSeed: 1000,
  mcData: null,
  mcLoading: false,
  mcError: null,
  mcStartedAt: null,
  setMc: (patch) => set(patch),
  runMc: async () => {
    const s = get();
    set({ mcLoading: true, mcError: null, mcStartedAt: Date.now() });
    try {
      const data = await api.poseMonteCarlo({
        scenario: s.mcScenario,
        trials: s.mcTrials,
        base_seed: s.mcBaseSeed,
        laws: s.mcLaws,
        estimator: s.mcEstimator,
      });
      set({ mcData: data, mcLoading: false });
    } catch (e) {
      set({ mcLoading: false, mcError: msg(e) });
    }
  },
}));

// A comparison in the previous cell says nothing about the one chosen now.
useCellStore.subscribe((s, prev) => {
  if (s.selected === prev.selected) return;
  latestCmp.stop();
  usePoseReachStore.setState({ cmpData: null, cmpError: null, cmpLoading: false });
});
