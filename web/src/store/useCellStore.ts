/**
 * Which cell the Studio works in, the cells the server offers, and the robots of the cells on
 * screen. The server reads and judges the cell files; this store keeps what it answered.
 */

import { useEffect } from "react";
import { create } from "zustand";
import { api } from "../api/client";
import { errorMessages } from "../lib/apiError";
import { cellKey, standingOf } from "../lib/cells";
import { HEALTHY, type MeshHealth } from "../lib/robotScene";
import type { CellId, CellList, RobotInfo } from "../types/api";

interface CellState {
  /** The server's last list; null until the first one arrives. */
  list: CellList | null;
  loadingList: boolean;
  /** Why the last list did not arrive; `list` is then the one before. */
  listError: string[] | null;
  /** Have the server read its cell folder again. */
  loadList: () => Promise<void>;

  /** The cell that runs, previews and comparisons use; null for the built-in one. */
  selected: CellId | null;
  /** Work in another cell. The stores that hold results follow the change themselves. */
  select: (id: CellId | null) => void;

  /** Robots by `cellKey`; null when the server gave none. */
  robots: Record<string, RobotInfo | null>;
  loadRobot: (id: CellId | null) => Promise<void>;

  /** What the 3D view has learned about the link meshes, by `RobotInfo.assets_url`. */
  meshHealth: Record<string, Partial<MeshHealth>>;
  reportMeshes: (info: RobotInfo, seen: Partial<Omit<MeshHealth, "forced">>) => void;
  /** The viewer asked for the meshes also when they draw slowly. */
  meshesForced: boolean;
  forceMeshes: () => void;
}

let listSeq = 0;
/** Robots that were asked for and not refused, by `cellKey`. */
const asked = new Set<string>();

export const useCellStore = create<CellState>((set, get) => ({
  list: null,
  loadingList: false,
  listError: null,
  loadList: async () => {
    const seq = ++listSeq;
    set({ loadingList: true });
    try {
      const list = await api.cells();
      if (seq === listSeq) set({ list, loadingList: false, listError: null });
    } catch (err) {
      if (seq === listSeq) set({ loadingList: false, listError: errorMessages(err) });
    }
  },

  selected: null,
  select: (id) => {
    const builtIn = get().list?.cells.find((c) => c.built_in)?.id;
    const next = id && builtIn && cellKey(id) === cellKey(builtIn) ? null : id;
    if (cellKey(next) !== cellKey(get().selected)) set({ selected: next });
  },

  robots: {},
  loadRobot: async (id) => {
    const key = cellKey(id);
    if (asked.has(key)) return;
    asked.add(key);
    const robot = await api.robot(id).catch(() => {
      asked.delete(key);
      return null;
    });
    set((s) => ({ robots: { ...s.robots, [key]: robot } }));
  },

  meshHealth: {},
  reportMeshes: (info, seen) =>
    set((s) => ({
      meshHealth: { ...s.meshHealth, [info.assets_url]: { ...s.meshHealth[info.assets_url], ...seen } },
    })),
  meshesForced: false,
  forceMeshes: () => set({ meshesForced: true }),
}));

/** The robot of `cell` (absent: the built-in cell); undefined while it is loading. */
export function useRobotInfo(cell: CellId | null | undefined): RobotInfo | null | undefined {
  const key = cellKey(cell);
  useEffect(() => {
    void useCellStore.getState().loadRobot(cell ?? null);
    // The key says everything about the cell; its object is a new one with every run.
  }, [key]);
  return useCellStore((s) => s.robots[key]);
}

export function useMeshHealth(info: RobotInfo | null | undefined): MeshHealth {
  const seen = useCellStore((s) => (info ? s.meshHealth[info.assets_url] : undefined));
  const forced = useCellStore((s) => s.meshesForced);
  return { ...HEALTHY, ...seen, forced };
}

/** The file of the chosen cell may have been edited meanwhile: ask, unless there is no such file. */
export function checkSelectedCell(): void {
  const { selected, loadList } = useCellStore.getState();
  if (selected) void loadList();
}

/** The chosen cell compared with the server's last list. */
export const useCellStanding = () => {
  const list = useCellStore((s) => s.list);
  const selected = useCellStore((s) => s.selected);
  return standingOf(list, selected);
};
