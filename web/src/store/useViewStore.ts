/**
 * View preferences of the Studio: what the 3D view overlays, where it looks from, and how the
 * second camera's inset sits. Kept apart from the run state and remembered across reloads.
 */

import { create } from "zustand";
import { createJSONStorage, persist } from "zustand/middleware";
import type { InsetCorner } from "../lib/frameOverlay";

export type { InsetCorner };
/** Where the 3D view looks from: free orbit, or through the external camera. */
export type Viewpoint = "orbit" | "external";

export interface ViewState {
  /** Frame axes and camera frustums in the 3D view. Off gives a photo-like view. */
  showGuides: boolean;
  setShowGuides: (v: boolean) => void;
  viewpoint: Viewpoint;
  setViewpoint: (v: Viewpoint) => void;
  /** The second camera's picture-in-picture inset is folded to a tab. */
  insetFolded: boolean;
  setInsetFolded: (v: boolean) => void;
  insetCorner: InsetCorner;
  setInsetCorner: (c: InsetCorner) => void;
  /** Scenario browser dialog is open. */
  browserOpen: boolean;
  setBrowserOpen: (v: boolean) => void;
}

export const useViewStore = create<ViewState>()(
  persist(
    (set) => ({
      showGuides: true,
      setShowGuides: (showGuides) => set({ showGuides }),
      viewpoint: "orbit",
      setViewpoint: (viewpoint) => set({ viewpoint }),
      insetFolded: false,
      setInsetFolded: (insetFolded) => set({ insetFolded }),
      // Top-right holds the "showing previous run" pill.
      insetCorner: "top-left",
      setInsetCorner: (insetCorner) => set({ insetCorner }),
      browserOpen: false,
      setBrowserOpen: (browserOpen) => set({ browserOpen }),
    }),
    {
      name: "vg-studio-view",
      storage: createJSONStorage(() => localStorage),
      partialize: ({ showGuides, insetFolded, insetCorner }) => ({ showGuides, insetFolded, insetCorner }),
    },
  ),
);
