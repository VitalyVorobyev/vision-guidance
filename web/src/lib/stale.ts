import type { StaleReason } from "../store/useGuidanceStore";

/** How the page says that the run on screen is not what a run would give now. */
export const STALE_TEXT: Record<StaleReason, { short: string; button: string; long: string }> = {
  scenario: {
    short: "other scenario",
    button: "Run chosen scenario",
    long: "The run on screen is one of another scenario.",
  },
  settings: {
    short: "settings changed",
    button: "Re-run (settings changed)",
    long: "The run on screen was made with other settings.",
  },
  cell: { short: "other cell", button: "Re-run (other cell)", long: "The run on screen was made in another cell." },
};
