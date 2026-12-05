import { useGuidanceStore } from "../store/useGuidanceStore";

/** Overlay (no layout impact) shown on the views when the settings differ from the run on screen. */
export function StalePill() {
  const dirty = useGuidanceStore((s) => s.paramsDirty);
  if (!dirty) return null;
  return (
    <div
      className="pointer-events-none absolute top-2 right-2 z-10 rounded-control border border-amber-500/60 bg-surface/90 px-2 py-0.5 text-[11px] font-medium text-amber-500 backdrop-blur-xs"
      role="status"
    >
      Showing previous run
    </div>
  );
}
