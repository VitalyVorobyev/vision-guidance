import { useStaleReason } from "../store/useGuidanceStore";

/** Overlay (no layout impact) shown on the views when a run would give something else now than the one on screen. */
export function StalePill() {
  const stale = useStaleReason();
  if (!stale) return null;
  return (
    <div
      className="pointer-events-none absolute top-2 right-2 z-10 rounded-control border border-amber-500/60 bg-surface/90 px-2 py-0.5 text-[11px] font-medium text-amber-500 backdrop-blur-xs"
      role="status"
    >
      {stale === "saved" ? "Showing saved run" : "Showing previous run"}
    </div>
  );
}
