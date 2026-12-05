import { Select } from "@vitavision/ui";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { lawColour } from "../lib/poseReach";
import type { GuidanceLawMeta, ScenarioDescriptor } from "../types/api";

/** The scenarios that have guidance laws, i.e. the pose-reach ones. */
export function usePoseScenarios(): ScenarioDescriptor[] {
  const scenarios = useGuidanceStore((s) => s.scenarios);
  return scenarios.filter((s) => (s.guidance_laws?.length ?? 0) > 0);
}

export function ScenarioSelect({
  value,
  onChange,
  scenarios,
}: {
  value: string;
  onChange: (slug: string) => void;
  scenarios: ScenarioDescriptor[];
}) {
  return (
    <Select
      aria-label="Pose-reach scenario"
      value={value}
      onValueChange={(v) => v && onChange(v)}
      options={scenarios.map((s) => ({
        value: s.slug,
        label: s.title.replace(/^G1:\s*Pose Reach\s*—\s*/, ""),
        note: s.fidelity === "synthetic_image" ? "images" : "analytical",
      }))}
      className="w-64"
    />
  );
}

/** Toggle buttons, one per law, in the law's own colour. */
export function LawToggles({
  laws,
  selected,
  onChange,
  min = 1,
  max = 4,
}: {
  laws: GuidanceLawMeta[];
  selected: string[];
  onChange: (next: string[]) => void;
  min?: number;
  max?: number;
}) {
  return (
    <div role="group" aria-label="Guidance laws" className="flex flex-wrap gap-1">
      {laws.map((l, i) => {
        const on = selected.includes(l.id);
        return (
          <button
            key={l.id}
            type="button"
            aria-pressed={on}
            title={l.description}
            onClick={() => {
              if (on && selected.length <= min) return;
              if (!on && selected.length >= max) return;
              // keep the server's order so colours and columns stay stable
              onChange(laws.map((x) => x.id).filter((id) => (id === l.id ? !on : selected.includes(id))));
            }}
            className={`inline-flex items-center gap-1.5 rounded-control border px-2 py-1 text-[11px] font-medium transition-colors focus-visible:outline-2 focus-visible:outline-signal ${
              on ? "border-fg-muted/60 bg-ground text-fg" : "border-line bg-ground/40 text-fg-muted opacity-70 hover:opacity-100"
            }`}
          >
            <span
              className="inline-block size-2.5 rounded-sm"
              style={{ backgroundColor: on ? lawColour(l.id, i) : "transparent", border: `1.5px solid ${lawColour(l.id, i)}` }}
            />
            {l.label}
          </button>
        );
      })}
    </div>
  );
}
