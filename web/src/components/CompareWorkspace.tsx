import { useState } from "react";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { CellNotice } from "./CellMenu";
import { ChoiceGroup } from "./ChoiceGroup";
import { ComparePanel } from "./ComparePanel";
import { LawComparePanel } from "./LawComparePanel";

type Mode = "presets" | "laws";

/** Compare: two scenarios that differ in one thing, or guidance laws side by side on one pose-reach start. */
export function CompareWorkspace() {
  const [mode, setMode] = useState<Mode>("laws");
  const hasPoseReach = useGuidanceStore((s) => s.scenarios.some((d) => (d.guidance_laws?.length ?? 0) > 0));
  // Older servers have no pose-reach scenarios: show only the presets, no mode switch.
  const effective: Mode = hasPoseReach ? mode : "presets";
  return (
    <div className="flex h-full flex-col bg-ground">
      {hasPoseReach && (
        <div className="flex shrink-0 items-center gap-2 border-b border-line bg-surface px-3 py-1.5">
          <span className="text-xs text-fg-muted">Compare</span>
          <ChoiceGroup<Mode>
            ariaLabel="Comparison kind"
            value={effective}
            options={[
              { value: "laws", label: "Guidance laws (pose reach)" },
              { value: "presets", label: "Pairs of scenarios" },
            ]}
            onValueChange={setMode}
            className="flex-nowrap"
          />
        </div>
      )}
      <CellNotice className="m-3 mb-0 shrink-0" />
      <div className="min-h-0 flex-1">{effective === "laws" ? <LawComparePanel /> : <ComparePanel />}</div>
    </div>
  );
}
