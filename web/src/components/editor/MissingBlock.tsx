import { useState } from "react";
import { Button } from "@vitavision/ui";
import { api } from "../../api/client";
import { errorMessages } from "../../lib/apiError";
import { isPlatformMotion, scenarioForTask } from "../../lib/runFamily";
import { useCellStore } from "../../store/useCellStore";
import { useEditorStore } from "../../store/useEditorStore";
import { useGuidanceStore } from "../../store/useGuidanceStore";
import type { ScenarioConfig } from "../../types/api";

/** The blocks that the task of `cfg` cannot do without and that are missing. */
function missingBlocks(cfg: ScenarioConfig): ("task" | "object_motion")[] {
  if (cfg.task.kind === "planar_contour" && cfg.task.contour == null) return ["task"];
  if (cfg.task.kind === "set_point" && cfg.task.pbvs == null) return ["task"];
  if (cfg.task.kind === "pose_reach" && cfg.task.law == null) return ["task"];
  if (cfg.task.kind === "part_following") {
    const missing = cfg.task.asset == null ? (["task"] as const) : [];
    return isPlatformMotion(cfg.object_motion) ? [...missing] : [...missing, "object_motion"];
  }
  if (cfg.task.kind === "seam" && cfg.task.surface_3d == null && cfg.task.seam_kind == null) return ["task"];
  return [];
}

/**
 * After a change of the task: the way to the block that the new task needs. It has dozens of values
 * without a default, so it comes from a scenario of that task.
 */
export function MissingBlock({ draft }: { draft: ScenarioConfig }) {
  const from = scenarioForTask(useGuidanceStore((s) => s.scenarios), draft);
  const takeSettings = useEditorStore((s) => s.takeSettings);
  const [problem, setProblem] = useState<string[]>([]);
  const missing = missingBlocks(draft);
  if (missing.length === 0 || !from) return null;
  const take = async () => {
    setProblem([]);
    try {
      const preset = await api.scenarioConfig(from.slug, useCellStore.getState().selected);
      // The user may have gone on editing, and what the new task has already stays.
      takeSettings((c) =>
        Object.fromEntries(missingBlocks(c).map((key) => [key, key === "task" ? { ...preset.task, ...c.task } : preset[key]])),
      );
    } catch (err) {
      setProblem(errorMessages(err));
    }
  };
  return (
    <div className="flex flex-col items-start gap-1">
      <Button size="sm" variant="secondary" className="h-auto min-h-7 py-1" onClick={() => void take()}>
        Take {missing.join(" and ")} from the scenario {from.slug}
      </Button>
      {problem.map((text) => (
        <p key={text} role="alert">
          {text}
        </p>
      ))}
    </div>
  );
}
