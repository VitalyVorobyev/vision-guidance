import { useState } from "react";
import { Button } from "@vitavision/ui";
import { api } from "../../api/client";
import { errorMessages } from "../../lib/apiError";
import { scenarioForTask } from "../../lib/runFamily";
import { useCellStore } from "../../store/useCellStore";
import { useGuidanceStore } from "../../store/useGuidanceStore";
import type { ScenarioConfig } from "../../types/api";
import type { SectionProps } from "./shared";

/** The blocks that the task of `cfg` cannot do without and that are missing. */
function missingBlocks(cfg: ScenarioConfig): ("pose_reach" | "object_follow" | "object_motion" | "surface_3d")[] {
  if (cfg.task === "pose_reach" && cfg.pose_reach == null) return ["pose_reach"];
  if (cfg.task === "part_following" && cfg.object_follow == null) {
    // A 3D part moves only with its platform.
    return cfg.object_motion.type === "rigid6_dof" ? ["object_follow"] : ["object_follow", "object_motion"];
  }
  if (cfg.task === "seam" && cfg.surface_3d == null && cfg.seam_kind == null) return ["surface_3d"];
  return [];
}

/**
 * After a change of the task: the way to the block that the new task needs. It has dozens of values
 * without a default, so it comes from a scenario of that task.
 */
export function MissingBlock({ draft, update }: SectionProps) {
  const from = scenarioForTask(useGuidanceStore((s) => s.scenarios), draft);
  const [problem, setProblem] = useState<string[]>([]);
  const missing = missingBlocks(draft);
  if (missing.length === 0 || !from) return null;
  const take = async () => {
    setProblem([]);
    try {
      const preset = await api.scenarioConfig(from.slug, useCellStore.getState().selected);
      // The user may have gone on editing.
      update((c) => ({ ...c, ...Object.fromEntries(missingBlocks(c).map((key) => [key, preset[key]])) }));
    } catch (err) {
      setProblem(errorMessages(err));
    }
  };
  return (
    <div className="flex flex-col items-start gap-1">
      <Button size="sm" variant="secondary" onClick={() => void take()}>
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
