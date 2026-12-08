import { Badge, Button, ThemeToggle, Tooltip } from "@vitavision/ui";
import { Play, RefreshCw, RotateCw } from "lucide-react";
import { scenarioMeta } from "../lib/runModel";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { ScenarioBrowser, ScenarioButton } from "./ScenarioBrowser";

/** Evidence tier labels (ADR 0008). Runs are tier A or B; tier C appears in replayed Cycles datasets. */
const FIDELITY_LABEL: Record<string, string> = {
  analytical: "Tier A · analytical",
  synthetic_image: "Tier B · synthetic image",
  physically_rendered: "Tier C · physically rendered",
  replayed_real: "Tier R · replayed real",
  live_physical: "Tier L · live hardware",
};

/** The single place a simulation is computed. Everything else only replays or edits settings. */
function RunButton() {
  const running = useGuidanceStore((s) => s.running);
  const dirty = useGuidanceStore((s) => s.paramsDirty);
  const runSimulation = useGuidanceStore((s) => s.runSimulation);

  const label = running ? "Running…" : dirty ? "Re-run (settings changed)" : "Run simulation";
  const tip = dirty
    ? "The settings no longer match the run on screen. Compute a new run with the current settings."
    : "Compute a new run on the server with the current settings, then replay it below.";
  return (
    <Tooltip content={tip}>
      <Button
        size="sm"
        onClick={() => void runSimulation()}
        disabled={running}
        // Amber instead of the signal blue: "what you see is out of date" must read differently from "ready".
        className={dirty && !running ? "border-amber-500 bg-amber-500 text-black hover:bg-amber-400" : ""}
      >
        {running ? (
          <RefreshCw className="size-3.5 animate-spin" />
        ) : dirty ? (
          <RotateCw className="size-3.5" />
        ) : (
          <Play className="size-3.5" />
        )}
        {label}
      </Button>
    </Tooltip>
  );
}

export function Toolbar() {
  const runData = useGuidanceStore((s) => s.runData);
  const scenarios = useGuidanceStore((s) => s.scenarios);
  const activeScenario = useGuidanceStore((s) => s.activeScenario);
  const activeCustomConfig = useGuidanceStore((s) => s.activeCustomConfig);
  const summary = runData?.log.summary;
  // Compare and Sweep have their own run buttons; the header's one is for the Studio run.
  const inStudio = useGuidanceStore((s) => s.workspaceTab) === "studio";

  const fidelity = runData?.log.fidelity;
  const fidelityLabel = fidelity ? (FIDELITY_LABEL[fidelity] ?? fidelity) : "Ready";
  const meta = scenarioMeta(scenarios, runData, activeScenario);
  const fidelityTip = meta?.fidelity_note
    ? `${meta.fidelity_note} Controller sees assumed calibration only; ground truth scores error.`
    : "Runs are deterministic on the server; controller sees assumed calibration only.";

  return (
    <div className="flex h-11 items-center justify-between border-b border-line bg-surface px-3">
      <div className="flex min-w-0 items-center gap-2.5">
        <span className="font-mono text-sm font-semibold tracking-tight text-fg">
          vision-guidance
        </span>
        <span className="hidden text-xs text-fg-muted 2xl:inline">UR5e Visual Guidance Studio</span>
        {inStudio && <ScenarioButton />}
        {inStudio && activeCustomConfig && (
          <Tooltip content="Running a custom configuration authored in the Scenario Editor">
            <span className="inline-flex">
              <Badge tone="warning">
                {activeCustomConfig.custom_title?.trim() || "Custom"}
              </Badge>
            </span>
          </Tooltip>
        )}
        {inStudio && (
          <Tooltip content={fidelityTip}>
            <span className="inline-flex cursor-help">
              <Badge tone="info">{fidelityLabel}</Badge>
            </span>
          </Tooltip>
        )}
        {inStudio && summary && (
          <Badge tone={summary.success ? "normal" : "defect"}>
            {summary.success ? "Gate passed" : "Gate failed"}
          </Badge>
        )}
        {inStudio && summary && (summary.recovery_count ?? 0) > 0 && (
          <Badge tone="info">recoveries: {summary.recovery_count}</Badge>
        )}
      </div>

      <div className="flex shrink-0 items-center gap-2">
        {inStudio && summary && (
          <span className="hidden font-mono text-[11px] text-fg-muted xl:inline">
            sim {summary.total_sim_time_s.toFixed(2)} s · computed in{" "}
            {summary.total_wall_time_ms.toFixed(0)} ms
          </span>
        )}
        {inStudio && <RunButton />}
        <ThemeToggle />
      </div>
      <ScenarioBrowser />
    </div>
  );
}
