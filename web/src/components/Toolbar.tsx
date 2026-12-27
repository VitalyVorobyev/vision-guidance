import { Badge, Button, ThemeToggle, Tooltip } from "@vitavision/ui";
import { Play, Radio, RefreshCw, RotateCw, Square } from "lucide-react";
import { familyFlags } from "../lib/runFamily";
import { scenarioMeta, verdictText } from "../lib/runModel";
import { ownName } from "../lib/runName";
import { useCellStore, useRobotInfo } from "../store/useCellStore";
import { nextFamily, useGuidanceStore, useStaleReason } from "../store/useGuidanceStore";
import { STALE_TEXT } from "../lib/stale";
import { CellButton } from "./CellMenu";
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
  const stale = useStaleReason();
  const runSimulation = useGuidanceStore((s) => s.runSimulation);

  const label = running ? "Running…" : stale ? STALE_TEXT[stale].button : "Run simulation";
  const tip = stale
    ? `${STALE_TEXT[stale].long} Compute a new run with the current settings.`
    : "Compute a new run on the server with the current settings, then replay it below.";
  return (
    <Tooltip content={tip}>
      <Button
        size="sm"
        onClick={() => void runSimulation()}
        disabled={running}
        // Amber instead of the signal blue: "what you see is out of date" must read differently from "ready".
        className={stale && !running ? "border-amber-500 bg-amber-500 text-black hover:bg-amber-400" : ""}
      >
        {running ? (
          <RefreshCw className="size-3.5 animate-spin" />
        ) : stale ? (
          <RotateCw className="size-3.5" />
        ) : (
          <Play className="size-3.5" />
        )}
        {label}
      </Button>
    </Tooltip>
  );
}

/** Compute the run while watching it: steps and tracker images stream in, paced to simulated time. */
function LiveButton() {
  const running = useGuidanceStore((s) => s.running);
  const live = useGuidanceStore((s) => s.live);
  const runLive = useGuidanceStore((s) => s.runLive);
  const stopLive = useGuidanceStore((s) => s.stopLive);
  const { poseReach } = familyFlags(useGuidanceStore(nextFamily));
  const streaming = live != null && (live.status === "running" || live.status === "connecting");

  if (streaming) {
    return (
      <Tooltip content="Stop the live run. The steps received so far stay on screen but are not replayable.">
        <Button size="sm" variant="secondary" onClick={stopLive}>
          <Square className="size-3.5" />
          Stop live
        </Button>
      </Tooltip>
    );
  }
  return (
    <Tooltip
      content={
        poseReach
          ? "Live mode does not support pose-reach (G1) scenarios: their scene needs the seeded draw, known only after the run."
          : "Compute the run on the server while you watch it, paced to simulated time, with the measured cost of each frame against the camera period. Measured on this host, not hardware-in-the-loop."
      }
    >
      <span className="inline-flex">
        <Button size="sm" variant="secondary" onClick={() => void runLive()} disabled={running || poseReach}>
          <Radio className="size-3.5" />
          Run live
        </Button>
      </span>
    </Tooltip>
  );
}

export function Toolbar() {
  const robot = useRobotInfo(useCellStore((s) => s.selected));
  const runData = useGuidanceStore((s) => s.runData);
  const scenarios = useGuidanceStore((s) => s.scenarios);
  const activeScenario = useGuidanceStore((s) => s.activeScenario);
  const activeCustomConfig = useGuidanceStore((s) => s.activeCustomConfig);
  const customName = ownName(activeCustomConfig);
  const live = useGuidanceStore((s) => s.live);
  const stale = useStaleReason();
  const streaming = live != null && live.status !== "done";
  const summary = streaming ? undefined : runData?.log.summary;
  // Compare and Sweep have their own run buttons; the header's one is for the Studio run.
  const inStudio = useGuidanceStore((s) => s.workspaceTab) === "studio";

  const fidelity = runData?.log.fidelity;
  const fidelityLabel = fidelity ? (FIDELITY_LABEL[fidelity] ?? fidelity) : "Ready";
  const meta = scenarioMeta(scenarios, runData, activeScenario);
  const fidelityNote = runData ? runData.description?.fidelity_note : meta?.fidelity_note;
  const fidelityTip = fidelityNote
    ? `${fidelityNote} Controller sees assumed calibration only; ground truth scores error.`
    : "Runs are deterministic on the server; controller sees assumed calibration only.";

  return (
    <div className="flex min-h-11 items-center justify-between gap-x-2.5 gap-y-1 border-b border-line bg-surface px-3 py-1 max-md:flex-wrap">
      <div className="flex min-w-0 items-center gap-2.5">
        <span className="font-mono text-sm font-semibold tracking-tight whitespace-nowrap text-fg max-md:hidden">
          vision-guidance
        </span>
        <span className="hidden text-xs text-fg-muted 2xl:inline">{robot ? `${robot.name} · ` : ""}Visual Guidance Studio</span>
        <CellButton />
        {inStudio && <ScenarioButton />}
        {inStudio && activeCustomConfig && (
          <Tooltip
            content={`${customName ? `${customName}. ` : ""}The next run uses a configuration of its own, not the settings on the Setup tab`}
          >
            <span className="inline-flex max-w-56 min-w-0 xl:shrink-0">
              <Badge tone="warning" className="min-w-0">
                <span className="truncate">{customName ?? "Custom"}</span>
              </Badge>
            </span>
          </Tooltip>
        )}
        {inStudio && (
          <Tooltip content={fidelityTip}>
            <span className="inline-flex shrink-0 cursor-help whitespace-nowrap max-xl:hidden">
              <Badge tone="info">{fidelityLabel}</Badge>
            </span>
          </Tooltip>
        )}
        {inStudio && summary && (
          <span className="inline-flex shrink-0 whitespace-nowrap max-lg:hidden">
            {/* The scenario beside it is the chosen one, which may not be that of the run. */}
            <Badge tone={stale ? "neutral" : summary.success ? "normal" : "defect"}>
              {stale ? "Previous run" : "Gate"} {verdictText(summary)}
            </Badge>
          </span>
        )}
        {inStudio && summary && (summary.recovery_count ?? 0) > 0 && (
          <span className="inline-flex shrink-0 whitespace-nowrap max-lg:hidden">
            <Badge tone="info">recoveries: {summary.recovery_count}</Badge>
          </span>
        )}
      </div>

      <div className="ml-auto flex shrink-0 items-center gap-2">
        {inStudio && summary && (
          <span className="hidden font-mono text-[11px] text-fg-muted xl:inline">
            sim {summary.total_sim_time_s.toFixed(2)} s · computed in{" "}
            {summary.total_wall_time_ms.toFixed(0)} ms
          </span>
        )}
        {inStudio && <LiveButton />}
        {inStudio && <RunButton />}
        <ThemeToggle />
      </div>
      <ScenarioBrowser />
    </div>
  );
}
