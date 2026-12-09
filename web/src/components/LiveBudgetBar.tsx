import { Tooltip } from "@vitavision/ui";
import { budgetBar, formatRtf, type LiveStatus } from "../lib/liveRun";
import { STAGE_LABEL } from "../lib/stageTiming";
import { useGuidanceStore } from "../store/useGuidanceStore";

const STATUS_LABEL: Record<LiveStatus, string> = {
  connecting: "Connecting",
  running: "Live",
  done: "Done",
  stopped: "Stopped",
  failed: "Failed",
};

const fmt = (ms: number | null | undefined): string => (ms == null ? "n/a" : `${ms.toFixed(ms < 10 ? 1 : 0)} ms`);

/**
 * One row under the toolbar while a live run streams (and after it): does the pipeline keep up
 * with the camera? The bar is the latest frame's perception + control time against the camera
 * period; the simulator's render is muted after it because a deployed pipeline does not pay it.
 * Measured on the host that runs the server, not on target hardware.
 */
export function LiveBudgetBar() {
  const live = useGuidanceStore((s) => s.live);
  const stop = useGuidanceStore((s) => s.stopLive);
  if (!live) return null;

  const bar = budgetBar(live.last, live.cameraPeriodMs);
  const running = live.status === "running" || live.status === "connecting";
  const keepingUp = live.rtf >= 0.98;
  const worst = live.worst;
  const dot =
    live.status === "failed" ? "bg-rose-500" : running ? "bg-emerald-400 animate-pulse" : "bg-fg-muted";

  return (
    <div
      data-testid="live-budget"
      className="flex h-8 items-center gap-4 overflow-hidden whitespace-nowrap border-b border-line bg-surface px-3 font-mono text-[11px] text-fg-muted"
    >
      <span className="flex items-center gap-1.5 text-fg">
        <span className={`size-2 rounded-full ${dot}`} />
        {STATUS_LABEL[live.status]}
        <span className="text-fg-muted">
          {live.steps}
          {live.nSteps > 0 ? ` / ${live.nSteps}` : ""}
        </span>
      </span>

      <Tooltip
        content={`Perception + control of the latest camera frame against the ${live.cameraPeriodMs.toFixed(1)} ms camera period (the tick). The muted segment is the simulated camera render (${fmt(live.last?.renderMs ?? live.last?.captureMs)}), which a deployed pipeline does not pay.`}
      >
        <span className="flex items-center gap-2">
          <span
            data-testid="live-budget-bar"
            className="relative block h-2.5 w-40 shrink-0 overflow-hidden rounded-sm bg-ground"
          >
            <span
              className={`absolute inset-y-0 left-0 ${bar.over ? "bg-amber-500" : "bg-signal"}`}
              style={{ width: `${bar.pipelinePct}%` }}
            />
            <span
              className="absolute inset-y-0 bg-fg/20"
              style={{ left: `${bar.pipelinePct}%`, width: `${bar.simulatorPct}%` }}
            />
            <span className="absolute inset-y-0 w-px bg-fg" style={{ left: `${bar.periodPct}%` }} />
          </span>
          <span className={bar.over ? "text-amber-400" : "text-fg"}>
            {live.last?.pipelineMs != null ? fmt(live.last.pipelineMs) : "n/a"} / {live.cameraPeriodMs.toFixed(1)} ms
          </span>
        </span>
      </Tooltip>

      <Tooltip content="Simulated seconds per wall second so far. A pipeline that keeps up is paced to 1.00×; below 1 the host computed slower than the camera runs. The simulator's render counts here, the deployed pipeline's budget is the bar.">
        <span className={keepingUp ? "text-fg" : "text-amber-400"}>RTF {formatRtf(live.rtf)}</span>
      </Tooltip>

      <Tooltip
        content={`Camera frames whose perception + control took longer than the ${live.cameraPeriodMs.toFixed(1)} ms camera period, of ${live.perceptionSteps} frames processed.`}
      >
        <span className={live.overBudget > 0 ? "text-amber-400" : "text-fg"}>
          over budget {live.overBudget}
        </span>
      </Tooltip>

      <Tooltip content="The slowest perception + control step so far. Cold-start detection and scene understanding run once, on the first frame, and show up here as a stall of roughly 70-150 ms.">
        <span>
          worst{" "}
          {worst ? (
            <span className="text-fg">
              {fmt(worst.ms)} · {STAGE_LABEL[worst.stage].split(" ")[0]} @ {worst.simTimeS.toFixed(2)} s
            </span>
          ) : (
            "n/a"
          )}
        </span>
      </Tooltip>

      {live.error && <span className="truncate text-rose-400">{live.error}</span>}

      <span className="ml-auto flex items-center gap-3">
        <Tooltip content="Wall times are measured on the machine running the server (this host), not on target hardware, and not hardware-in-the-loop. PNG encoding of the streamed images runs on its own thread and is reported apart.">
          <span className="hidden cursor-help xl:inline">measured on this host · not HIL · PNG {live.encodeTotalMs.toFixed(0)} ms</span>
        </Tooltip>
        {running && (
          <button
            type="button"
            onClick={stop}
            className="rounded-control border border-line px-2 py-0.5 text-fg hover:bg-ground"
          >
            Stop
          </button>
        )}
      </span>
    </div>
  );
}
