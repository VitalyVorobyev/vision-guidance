import { Badge, Button, ThemeToggle } from "@vitavision/ui";
import { Play, RefreshCw } from "lucide-react";
import { useGuidanceStore } from "../store/useGuidanceStore";

export function Toolbar() {
  const runData = useGuidanceStore((s) => s.runData);
  const running = useGuidanceStore((s) => s.running);
  const runSimulation = useGuidanceStore((s) => s.runSimulation);
  const activeScenario = useGuidanceStore((s) => s.activeScenario);

  const fidelityLabel =
    runData?.log.fidelity === "synthetic_image"
      ? "Mode B · Synthetic Image"
      : runData?.log.fidelity === "analytical"
        ? "Mode A · Analytical"
        : (runData?.log.fidelity ?? "Ready");

  const summary = runData?.log.summary;

  return (
    <div className="flex h-11 items-center justify-between border-b border-line bg-surface px-3">
      <div className="flex items-center gap-2.5">
        <span className="font-mono text-sm font-semibold tracking-tight text-fg">
          vision-guidance
        </span>
        <span className="hidden text-xs text-fg-muted sm:inline">UR5e Visual Guidance Studio</span>
        <Badge tone="info">{fidelityLabel}</Badge>
        {summary && (
          <Badge tone={summary.success ? "normal" : "defect"}>
            {summary.success ? "PASS" : "FAIL"} · {activeScenario}
          </Badge>
        )}
        {summary && (summary.recovery_count ?? 0) > 0 && (
          <Badge tone="info">recoveries:{summary.recovery_count}</Badge>
        )}
      </div>

      <div className="flex items-center gap-2">
        {summary && (
          <span className="hidden font-mono text-[11px] text-fg-muted md:inline">
            sim {summary.total_sim_time_s.toFixed(2)}s · wall {summary.total_wall_time_ms.toFixed(1)}ms
          </span>
        )}
        <Button size="sm" onClick={() => void runSimulation()} disabled={running}>
          {running ? (
            <RefreshCw className="size-3.5 animate-spin" />
          ) : (
            <Play className="size-3.5" />
          )}
          Run Loop
        </Button>
        <ThemeToggle />
      </div>
    </div>
  );
}
