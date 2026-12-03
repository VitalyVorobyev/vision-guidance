import { useEffect } from "react";
import { Badge, Button } from "@vitavision/ui";
import { ChevronLeft, ChevronRight, Pause, Play, RotateCcw } from "lucide-react";
import { useGuidanceStore } from "../store/useGuidanceStore";
import type { ControllerStatus, ObservationStatus } from "../types/api";
import { ChoiceGroup, type ChoiceOption } from "./ChoiceGroup";

const SPEED_OPTIONS: ChoiceOption<"0.25" | "1" | "2">[] = [
  { value: "0.25", label: "0.25×" },
  { value: "1", label: "1×" },
  { value: "2", label: "2×" },
];

function ctrlTone(status: ControllerStatus): "normal" | "info" | "warning" | "defect" {
  if (status === "converged" || status === "tracking") return "normal";
  if (status === "hold" || status === "limit_saturated" || status === "singularity_guard")
    return "warning";
  return "defect";
}

function obsTone(status: ObservationStatus): "normal" | "info" | "warning" | "defect" {
  if (status === "valid") return "normal";
  if (status === "delayed") return "info";
  if (status === "stale" || status === "ambiguous") return "warning";
  return "defect";
}

export function PlaybackBar() {
  const runData = useGuidanceStore((s) => s.runData);
  const stepIndex = useGuidanceStore((s) => s.stepIndex);
  const setStepIndex = useGuidanceStore((s) => s.setStepIndex);
  const playing = useGuidanceStore((s) => s.playing);
  const setPlaying = useGuidanceStore((s) => s.setPlaying);
  const playbackSpeed = useGuidanceStore((s) => s.playbackSpeed);
  const setPlaybackSpeed = useGuidanceStore((s) => s.setPlaybackSpeed);

  const steps = runData?.log.steps ?? [];
  const total = steps.length;
  const current = steps[stepIndex];

  useEffect(() => {
    if (!playing || total === 0) return;
    const stepStride = playbackSpeed === 2 ? 4 : playbackSpeed === 1 ? 2 : 1;
    const intervalMs = playbackSpeed === 0.25 ? 80 : 40;
    const timer = window.setInterval(() => {
      const idx = useGuidanceStore.getState().stepIndex;
      if (idx + stepStride >= total) {
        setPlaying(false);
        setStepIndex(total - 1);
      } else {
        setStepIndex(idx + stepStride);
      }
    }, intervalMs);
    return () => window.clearInterval(timer);
  }, [playing, total, playbackSpeed, setPlaying, setStepIndex]);

  if (!current) {
    return (
      <div className="flex h-12 shrink-0 items-center justify-center border-t border-line bg-surface px-3 text-xs text-fg-muted">
        Waiting for simulation run…
      </div>
    );
  }

  return (
    <div className="flex h-12 shrink-0 items-center gap-3 border-t border-line bg-surface px-3">
      <div className="flex items-center gap-1">
        <Button
          size="sm"
          variant="secondary"
          onClick={() => {
            setPlaying(false);
            setStepIndex(0);
          }}
          aria-label="Reset playback"
        >
          <RotateCcw className="size-3.5" />
        </Button>
        <Button
          size="sm"
          variant="secondary"
          onClick={() => setStepIndex(stepIndex - 1)}
          disabled={stepIndex <= 0}
          aria-label="Previous step"
        >
          <ChevronLeft className="size-3.5" />
        </Button>
        <Button
          size="sm"
          onClick={() => setPlaying(!playing)}
          aria-label={playing ? "Pause" : "Play"}
        >
          {playing ? <Pause className="size-3.5" /> : <Play className="size-3.5" />}
        </Button>
        <Button
          size="sm"
          variant="secondary"
          onClick={() => setStepIndex(stepIndex + 1)}
          disabled={stepIndex >= total - 1}
          aria-label="Next step"
        >
          <ChevronRight className="size-3.5" />
        </Button>
      </div>

      <ChoiceGroup
        ariaLabel="Playback speed"
        value={String(playbackSpeed) as "0.25" | "1" | "2"}
        options={SPEED_OPTIONS}
        onValueChange={(v) => setPlaybackSpeed(Number(v) as 0.25 | 1 | 2)}
      />

      <input
        type="range"
        min={0}
        max={Math.max(0, total - 1)}
        value={stepIndex}
        onChange={(e) => {
          setPlaying(false);
          setStepIndex(Number(e.target.value));
        }}
        aria-label="Timeline step"
        className="h-1.5 min-w-28 flex-1 cursor-pointer accent-[var(--color-signal)]"
      />

      <div className="flex shrink-0 items-center gap-2 font-mono text-[11px] text-fg-muted">
        <span>
          t={current.sim_time_s.toFixed(2)}s ({stepIndex}/{Math.max(0, total - 1)})
        </span>
        <Badge tone={obsTone(current.observation.status)}>
          obs:{current.observation.status}
        </Badge>
        <Badge tone={ctrlTone(current.command.status)}>
          ctrl:{current.command.status}
        </Badge>
      </div>
    </div>
  );
}
