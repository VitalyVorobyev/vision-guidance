import { useEffect, useMemo, useState } from "react";
import {
  ImageLayer,
  ImageStage,
  PointSet,
  PolylineSet,
  StageLayersMenu,
  StageReadout,
  StageToolbar,
  StageToolbarDivider,
  type PointSetItem,
  type PolylineSetItem,
  type StageView,
} from "@vitavision/stage2d";
import { Badge } from "@vitavision/ui";
import { Loader2 } from "lucide-react";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { useDelayedFlag } from "../lib/useDelayedFlag";
import { ChoiceGroup, type ChoiceOption } from "./ChoiceGroup";
import { StalePill } from "./StalePill";

const CAMERA_OPTIONS: ChoiceOption<"eih" | "ext">[] = [
  { value: "eih", label: "Eye-in-hand" },
  { value: "ext", label: "External" },
];

const CAMERA_NAME = { eih: "eye-in-hand", ext: "external" } as const;

export function CameraStage2D() {
  const activeCamera = useGuidanceStore((s) => s.activeCamera);
  const setActiveCamera = useGuidanceStore((s) => s.setActiveCamera);
  const frameData = useGuidanceStore((s) => s.frameData);
  const runData = useGuidanceStore((s) => s.runData);
  const loadingFrame = useGuidanceStore((s) => s.loadingFrame);
  const stepIndex = useGuidanceStore((s) => s.stepIndex);
  // Only surface "loading" if it lasts: short fetches during playback must not flash.
  const showBusy = useDelayedFlag(loadingFrame, 150);

  const [view, setView] = useState<StageView | null>(null);
  const [cursor, setCursor] = useState<{ x: number; y: number } | null>(null);
  const [showPrior, setShowPrior] = useState(true);
  const [showRefined, setShowRefined] = useState(true);
  const [showOffset, setShowOffset] = useState(true);
  const [showUncertainty, setShowUncertainty] = useState(true);
  const [showStations, setShowStations] = useState(true);

  // The two cameras have different sizes; a zoom/pan from one is meaningless on the other.
  useEffect(() => setView(null), [activeCamera]);

  const pose = runData?.pose_reach;

  const polylines: PolylineSetItem[] = useMemo(() => {
    if (!frameData) return [];
    const items: PolylineSetItem[] = [];
    for (const pl of frameData.overlay.polylines) {
      const isPrior =
        pl.label === "semantic_prior" ||
        pl.label === "prior_arc" ||
        pl.label === "raw_mask" ||
        pl.label === "registered_model";
      const isOffset =
        pl.label === "offset_contour" || pl.label === "target" || pl.label === "goal_features";
      const isUncertainty = pl.label === "uncertainty_2sigma";
      const isRefined = !isPrior && !isOffset && !isUncertainty;

      if (isPrior && !showPrior) continue;
      if (isOffset && !showOffset) continue;
      if (isUncertainty && !showUncertainty) continue;
      if (isRefined && !showRefined) continue;

      const flat: number[] = [];
      for (const [u, v] of pl.points) {
        flat.push(u, v);
      }
      if (pl.closed && pl.points.length > 0) {
        flat.push(pl.points[0]![0], pl.points[0]![1]);
      }
      const stroke = isPrior
        ? "#f59e0b"
        : isOffset
          ? "#10b981"
          : isUncertainty
            ? "#f43f5e"
            : "#22d3ee";
      items.push({
        id: pl.label,
        points: flat,
        stroke,
        ...(isPrior ? { dash: [5, 4] } : {}),
      });
    }
    // Image-space error: a short line from each current feature to where it should be.
    if (pose && showStations) {
      const pts = frameData.overlay.points;
      if (pts.length === pose.goal_pixels.length) {
        pts.forEach((pt, i) => {
          const g = pose.goal_pixels[i]!;
          items.push({ id: `err_${i}`, points: [pt.u, pt.v, g[0], g[1]], stroke: "#ef4444" });
        });
      }
    }
    return items;
  }, [frameData, showPrior, showRefined, showOffset, showUncertainty, showStations, pose]);

  const stationPoints: PointSetItem[] = useMemo(() => {
    if (!frameData || !showStations) return [];
    return frameData.overlay.points.map((pt, idx) => ({
      id: `st_${idx}`,
      x: pt.u,
      y: pt.v,
      kind: pt.valid ? "circle" : "cross",
      color: pt.valid ? "#84cc16" : "#ef4444",
    }));
  }, [frameData, showStations]);

  const provenance = runData?.log.summary.prior_provenance;

  const frameStep = frameData ? frameData.step_index : null;
  const frameTime =
    frameData?.sim_time_s ??
    (frameStep != null ? runData?.log.steps[frameStep]?.sim_time_s : undefined);
  const sourceText =
    frameData?.source === "tracker_input"
      ? "the exact image the tracker used"
      : frameData?.source === "re_render"
        ? "re-rendered for display from the recorded scene"
        : null;

  return (
    <div className="flex h-full flex-col overflow-hidden bg-surface">
      {/* Fixed height, never wraps: nothing in here may change the row's size. */}
      <div className="flex h-9 shrink-0 items-center gap-2 overflow-hidden border-b border-line px-2.5">
        <ChoiceGroup
          ariaLabel="Camera view"
          value={activeCamera}
          options={CAMERA_OPTIONS}
          onValueChange={setActiveCamera}
          columns={2}
          className="w-52 shrink-0"
        />
        <div className="ml-auto flex min-w-0 items-center gap-1.5">
          {provenance && (
            <span title={provenance} className="hidden min-w-0 truncate 2xl:inline">
              <Badge tone="info">Prior: {provenance.split("·")[0]?.trim() ?? provenance}</Badge>
            </span>
          )}
          {frameData && (
            <span className="shrink-0">
              <Badge tone="normal">
                {frameData.overlay.points.filter((p) => p.valid).length}/
                {frameData.overlay.points.length} {pose ? "features" : "calipers"}
              </Badge>
            </span>
          )}
          {/* Reserved slot: always 16 px wide, the spinner only fades in. */}
          <span className="grid size-4 shrink-0 place-items-center" aria-live="polite">
            <Loader2
              className={`size-3.5 animate-spin text-fg-muted transition-opacity ${showBusy ? "opacity-100" : "opacity-0"}`}
              aria-label={showBusy ? "Loading frame" : undefined}
              aria-hidden={!showBusy}
            />
          </span>
        </div>
      </div>

      <div className="relative min-h-0 flex-1 overflow-hidden bg-ground">
        {frameData ? (
          <ImageStage
            key={frameData.camera}
            image={{ width: frameData.width, height: frameData.height }}
            view={view}
            onView={setView}
            onHover={setCursor}
            initialView="fit"
            toolbar={
              <StageToolbar>
                <StageToolbarDivider />
                <StageLayersMenu
                  layers={[
                    {
                      id: "prior",
                      label: pose ? "Registered part model" : "Coarse Prior",
                      swatch: "#f59e0b",
                      visible: showPrior,
                    },
                    {
                      id: "refined",
                      label: pose ? "Detected contour" : "Subpixel Refined",
                      swatch: "#22d3ee",
                      visible: showRefined,
                    },
                    {
                      id: "offset",
                      label: pose ? "Goal features" : "Metric Offset",
                      swatch: "#10b981",
                      visible: showOffset,
                    },
                    {
                      id: "uncertainty",
                      label: "2σ Uncertainty",
                      swatch: "#f43f5e",
                      visible: showUncertainty,
                    },
                    {
                      id: "stations",
                      label: pose ? "Current features + error" : "Calipers",
                      swatch: "#84cc16",
                      visible: showStations,
                    },
                  ]}
                  onVisibleChange={(id, vis) => {
                    if (id === "prior") setShowPrior(vis);
                    if (id === "refined") setShowRefined(vis);
                    if (id === "offset") setShowOffset(vis);
                    if (id === "uncertainty") setShowUncertainty(vis);
                    if (id === "stations") setShowStations(vis);
                  }}
                />
              </StageToolbar>
            }
            readout={
              <StageReadout
                cursor={cursor}
                extra={`${frameData.camera.toUpperCase()} · ${frameData.width}×${frameData.height}`}
              />
            }
            className="h-full w-full"
          >
            <ImageLayer
              src={`data:image/png;base64,${frameData.png_base64}`}
              alt={`${frameData.camera} camera frame`}
            />
            {polylines.length > 0 && <PolylineSet items={polylines} />}
            {stationPoints.length > 0 && <PointSet items={stationPoints} />}
          </ImageStage>
        ) : (
          <div className="grid h-full place-items-center text-xs text-fg-muted">
            {runData
              ? `Loading ${CAMERA_NAME[activeCamera]} camera frame…`
              : "Waiting for a simulation run…"}
          </div>
        )}
        <StalePill />
      </div>

      {/* Fixed-height footer describing the image actually on screen (not the playhead). */}
      <div className="flex h-7 shrink-0 items-center gap-2 overflow-hidden border-t border-line px-2.5 text-[11px] whitespace-nowrap text-fg-muted">
        {frameData && frameStep != null ? (
          <>
            <span className="font-mono text-fg">
              step {frameStep}
              {frameTime != null && ` · t ${frameTime.toFixed(2)} s`}
            </span>
            {sourceText && <span className="min-w-0 truncate">{sourceText}</span>}
            {frameStep !== stepIndex && (
              <span className="ml-auto shrink-0 font-mono">playhead at step {stepIndex}</span>
            )}
          </>
        ) : (
          <span>No frame yet</span>
        )}
      </div>
    </div>
  );
}
