import { useMemo, useState } from "react";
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
import { isLaserRun } from "../lib/runModel";
import { ChoiceGroup, type ChoiceOption } from "./ChoiceGroup";
import { StalePill } from "./StalePill";
import { CameraInset } from "./CameraInset";
import {
  LAYER_COLOUR,
  overlayPoints,
  overlayPolylines,
  type OverlayVisibility,
} from "../lib/frameOverlay";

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

  // A zoom/pan belongs to the camera it was made on: the two images have different sizes.
  const [saved, setSaved] = useState<{ camera: string; view: StageView } | null>(null);
  const [cursor, setCursor] = useState<{ x: number; y: number } | null>(null);
  const [showPrior, setShowPrior] = useState(true);
  const [showRefined, setShowRefined] = useState(true);
  const [showOffset, setShowOffset] = useState(true);
  const [showUncertainty, setShowUncertainty] = useState(true);
  const [showStations, setShowStations] = useState(true);

  const pose = runData?.pose_reach;
  const laser = isLaserRun(runData);
  const seamLocked = frameData?.overlay.points.some((p) => p.valid) ?? false;

  const visible: OverlayVisibility = useMemo(
    () => ({
      prior: showPrior,
      refined: showRefined,
      offset: showOffset,
      uncertainty: showUncertainty,
      stations: showStations,
    }),
    [showPrior, showRefined, showOffset, showUncertainty, showStations],
  );
  const polylines: PolylineSetItem[] = useMemo(
    () => (frameData ? overlayPolylines(frameData, visible, pose) : []),
    [frameData, visible, pose],
  );
  const stationPoints: PointSetItem[] = useMemo(
    () =>
      frameData
        ? overlayPoints(frameData, visible).map((p) => ({
            id: p.id,
            x: p.x,
            y: p.y,
            kind: p.valid ? "circle" : "cross",
            color: p.valid ? LAYER_COLOUR.stations : "#ef4444",
          }))
        : [],
    [frameData, visible],
  );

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
              {laser && frameData.camera === "eih" ? (
                <Badge tone={seamLocked ? "normal" : "defect"}>
                  {seamLocked ? "Seam locked" : "Stripe lost"}
                </Badge>
              ) : (
                <Badge tone="normal">
                  {frameData.overlay.points.filter((p) => p.valid).length}/
                  {frameData.overlay.points.length} {pose ? "features" : "calipers"}
                </Badge>
              )}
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
            view={saved?.camera === frameData.camera ? saved.view : null}
            onView={(v) => setSaved({ camera: frameData.camera, view: v })}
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
                      swatch: LAYER_COLOUR.prior,
                      visible: showPrior,
                    },
                    {
                      id: "refined",
                      label: laser
                        ? "Laser stripe"
                        : pose
                          ? "Detected contour"
                          : "Subpixel Refined",
                      swatch: LAYER_COLOUR.refined,
                      visible: showRefined,
                    },
                    {
                      id: "offset",
                      label: pose ? "Goal features" : "Metric Offset",
                      swatch: LAYER_COLOUR.offset,
                      visible: showOffset,
                    },
                    {
                      id: "uncertainty",
                      label: "2σ Uncertainty",
                      swatch: LAYER_COLOUR.uncertainty,
                      visible: showUncertainty,
                    },
                    {
                      id: "stations",
                      label: laser
                        ? "Detected seam"
                        : pose
                          ? "Current features + error"
                          : "Calipers",
                      swatch: LAYER_COLOUR.stations,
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
        {runData && <CameraInset />}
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
