import { useMemo, useState } from "react";
import { CandidateLabels, SceneLabels } from "./CandidateLabels";
import {
  ImageLayer,
  ImageStage,
  PointSet,
  PolylineSet,
  StageLayersMenu,
  StageReadout,
  StageToolbar,
  StageToolbarDivider,
  circlePath,
  type MarkerShape,
  type PointSetItem,
  type PolylineSetItem,
  type StageView,
} from "@vitavision/stage2d";
import { Badge } from "@vitavision/ui";
import { Loader2 } from "lucide-react";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { useDelayedFlag } from "../lib/useDelayedFlag";
import { familyFlags, runFamily } from "../lib/runFamily";
import { ChoiceGroup, type ChoiceOption } from "./ChoiceGroup";
import { StalePill } from "./StalePill";
import { CameraInset } from "./CameraInset";
import {
  CANDIDATE_COLOUR,
  LAYER_COLOUR,
  PREDICTED_ROBOT_LABEL,
  frameScene,
  hasStereoPairForCamera,
  maskedSamples,
  overlayPoints,
  overlayPolylines,
  sceneMarks,
  stereoBaselineMm,
  type OverlayVisibility,
} from "../lib/frameOverlay";
import { isStaticCamera, trackerCamera } from "../lib/objectFollow";

const CAMERA_OPTIONS: ChoiceOption<"eih" | "ext">[] = [
  { value: "eih", label: "Eye-in-hand" },
  { value: "ext", label: "External" },
];
/** G8: the external camera is the static (eye-to-hand) camera that guides the tool. */
const STATIC_CAMERA_OPTIONS: ChoiceOption<"eih" | "ext">[] = [
  { value: "eih", label: "Wrist" },
  { value: "ext", label: "Static" },
];

const CAMERA_NAME = { eih: "eye-in-hand", ext: "external" } as const;

/**
 * G8's masked samples: hollow rings smaller than the built-in `hollow` (4 px), so a few hundred
 * of them along the hidden model edges stay a dotted trace rather than a chain.
 */
const MASK_MARKERS: Record<string, MarkerShape> = {
  masked: { paint: "line", size: 2.5, role: "model", path: (x, y, u) => circlePath(x, y, 2.5 * u) },
};

export function CameraStage2D() {
  const activeCamera = useGuidanceStore((s) => s.activeCamera);
  const setActiveCamera = useGuidanceStore((s) => s.setActiveCamera);
  const frameData = useGuidanceStore((s) => s.frameData);
  const stereoSplit = useGuidanceStore((s) => s.stereoSplit);
  const setStereoSplit = useGuidanceStore((s) => s.setStereoSplit);
  const stereoFrameData = useGuidanceStore((s) => s.stereoFrameData);
  const runData = useGuidanceStore((s) => s.runData);
  const loadingFrame = useGuidanceStore((s) => s.loadingFrame);
  const stepIndex = useGuidanceStore((s) => s.stepIndex);
  // Only surface "loading" if it lasts: short fetches during playback must not flash.
  const showBusy = useDelayedFlag(loadingFrame, 150);

  // A zoom/pan belongs to the camera and image size it was made on: the two cameras differ,
  // and so do scenarios (G7's wrist camera is 640 × 480, the others 320 × 240).
  const [saved, setSaved] = useState<{ camera: string; view: StageView } | null>(null);
  const [cursor, setCursor] = useState<{ x: number; y: number } | null>(null);
  const [showPrior, setShowPrior] = useState(true);
  const [showRefined, setShowRefined] = useState(true);
  const [showOffset, setShowOffset] = useState(true);
  const [showUncertainty, setShowUncertainty] = useState(true);
  const [showStations, setShowStations] = useState(true);
  const [showEpipolar, setShowEpipolar] = useState(true);
  const [showRobot, setShowRobot] = useState(true);

  const pose = runData?.pose_reach;
  const { laser, objectFollow: g7 } = familyFlags(runFamily(runData));
  // G8: the static camera's image is the tracker's; the robot hides the part in it.
  const staticCam = isStaticCamera(runData);
  // The image on screen is the object tracker's own (G7: wrist camera, G8: static camera).
  const onTracker = g7 && frameData?.camera === trackerCamera(runData);
  // G7: fitted model edges and their edge matches; the other layers are empty there.
  const seamLocked = frameData?.overlay.points.some((p) => p.valid) ?? false;
  const hasStereo = hasStereoPairForCamera(runData, activeCamera);
  const baselineMm = stereoBaselineMm(runData, activeCamera);
  const showingSplit = hasStereo && stereoSplit && stereoFrameData?.rig === activeCamera;

  const epipolarGuides = useMemo<PolylineSetItem[]>(() => {
    if (!showingSplit || !stereoFrameData || !showEpipolar) return [];
    const w = stereoFrameData.left.width;
    const h = stereoFrameData.left.height;
    return [0.25, 0.5, 0.75].map((frac, idx) => {
      const y = Math.round(h * frac);
      return {
        id: `epi_${idx}`,
        points: [0, y, w, y],
        stroke: "rgba(56, 189, 248, 0.35)",
        dash: [4, 4],
      };
    });
  }, [showingSplit, stereoFrameData, showEpipolar]);

  const visible: OverlayVisibility = useMemo(
    () => ({
      prior: showPrior,
      refined: showRefined,
      offset: showOffset,
      uncertainty: showUncertainty,
      stations: showStations,
      robot: showRobot,
    }),
    [showPrior, showRefined, showOffset, showUncertainty, showStations, showRobot],
  );
  // G7: the evidence of a detection that ran on the frame on screen (its candidates' outlines).
  const detect = onTracker && frameData ? runData?.log.steps[frameData.step_index]?.object_pose?.detect : null;
  // G7 cluttered scene: on the survey frame, the proposals (or the whole-frame search) it was given.
  const scene = g7 && frameData ? frameScene(runData, frameData) : undefined;
  const marks = useMemo(() => (scene && frameData && showPrior ? sceneMarks(scene, frameData) : []), [scene, frameData, showPrior]);
  const polylines: PolylineSetItem[] = useMemo(
    () =>
      frameData
        ? [
            // G8's predicted robot outline is dashed: a prediction, not an image edge.
            ...overlayPolylines(frameData, visible, pose, detect).map((l) =>
              l.id.startsWith(PREDICTED_ROBOT_LABEL) ? { ...l, dashed: true } : l,
            ),
            ...marks.map((m) => m.polyline),
          ]
        : [],
    [frameData, visible, pose, detect, marks],
  );
  const stationPoints: PointSetItem[] = useMemo(
    () =>
      frameData
        ? [
            // G8: samples masked behind the predicted robot, hollow so the matches stay readable.
            ...maskedSamples(frameData, visible).map((p) => ({ ...p, kind: "masked", color: LAYER_COLOUR.robot })),
            ...overlayPoints(frameData, visible).map((p) => ({
              id: p.id,
              x: p.x,
              y: p.y,
              kind: p.valid ? "circle" : "cross",
              color: p.valid ? LAYER_COLOUR.stations : "#ef4444",
            })),
          ]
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
          options={staticCam ? STATIC_CAMERA_OPTIONS : CAMERA_OPTIONS}
          onValueChange={setActiveCamera}
          columns={2}
          className="w-52 shrink-0"
        />
        {hasStereo && (
          <div className="flex shrink-0 items-center gap-1">
            <button
              type="button"
              aria-pressed={stereoSplit}
              onClick={() => setStereoSplit(!stereoSplit)}
              className={`rounded-control border px-1.5 py-0.5 font-mono text-[11px] transition-colors ${
                stereoSplit ? "border-signal bg-signal text-white" : "border-line text-fg-muted hover:text-fg"
              }`}
              title="Toggle side-by-side L | R stereo viewport"
            >
              L | R
            </button>
            {baselineMm != null && (
              <span className="hidden rounded-control border border-line bg-ground/60 px-1.5 py-0.5 font-mono text-[10px] text-fg-muted xl:inline">
                B={baselineMm.toFixed(0)}mm
              </span>
            )}
          </div>
        )}
        <div className="ml-auto flex min-w-0 items-center gap-1.5">
          {provenance && (
            <span title={provenance} className="hidden min-w-0 truncate 2xl:inline">
              <Badge tone="info">Prior: {provenance.split("·")[0]?.trim() ?? provenance}</Badge>
            </span>
          )}
          {/* G7/G8: the 3D view's Detect · Track · Follow (Guide) strip carries the tracker's state. */}
          {frameData && !onTracker && !(staticCam && frameData.camera === "eih") && (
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

      <div className="relative min-h-0 flex-1 overflow-hidden bg-ground" data-testid="camera-stage">
        {showingSplit && stereoFrameData ? (
          <div className="grid h-full w-full grid-cols-2 gap-px bg-line">
            {(
              [
                {
                  eye: "left" as const,
                  tag: "L",
                  accent: "text-sky-400 border-sky-400/40 bg-sky-400/10",
                  frame: stereoFrameData.left,
                  withFeatures: true,
                },
                {
                  eye: "right" as const,
                  tag: "R",
                  accent: "text-purple-400 border-purple-400/40 bg-purple-400/10",
                  frame: stereoFrameData.right,
                  withFeatures: false,
                },
              ] as const
            ).map(({ eye, tag, accent, frame, withFeatures }) => (
              <div key={eye} className="relative h-full min-w-0 bg-ground">
                <ImageStage
                  key={`${frame.camera}_${stereoSplit}`}
                  image={{ width: frame.width, height: frame.height }}
                  view={saved?.camera === `${activeCamera}:${frame.width}x${frame.height}` ? saved.view : null}
                  onView={(v) => setSaved({ camera: `${activeCamera}:${frame.width}x${frame.height}`, view: v })}
                  onHover={setCursor}
                  initialView="fit"
                  toolbar={
                    withFeatures ? (
                      <StageToolbar>
                        <StageToolbarDivider />
                        <StageLayersMenu
                          layers={[
                            {
                              id: "epipolar",
                              label: "Epipolar rows",
                              swatch: "#38bdf8",
                              visible: showEpipolar,
                            },
                            {
                              id: "prior",
                              label: pose ? "Registered part model" : "Coarse Prior",
                              swatch: LAYER_COLOUR.prior,
                              visible: showPrior,
                            },
                            {
                              id: "refined",
                              label: laser ? "Laser stripe" : pose ? "Detected contour" : "Subpixel Refined",
                              swatch: LAYER_COLOUR.refined,
                              visible: showRefined,
                            },
                            {
                              id: "stations",
                              label: laser ? "Detected seam" : pose ? "Current features + error" : "Calipers",
                              swatch: LAYER_COLOUR.stations,
                              visible: showStations,
                            },
                          ]}
                          onVisibleChange={(id, vis) => {
                            if (id === "epipolar") setShowEpipolar(vis);
                            if (id === "prior") setShowPrior(vis);
                            if (id === "refined") setShowRefined(vis);
                            if (id === "stations") setShowStations(vis);
                          }}
                        />
                      </StageToolbar>
                    ) : undefined
                  }
                  readout={
                    <StageReadout
                      cursor={cursor}
                      extra={`${tag} · ${frame.width}×${frame.height}`}
                    />
                  }
                  className="h-full w-full"
                >
                  <ImageLayer
                    src={`data:image/png;base64,${frame.png_base64}`}
                    alt={`${frame.camera} camera frame`}
                  />
                  {withFeatures ? (
                    <>
                      {(polylines.length > 0 || epipolarGuides.length > 0) && (
                        <PolylineSet items={[...epipolarGuides, ...polylines]} />
                      )}
                      {stationPoints.length > 0 && <PointSet items={stationPoints} markers={MASK_MARKERS} />}
                    </>
                  ) : (
                    epipolarGuides.length > 0 && <PolylineSet items={epipolarGuides} />
                  )}
                </ImageStage>
                <span
                  className={`pointer-events-none absolute top-2 left-2 rounded-control border px-1.5 py-0.5 font-mono text-[10px] font-semibold ${accent}`}
                >
                  {tag}
                </span>
              </div>
            ))}
          </div>
        ) : frameData ? (
          <ImageStage
            key={`${frameData.camera}:${frameData.width}x${frameData.height}`}
            image={{ width: frameData.width, height: frameData.height }}
            view={saved?.camera === `${frameData.camera}:${frameData.width}x${frameData.height}` ? saved.view : null}
            onView={(v) => setSaved({ camera: `${frameData.camera}:${frameData.width}x${frameData.height}`, view: v })}
            onHover={setCursor}
            initialView="fit"
            toolbar={
              <StageToolbar>
                <StageToolbarDivider />
                <StageLayersMenu
                  layers={
                    g7
                      ? [
                          {
                            id: "prior",
                            label: runData?.object_follow?.scene
                              ? "Survey proposals · detection candidates"
                              : "Detection candidates (on detection frames)",
                            swatch: CANDIDATE_COLOUR,
                            visible: showPrior,
                          },
                          {
                            id: "refined",
                            label: "Fitted model edges (estimated pose)",
                            swatch: LAYER_COLOUR.refined,
                            visible: showRefined,
                          },
                          {
                            id: "stations",
                            label: "Edge matches (green inlier · red outlier)",
                            swatch: LAYER_COLOUR.stations,
                            visible: showStations,
                          },
                          ...(staticCam
                            ? [
                                {
                                  id: "robot",
                                  label: "Predicted robot (dashed) · masked samples (hollow)",
                                  swatch: LAYER_COLOUR.robot,
                                  visible: showRobot,
                                },
                              ]
                            : []),
                        ]
                      : [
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
                    if (id === "robot") setShowRobot(vis);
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
            {stationPoints.length > 0 && <PointSet items={stationPoints} markers={MASK_MARKERS} />}
            {detect && showPrior && <CandidateLabels frame={frameData} detect={detect} />}
            {marks.length > 0 && <SceneLabels marks={marks} />}
          </ImageStage>
        ) : (
          <div className="grid h-full place-items-center text-xs text-fg-muted">
            {!runData
              ? "Waiting for a simulation run…"
              : runData.no_scene !== undefined
                ? "No camera images: only the log of this run is shown."
                : `Loading ${CAMERA_NAME[activeCamera]} camera frame…`}
          </div>
        )}
        {runData && runData.no_scene === undefined && <CameraInset />}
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
            {sourceText && (
              <span className="min-w-0 truncate">
                {sourceText}
                {onTracker &&
                  (staticCam
                    ? " · static camera, rendered from the CAD mesh with the arm and its plate (tier B), not a real camera"
                    : " · rendered from the CAD mesh (tier B), not a real camera")}
              </span>
            )}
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
