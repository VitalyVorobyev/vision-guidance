import { type RefObject, useEffect, useMemo, useRef } from "react";
import { useThree } from "@react-three/fiber";
import { Line } from "@react-three/drei";
import {
  AtFrame,
  CameraFrustum,
  FrameAxes,
  FrameTree,
  SceneColorsProvider,
} from "@vitavision/three-react";
import { CAMERA_FRAME, OBJECT_FRAME, TCP_FRAME, bakeRunFrames, fallbackHint, robotDrawing } from "../lib/robotScene";
import { cellKey } from "../lib/cells";
import { useCellStore, useMeshHealth, useRobotInfo } from "../store/useCellStore";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { useViewStore } from "../store/useViewStore";
import { familyFlags, runConfig, runFamily } from "../lib/runFamily";
import { isStaticCamera, objectTravelCentre } from "../lib/objectFollow";
import { applyIso } from "../lib/g7Story";
import {
  CELL_CANVAS_PROPS,
  CellEnvironment,
  StereoRigVisual,
  SurfaceWorkpiece,
  WristCameraBody,
  Workpiece,
} from "./cell/CellScene";
import type { ControllerStatus, RunResponse } from "../types/api";
import { StalePill } from "./StalePill";
import { PrimitiveArm, RobotMeshes } from "./RobotArm";
import { LegendRow, PLAYHEAD } from "./SceneParts";
import { StepMarkers, TARGET_POINT_COLOR, TRAVELLED_COLOR } from "./StepMarkers";
import { G7LegendRows, G7SceneLayer } from "./G7SceneLayer";
import { G7StatusStrip } from "./G7StatusStrip";
import { Scene3D } from "./Scene3D";
import { DEMO } from "../lib/demo";

const TARGET_COLOR = "#38bdf8"; // target / planned path
/** Paths float this far above the work plane (the part's top face). */
const PATH_LIFT_M = 0.0005;
const START_COLOR = "#f43f5e"; // G1 start pose

function statusHex(status: ControllerStatus): string {
  if (status === "stopped") return "#f43f5e";
  if (status === "hold") return "#f59e0b";
  if (status === "searching") return "#38bdf8";
  if (status === "approaching") return "#6366f1";
  if (status === "limit_saturated" || status === "singularity_guard") return "#fb923c";
  return "#10b981";
}

/** Value with its sign, or a dash for an error that was not measured. */
function signed(mm: number | null | undefined): string {
  return mm == null ? "—" : `${mm >= 0 ? "+" : "−"}${Math.abs(mm).toFixed(2)}`;
}

/** Controller status and error of the current step (DOM only). */
function StepStatus({ run }: { run: RunResponse }) {
  const stepIndex = useGuidanceStore((s) => s.stepIndex);
  const step = run.log.steps[stepIndex];
  if (!step) return null;
  const family = familyFlags(runFamily(run));
  return (
    <div className="mt-0.5 flex items-center gap-1.5 border-t border-line/60 pt-1 font-mono">
      <span
        className="inline-block size-2 shrink-0 rounded-full"
        style={{ backgroundColor: statusHex(step.command.status) }}
      />
      {family.cameraPath ? (
        <span>
          to goal {step.error.pose_pos_mm?.toFixed(2) ?? "—"} mm · {step.error.pose_rot_deg?.toFixed(2) ?? "—"}° ·{" "}
          {step.command.status}
        </span>
      ) : family.laser ? (
        <span>
          ct {signed(step.error.cross_track_mm)} mm · standoff {signed(step.error.standoff_mm)} mm
          {step.normal_err_deg != null && <> · normal {step.normal_err_deg.toFixed(2)}°</>} ·{" "}
          {step.command.status}
        </span>
      ) : (
        <span>
          error {signed(step.error.cross_track_mm)} mm
          {step.error.yaw_deg != null && (
            <>
              {" "}
              · yaw {step.error.yaw_deg >= 0 ? "+" : "−"}
              {Math.abs(step.error.yaw_deg).toFixed(1)}°
            </>
          )}{" "}
          · {step.command.status}
        </span>
      )}
    </div>
  );
}

/**
 * Presentation mode: puts the camera at `eye` turned by the view store's `presentAzimuthDeg`
 * about the world Z axis through `target`. The orbit controls keep a position set from outside
 * while there is no input, so a capture script can orbit smoothly and repeatably.
 */
function PresentOrbit({ eye, target }: { eye: readonly number[]; target: readonly number[] }) {
  const azimuth = useViewStore((s) => s.presentAzimuthDeg);
  const camera = useThree((s) => s.camera);
  const invalidate = useThree((s) => s.invalidate);
  useEffect(() => {
    const a = (azimuth * Math.PI) / 180;
    const dx = eye[0]! - target[0]!;
    const dy = eye[1]! - target[1]!;
    camera.position.set(
      target[0]! + dx * Math.cos(a) - dy * Math.sin(a),
      target[1]! + dx * Math.sin(a) + dy * Math.cos(a),
      eye[2]!,
    );
    camera.lookAt(target[0]!, target[1]!, target[2]!);
    invalidate();
  }, [azimuth, eye, target, camera, invalidate]);
  return null;
}

/** `bare`: the scene alone (no header, legend, hints or guides), for presentation and media. */
export function Viewport3D({ bare = false }: { bare?: boolean } = {}) {
  const run = useGuidanceStore((s) => s.runData);
  if (run && run.no_scene !== undefined) {
    return (
      <div className="grid h-full w-full place-items-center overflow-y-auto bg-ground p-6" role="status">
        <div className="max-w-md text-xs text-fg">
          <p className="mb-1 font-semibold">Only the log of this run is shown</p>
          <p className="break-words text-fg-muted">{run.no_scene}</p>
        </div>
      </div>
    );
  }
  return <RunScene bare={bare} runData={run} />;
}

function RunScene({ bare, runData }: { bare: boolean; runData: RunResponse | null }) {
  const robotInfo = useRobotInfo(runData?.cell?.id);
  const meshHealth = useMeshHealth(robotInfo);
  const forceMeshes = useCellStore((s) => s.forceMeshes);
  const activeCamera = useGuidanceStore((s) => s.activeCamera);
  const setActiveCamera = useGuidanceStore((s) => s.setActiveCamera);
  const showGuides = useViewStore((s) => s.showGuides);
  const setShowGuides = useViewStore((s) => s.setShowGuides);
  const viewpoint = useViewStore((s) => s.viewpoint);
  const setViewpoint = useViewStore((s) => s.setViewpoint);
  const tagPortal = useRef<HTMLDivElement>(null);

  // Every pose over the run, from the Rust runner; a new run builds a new frame tree.
  const baked = useMemo(() => (runData ? bakeRunFrames(runData) : null), [runData]);
  const drawing = robotDrawing(robotInfo, baked, meshHealth);
  const hint = fallbackHint(drawing, robotInfo, meshHealth);

  const cell = runData?.cell;
  const workpiece = runData?.workpiece;
  // Without a solid part (older server), the part's true outline in its own frame.
  const contourLocal = useMemo<[number, number, number][]>(() => {
    if (!runData || workpiece || runData.true_contour_obj_mm.length === 0) return [];
    const pts = runData.true_contour_obj_mm.map(
      (p) => [p[0] / 1000, p[1] / 1000, 0.002] as [number, number, number],
    );
    pts.push(pts[0]!);
    return pts;
  }, [runData, workpiece]);
  // The path perception planned (world, on the work plane), just above the part.
  const plannedPath = useMemo<[number, number, number][]>(
    () =>
      (runData?.log.planned_path_world_m ?? []).map(
        (p) => [p[0], p[1], p[2] + PATH_LIFT_M] as [number, number, number],
      ),
    [runData],
  );
  const plannedClosed = runData != null && runConfig(runData).external_prior_mode?.mode !== "straight_line";

  const pose = runData?.pose_reach;
  const asset = runData?.object_asset;
  // Pose reach and object following are about the camera's pose, so their travelled path is
  // the camera's; contour following travels with the tool.
  const { laser, cameraPath: wristPath } = familyFlags(runFamily(runData));
  // G8: a static camera guides the tool, so the path that matters is the tool's again.
  const staticGuide = runData?.object_follow?.static_guide;
  const cameraPath = wristPath && !isStaticCamera(runData);
  const tcpPath = useMemo<[number, number, number][]>(
    () =>
      runData?.log.steps.map((s) =>
        cameraPath ? s.true_world_se3_cam.translation : s.true_world_se3_tcp.translation,
      ) ?? [],
    [runData, cameraPath],
  );
  // G7: the part and the wrist camera are the subject: frame the object's travel and the
  // camera above it, close, rather than the whole cell. Presentation shows every run that close.
  const objectFocus = useMemo(() => {
    if (!runData) return null;
    if (!runData.object_asset) {
      const tool = runData.log.steps[0]?.true_world_se3_tcp.translation;
      return bare && tool ? ([tool[0], tool[1], runData.table_centre_world_m[2] + 0.13] as [number, number, number]) : null;
    }
    const c = objectTravelCentre(runData.log.steps);
    // Halfway up to the camera, which follows about 0.3 m above the part.
    return c ? ([c[0], c[1], c[2] + 0.13] as [number, number, number]) : null;
  }, [runData, bare]);
  const startPose = runData?.log.steps[0]?.true_world_se3_cam;

  const { hasLaser, hasNormal } = useMemo(
    () => ({
      hasLaser: runData?.log.steps.some((s) => (s.profile_3d_world_m?.length ?? 0) >= 2) ?? false,
      hasNormal: runData?.log.steps.some((s) => s.estimated_normal_world != null) ?? false,
    }),
    [runData],
  );

  if (!runData || !baked || runData.log.steps.length === 0) {
    return (
      <div className="grid h-full w-full place-items-center bg-ground text-xs text-fg-muted">
        Waiting for the first run…
      </div>
    );
  }

  const tc = runData.table_centre_world_m;
  const tableHeight = Math.max(0.024, tc[2]);
  const ext = runData.external_camera_pose;
  // "View from the external camera": the orbit eye at the camera, looking at the table point
  // under it (a hair off-axis so the +Z-up orbit is not degenerate); its vertical FOV.
  const extView = viewpoint === "external" && cell != null;
  // G8: the static camera looks obliquely at its aim point; its own vertical FOV.
  const extFovDeg =
    2 * Math.atan(staticGuide ? staticGuide.resolution[1] / 2 / staticGuide.focal_px : 240 / 950) * (180 / Math.PI);
  const staticAim = staticGuide
    ? applyIso(staticGuide.true_world_se3_camera, [0, 0, staticGuide.range_m])
    : null;
  // Bare (presentation) mode frames the table and the arm closer than the Studio's overview.
  const f = objectFocus;
  const eye: [number, number, number] = extView
    ? [ext.translation[0], ext.translation[1] - 1e-4, ext.translation[2]]
    : f
      ? bare
        ? [f[0] + 0.37, f[1] - 0.58, f[2] + 0.3]
        : [f[0] + 0.36, f[1] - 0.8, f[2] + 0.3]
      : bare
        ? [tc[0] * 0.6 + 0.62, tc[1] * 0.6 - 0.92, tc[2] + 0.66]
        : [tc[0] * 0.5 + 0.85, tc[1] * 0.5 - 1.05, tc[2] + 0.85];
  const target: [number, number, number] = extView
    ? (staticAim ?? [ext.translation[0], ext.translation[1], tc[2]])
    : f
      ? bare
        ? // A little higher, and right of the part so it sits left of the camera-image inset.
          [f[0] + 0.07, f[1] + 0.035, f[2] + 0.05]
        : [f[0] + 0.09, f[1] + 0.02, f[2] + 0.02]
      : bare
        ? [tc[0] * 0.62, tc[1] * 0.62, tc[2] + 0.2]
        : [tc[0] * 0.5, tc[1] * 0.5, tc[2] + 0.2];
  const guides = showGuides && !extView && !bare;

  return (
    <SceneColorsProvider colors={{}}>
      <div className="flex h-full w-full flex-col bg-surface">
        <div
          className={`${bare ? "hidden" : "flex"} h-9 shrink-0 items-center justify-between gap-2 overflow-hidden border-b border-line px-2.5 text-xs`}
        >
          <span className="font-semibold whitespace-nowrap text-fg">3D scene</span>
          <span className="flex min-w-0 items-center gap-2">
            <span className="truncate text-[11px] text-fg-muted">
              {extView
                ? staticGuide
                  ? "As the static camera sees the cell (its images render the arm and the plate it holds)."
                  : "As the external camera sees the cell (robot hidden: tier B images do not render it)."
                : "Drag to orbit. Click a camera frustum to view through it."}
            </span>
            {cell && (
              <button
                type="button"
                aria-pressed={extView}
                onClick={() => setViewpoint(extView ? "orbit" : "external")}
                className={`shrink-0 rounded-control border px-1.5 py-0.5 text-[11px] whitespace-nowrap transition-colors ${
                  extView ? "border-signal bg-signal text-white" : "border-line text-fg-muted hover:text-fg"
                }`}
                title="Look at the cell from the external camera's pose and field of view"
              >
                External view
              </button>
            )}
            <button
              type="button"
              aria-pressed={showGuides}
              onClick={() => setShowGuides(!showGuides)}
              className={`shrink-0 rounded-control border px-1.5 py-0.5 text-[11px] whitespace-nowrap transition-colors ${
                showGuides ? "border-line text-fg" : "border-line text-fg-muted hover:text-fg"
              }`}
              title="Frame axes and camera frustums"
            >
              Guides {showGuides ? "on" : "off"}
            </button>
          </span>
        </div>
        <div className="relative min-h-0 flex-1 bg-ground">
        <Scene3D
          // A new viewpoint is a new opening view (the orbit eye is read once).
          // G7 frames each scenario's part, so a new G7 scenario is a new opening view too, and
          // another cell has its table and cameras elsewhere.
          key={`${cellKey(cell?.id)}:${extView ? "external" : asset ? `g7:${runData.log.scenario_id}` : "orbit"}`}
          className="h-full w-full"
          up={[0, 0, 1]}
          // Frame the whole cell: robot base (origin), the arm, the table and the workpiece.
          eye={eye}
          target={target}
          {...(extView ? { fov: extFovDeg } : {})}
          label={robotInfo ? `Guidance cell with ${robotInfo.name}` : "Guidance cell"}
          {...(cell ? CELL_CANVAS_PROPS : { grid: 1.4 })}
          // G7: a brighter exposure, so the part reads at its closer framing.
          {...(cell && asset ? { exposure: 1.6 } : {})}
        >
          {guides && <FrameAxes size={0.08} />}
          {bare && !extView && <PresentOrbit eye={eye} target={target} />}

          {cell ? (
            <CellEnvironment cell={cell} externalCamera={extView ? undefined : ext} />
          ) : (
            // Older server: a plain block for the table.
            <mesh position={[tc[0], tc[1], tc[2] - tableHeight / 2]}>
              <boxGeometry args={[0.42, 0.34, tableHeight]} />
              <meshStandardMaterial color="#1e293b" metalness={0.15} roughness={0.8} />
            </mesh>
          )}

          {/* Everything that moves with a frame is posed by the frame tree at the playhead */}
          <FrameTree baked={baked} playhead={PLAYHEAD}>
            {/* The external view matches the tier B image, which has no robot (ADR 0012), except
                a static camera's (G8), which renders the arm. */}
            {(!extView || staticGuide) && drawing.kind === "meshes" && robotInfo && (
              <RobotMeshes key={robotInfo.assets_url} info={robotInfo} guardFrameRate={!meshHealth.forced} lit={cell != null} />
            )}

            {/* True workpiece: the solid part (or 3D laser surface / outline) and its frame */}
            <AtFrame name={OBJECT_FRAME}>
              {guides && <FrameAxes size={0.045} />}
              {workpiece && cell && <Workpiece workpiece={workpiece} cell={cell} />}
              {runData.surface_mesh && cell && (
                <SurfaceWorkpiece mesh={runData.surface_mesh} cell={cell} />
              )}
              {contourLocal.length >= 2 && <Line points={contourLocal} color={TARGET_COLOR} lineWidth={2.8} />}
            </AtFrame>

            {/* G7: the part, the estimate, detection, uncertainty and the goal camera */}
            {asset && (
              <G7SceneLayer
                run={runData}
                asset={asset}
                baked={baked}
                borderRays={runData.eih_border_rays_z1}
                tagPortal={tagPortal as RefObject<HTMLElement>}
              />
            )}

            {/* True TCP frame */}
            <AtFrame name={TCP_FRAME}>{guides && <FrameAxes size={0.05} />}</AtFrame>

            {/* True eye-in-hand camera (mono or wrist stereo bar + dual frusta) */}
            <AtFrame name={CAMERA_FRAME}>
              {!extView &&
              runData.stereo_rig?.eih_left_in_cam &&
              runData.stereo_rig?.eih_right_in_cam ? (
                <StereoRigVisual
                  leftPose={runData.stereo_rig.eih_left_in_cam}
                  rightPose={runData.stereo_rig.eih_right_in_cam}
                  borderRays={runData.eih_border_rays_z1}
                  depth={0.34}
                  showFrusta={guides}
                  active={activeCamera === "eih"}
                  onSelect={() => setActiveCamera("eih")}
                />
              ) : (
                <>
                  {cell && !extView && <WristCameraBody />}
                  {guides && <FrameAxes size={0.03} />}
                  {guides && runData.eih_border_rays_z1.length >= 12 && (
                    <CameraFrustum
                      borderRays={runData.eih_border_rays_z1}
                      depth={0.34}
                      active={activeCamera === "eih"}
                      onSelect={() => setActiveCamera("eih")}
                    />
                  )}
                </>
              )}
            </AtFrame>
          </FrameTree>

          {(!extView || staticGuide) && drawing.kind === "primitives" && <PrimitiveArm run={runData} />}

          {plannedPath.length >= 2 && (
            <Line
              points={plannedClosed ? [...plannedPath, plannedPath[0]!] : plannedPath}
              color={TARGET_COLOR}
              lineWidth={1.6}
              dashed={!plannedClosed}
              dashSize={0.006}
              gapSize={0.004}
            />
          )}

          <StepMarkers run={runData} tcpPath={tcpPath} />

          {/* G1: where the camera must end up (ghost) and where it started */}
          {pose && (
            <group
              position={pose.true_world_se3_cam_goal.translation}
              quaternion={pose.true_world_se3_cam_goal.rotation}
            >
              <FrameAxes size={0.05} />
              {runData.eih_border_rays_z1.length >= 12 && (
                <CameraFrustum
                  borderRays={runData.eih_border_rays_z1}
                  depth={0.3}
                  active={false}
                  onSelect={() => undefined}
                />
              )}
            </group>
          )}
          {pose && startPose && (
            <group position={startPose.translation} quaternion={startPose.rotation}>
              <FrameAxes size={0.035} />
              <mesh>
                <sphereGeometry args={[0.007, 12, 12]} />
                <meshBasicMaterial color={START_COLOR} />
              </mesh>
            </group>
          )}

          {/* External overhead camera frustum (mono or ceiling stereo baseline bar) */}
          {runData.stereo_rig?.ext_left_world && runData.stereo_rig?.ext_right_world ? (
            <StereoRigVisual
              leftPose={runData.stereo_rig.ext_left_world}
              rightPose={runData.stereo_rig.ext_right_world}
              borderRays={runData.ext_border_rays_z1}
              depth={0.68}
              showFrusta={guides}
              active={activeCamera === "ext"}
              onSelect={() => setActiveCamera("ext")}
              scale={1.35}
            />
          ) : (
            <group
              position={runData.external_camera_pose.translation}
              quaternion={runData.external_camera_pose.rotation}
            >
              {guides && <FrameAxes size={0.035} />}
              {/* G8: the static camera guides the tool; its frustum reaches its aim point, guides or not. */}
              {(guides || (staticGuide && !extView)) && runData.ext_border_rays_z1.length >= 12 && (
                <CameraFrustum
                  borderRays={runData.ext_border_rays_z1}
                  depth={staticGuide?.range_m ?? 0.68}
                  active={activeCamera === "ext"}
                  onSelect={() => setActiveCamera("ext")}
                />
              )}
            </group>
          )}
        </Scene3D>
        {/* Labels of 3D points (G7) are placed in here by the scene; React renders nothing into it. */}
        <div ref={tagPortal} className="pointer-events-none absolute inset-0 overflow-hidden" />

        {!bare && <StalePill />}
        {!bare && (asset || hint || runData.scene_note) && (
          <div className="absolute top-2 left-2 flex max-w-[calc(100%-1rem)] flex-col items-start gap-1">
        {asset && (
          <div className="max-w-full max-md:hidden">
            <G7StatusStrip run={runData} />
          </div>
        )}
        {runData.scene_note && (
          <div
            className="max-w-md rounded-control border border-amber-500 bg-surface/85 px-2 py-1 text-[11px] leading-snug text-fg backdrop-blur-xs"
            role="note"
          >
            {runData.scene_note}
          </div>
        )}
        {hint && (
          <div
            className="rounded-control border border-line bg-surface/85 px-2 py-1 text-[10px] leading-snug text-fg-muted backdrop-blur-xs"
            role="note"
            data-testid="robot-fallback-hint"
          >
            Simplified arm. {hint}
            {drawing.kind === "primitives" && drawing.reason === "too_slow" && (
              <>
                {" "}
                <button
                  type="button"
                  className="cursor-pointer underline underline-offset-2 hover:text-fg"
                  onClick={forceMeshes}
                >
                  Show meshes anyway
                </button>
              </>
            )}
          </div>
        )}
          </div>
        )}
        {asset ? (
          // G7: two compact columns; the strip at the top carries the status. The hosted demo has no
          // legend: on a laptop it covers the part, and the text above the run says what to watch.
          <div
            className={`pointer-events-none absolute bottom-2 left-2 ${bare || DEMO ? "hidden" : "grid"} max-w-[calc(100%-1rem)] grid-cols-2 gap-x-3 gap-y-0.5 rounded-control border border-line bg-surface/85 px-2 py-1.5 text-[10px] text-fg backdrop-blur-xs`}
          >
            <G7LegendRows run={runData} />
          </div>
        ) : (
        <div
          className={`pointer-events-none absolute bottom-2 left-2 ${bare || DEMO ? "hidden" : "flex"} max-w-[calc(100%-1rem)] flex-col gap-1 rounded-control border border-line bg-surface/85 px-2 py-1.5 text-[11px] text-fg backdrop-blur-xs`}
        >
          {plannedPath.length >= 2 ? (
            <LegendRow
              color={TARGET_COLOR}
              label={plannedClosed ? "Initial path from external camera" : "Planned path (from external camera)"}
            />
          ) : (
            contourLocal.length >= 2 && (
              <LegendRow color={TARGET_COLOR} label={pose ? "Part outline" : "Target path (to follow)"} />
            )
          )}
          <LegendRow
            color={TRAVELLED_COLOR}
            label={cameraPath ? "Camera path (so far)" : "Travelled path (so far)"}
          />
          {pose ? (
            <>
              <LegendRow color={TARGET_POINT_COLOR} label="Goal camera pose (ghost frustum + axes)" />
              <LegendRow color={START_COLOR} dot label="Start pose" />
            </>
          ) : laser ? (
            <LegendRow color={TARGET_COLOR} label="Target V-groove seam" />
          ) : (
            <LegendRow color={TARGET_POINT_COLOR} dot label="Target point (nearest now)" />
          )}
          {hasLaser && <LegendRow color="#ef4444" label="Laser stripe" />}
          {hasNormal && <LegendRow color="#a855f7" label="Surface normal" />}
          {runData.stereo_rig && runData.stereo_rig.mode !== "mono" && (
            <LegendRow
              color="#38bdf8"
              label={`Stereo (${runData.stereo_rig.mode.replace("_", " ")} · L cyan / R violet)`}
            />
          )}
          {((runConfig(runData) as { laser?: { control?: { tool_lookahead_m?: number } } })?.laser?.control?.tool_lookahead_m ?? 0) > 0.001 && (
            <LegendRow color="#f59e0b" dot label="Trailing torch (look-ahead)" />
          )}
          <StepStatus run={runData} />
        </div>
        )}
        </div>
      </div>
    </SceneColorsProvider>
  );
}
