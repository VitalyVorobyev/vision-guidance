import { useCallback, useEffect, useLayoutEffect, useMemo, useRef } from "react";
import { useFrame, useThree } from "@react-three/fiber";
import * as THREE from "three";
import { Line } from "@react-three/drei";
import {
  AtFrame,
  CameraFrustum,
  FrameAxes,
  FrameTree,
  type PlayheadSource,
  Robot,
  SceneCanvas,
  SceneColorsProvider,
} from "@vitavision/three-react";
import { SlowFrameDetector } from "../lib/frameRateGuard";
import { cachedMeshLoader } from "../lib/meshCache";
import {
  CAMERA_FRAME,
  EST_OBJECT_FRAME,
  GOAL_FRAME,
  OBJECT_FRAME,
  TCP_FRAME,
  bakeRunFrames,
  fallbackHint,
  meshUrl,
  robotDrawing,
} from "../lib/robotScene";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { useViewStore } from "../store/useViewStore";
import { familyFlags, runFamily } from "../lib/runFamily";
import { TRACK_PHASE_COLOUR, TRACK_PHASE_LABEL, finiteOrNaN, objectTravelCentre, trackPhase } from "../lib/objectFollow";
import { EstimateGhost, GOAL_COLOUR, GoalCameraMarker, ObjectAssetMesh } from "./ObjectAssetMesh";
import {
  CELL_CANVAS_PROPS,
  CellEnvironment,
  StereoRigVisual,
  SurfaceWorkpiece,
  WristCameraBody,
  Workpiece,
} from "./cell/CellScene";
import type { ControllerStatus, Isometry3Json, RobotInfo, RunResponse } from "../types/api";
import { StalePill } from "./StalePill";

const TARGET_COLOR = "#38bdf8"; // target / planned path
const TRAVELLED_COLOR = "#f59e0b"; // path the tool has actually travelled
const TARGET_POINT_COLOR = "#a3e635"; // where on the target the tool should be
/** Paths float this far above the work plane (the part's top face). */
const PATH_LIFT_M = 0.0005;
const START_COLOR = "#f43f5e"; // G1 start pose

function transformObjMmToWorld(
  iso: Isometry3Json,
  ptMm: [number, number],
  zOffsetM = 0.002,
): [number, number, number] {
  const v = new THREE.Vector3(ptMm[0] / 1000, ptMm[1] / 1000, zOffsetM);
  const q = new THREE.Quaternion(...iso.rotation);
  v.applyQuaternion(q);
  v.add(new THREE.Vector3(...iso.translation));
  return [v.x, v.y, v.z];
}

const UP = new THREE.Vector3(0, 1, 0);

/** A link between two joints. Unit-height cylinder scaled to length, so no geometry is rebuilt per step. */
function SegmentCylinder({
  a,
  b,
  radius,
  color,
}: {
  a: [number, number, number];
  b: [number, number, number];
  radius: number;
  color: string;
}) {
  const diff = new THREE.Vector3(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
  const len = diff.length();
  if (len < 1e-4) return null;
  const quat = new THREE.Quaternion().setFromUnitVectors(UP, diff.divideScalar(len));
  return (
    <mesh
      position={[(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2]}
      quaternion={quat}
      scale={[1, len, 1]}
    >
      <cylinderGeometry args={[radius, radius, 1, 14]} />
      <meshStandardMaterial color={color} metalness={0.45} roughness={0.35} />
    </mesh>
  );
}

/**
 * The travelled path. The whole run's polyline is uploaded once; playback only moves the
 * draw range, instead of rebuilding a growing line geometry on every step.
 */
function TravelledTrail({ points, upTo }: { points: [number, number, number][]; upTo: number }) {
  const ref = useRef<{ geometry: { instanceCount: number } } | null>(null);
  const invalidate = useThree((s) => s.invalidate);
  useLayoutEffect(() => {
    if (ref.current) ref.current.geometry.instanceCount = Math.max(0, upTo);
    invalidate();
  }, [upTo, points, invalidate]);
  if (points.length < 2) return null;
  return <Line ref={ref as never} points={points} color={TRAVELLED_COLOR} lineWidth={1.8} />;
}

function LaserSheetFan({
  origin,
  profile,
}: {
  origin: [number, number, number];
  profile: [number, number, number][];
}) {
  const geometry = useMemo(() => {
    const geom = new THREE.BufferGeometry();
    if (profile.length < 2) return geom;
    const verts: number[] = [];
    for (let i = 0; i < profile.length - 1; i++) {
      const a = profile[i]!;
      const b = profile[i + 1]!;
      verts.push(origin[0], origin[1], origin[2], a[0], a[1], a[2], b[0], b[1], b[2]);
    }
    geom.setAttribute("position", new THREE.Float32BufferAttribute(verts, 3));
    geom.computeVertexNormals();
    return geom;
  }, [origin, profile]);

  if (profile.length < 2) return null;
  return (
    <mesh geometry={geometry}>
      <meshBasicMaterial
        color="#ef4444"
        transparent
        opacity={0.18}
        side={THREE.DoubleSide}
        depthWrite={false}
      />
    </mesh>
  );
}

function statusHex(status: ControllerStatus): string {
  if (status === "stopped") return "#f43f5e";
  if (status === "hold") return "#f59e0b";
  if (status === "searching") return "#38bdf8";
  if (status === "approaching") return "#6366f1";
  if (status === "limit_saturated" || status === "singularity_guard") return "#fb923c";
  return "#10b981";
}

function LegendRow({ color, label, dot }: { color: string; label: string; dot?: boolean }) {
  return (
    <div className="flex items-center gap-1.5">
      <span
        className={`inline-block shrink-0 ${dot ? "size-2 rounded-full" : "h-0.5 w-3 rounded"}`}
        style={{ backgroundColor: color }}
      />
      <span>{label}</span>
    </div>
  );
}

/**
 * The playback position, read by `FrameTree` once per rendered frame. The frames it poses
 * (robot links, true TCP, camera, workpiece) therefore move without a React render.
 */
const PLAYHEAD: PlayheadSource = { get: () => useGuidanceStore.getState().stepIndex };

/**
 * The UR5e's link meshes on the link frames of the enclosing `FrameTree`. Reports a mesh that
 * does not load, and (unless `guardFrameRate` is off) a view that stays too slow with them.
 */
export function RobotMeshes({ info, guardFrameRate, lit }: { info: RobotInfo; guardFrameRate: boolean; lit: boolean }) {
  const setHealth = useGuidanceStore((s) => s.setRobotMeshHealth);
  const visuals = useMemo(() => info.visuals.map(({ link, mesh }) => ({ link, mesh })), [info]);
  const resolve = useCallback((meshPath: string) => meshUrl(info, meshPath), [info]);
  const loaded = useRef(false);
  const detector = useRef(new SlowFrameDetector());
  const onLoaded = useCallback(
    (failed: { link: string; error: string }[]) => {
      if (failed.length > 0) {
        setHealth({ loadError: failed.map((f) => `${f.link}: ${f.error}`).join("; ") });
      } else {
        loaded.current = true;
      }
    },
    [setHealth],
  );
  useFrame((_, deltaS) => {
    if (!guardFrameRate || !loaded.current) return;
    const slowMs = detector.current.push(deltaS * 1000);
    if (slowMs !== null) setHealth({ slowFrameMs: slowMs });
  });
  // Lit: the UR5e in its own colours, casting no shadow: the tier B camera images contain no
  // robot (ADR 0012), so an arm shadow on the table would be in the 3D view and not in the
  // image. It receives none either: with soft (VSM) shadows three also draws every receiver
  // into the shadow map, so a receiving arm would cast after all.
  return (
    <Robot
      id={info.id}
      visuals={visuals}
      resolve={resolve}
      loader={cachedMeshLoader}
      onLoaded={onLoaded}
      materials={lit ? "source" : "theme"}
      castShadow={false}
      receiveShadow={false}
    />
  );
}

/** Fallback arm from spheres and cylinders through the joint positions (re-rendered per step). */
function PrimitiveArm({ run }: { run: RunResponse }) {
  const stepIndex = useGuidanceStore((s) => s.stepIndex);
  const joints = run.link_keyframes[stepIndex];
  if (!joints || joints.length < 2) return null;
  return (
    <group>
      <mesh position={[0, 0, 0.025]}>
        <cylinderGeometry args={[0.065, 0.075, 0.05, 20]} />
        <meshStandardMaterial color="#334155" metalness={0.5} roughness={0.4} />
      </mesh>
      {joints.slice(0, -1).map((p, idx) => {
        const next = joints[idx + 1]!;
        const radius = idx <= 2 ? 0.036 : 0.024;
        const color = idx % 2 === 0 ? "#64748b" : "#94a3b8";
        return (
          <group key={idx}>
            <SegmentCylinder a={p} b={next} radius={radius} color={color} />
            <mesh position={p}>
              <sphereGeometry args={[radius * 1.28, 16, 16]} />
              <meshStandardMaterial color="#0ea5e9" metalness={0.55} roughness={0.3} />
            </mesh>
          </group>
        );
      })}
    </group>
  );
}

/**
 * The few things that are a function of the step and not of a frame: the nearest target
 * point, the laser profile and the travelled trail. Only this component (and the status
 * line) re-renders during playback.
 */
function StepMarkers({ run, tcpPath }: { run: RunResponse; tcpPath: [number, number, number][] }) {
  const stepIndex = useGuidanceStore((s) => s.stepIndex);
  const step = run.log.steps[stepIndex];
  const pose = run.pose_reach;

  // The point on the target path closest to the tool's footprint on the table.
  const targetPoint = useMemo<[number, number, number] | null>(() => {
    if (!step || pose || run.true_contour_obj_mm.length === 0) return null;
    const [tx, ty] = step.true_world_se3_tcp.translation;
    let best: [number, number, number] | null = null;
    let bestD = Infinity;
    for (const p of run.true_contour_obj_mm) {
      const w = transformObjMmToWorld(step.true_world_se3_object, p, 0.002);
      const d = (w[0] - tx) ** 2 + (w[1] - ty) ** 2;
      if (d < bestD) {
        bestD = d;
        best = w;
      }
    }
    return best;
  }, [run, step, pose]);

  const laserProfile = step?.profile_3d_world_m ?? [];
  const normalArrow = useMemo<[number, number, number][]>(() => {
    if (!step?.estimated_normal_world || laserProfile.length === 0) return [];
    const mid = laserProfile[Math.floor(laserProfile.length / 2)]!;
    const n = step.estimated_normal_world;
    return [mid, [mid[0] + n[0] * 0.06, mid[1] + n[1] * 0.06, mid[2] + n[2] * 0.06]];
  }, [step, laserProfile]);

  const lookaheadM = useMemo(() => {
    const cfg = run.log.config as { laser?: { control?: { tool_lookahead_m?: number } } } | undefined;
    const v = cfg?.laser?.control?.tool_lookahead_m;
    return typeof v === "number" && Number.isFinite(v) && v > 0.001 ? v : 0;
  }, [run.log.config]);

  const trailingTorch = useMemo<{
    torchPos: [number, number, number];
    laserMid: [number, number, number];
  } | null>(() => {
    if (!step || lookaheadM <= 0 || laserProfile.length === 0) return null;
    const mid = laserProfile[Math.floor(laserProfile.length / 2)]!;
    const q = new THREE.Quaternion(...step.true_world_se3_cam.rotation);
    const camX = new THREE.Vector3(1, 0, 0).applyQuaternion(q).normalize();
    const torchPos: [number, number, number] = [
      mid[0] - camX.x * lookaheadM,
      mid[1] - camX.y * lookaheadM,
      mid[2] - camX.z * lookaheadM,
    ];
    return { torchPos, laserMid: mid };
  }, [step, lookaheadM, laserProfile]);

  if (!step) return null;
  return (
    <>
      {/* Where the tool should be right now: the closest point on the target path */}
      {targetPoint && (
        <mesh position={targetPoint}>
          <sphereGeometry args={[0.004, 16, 16]} />
          <meshBasicMaterial color={TARGET_POINT_COLOR} />
        </mesh>
      )}

      {/* E5 3D Laser profile, sheet fan, and Darboux surface normal */}
      {laserProfile.length >= 2 && (
        <group>
          <Line points={laserProfile} color="#ef4444" lineWidth={3.0} />
          <LaserSheetFan origin={step.true_world_se3_cam.translation} profile={laserProfile} />
        </group>
      )}
      {normalArrow.length === 2 && <Line points={normalArrow} color="#a855f7" lineWidth={2.6} />}
      {trailingTorch && (
        <group>
          <mesh position={trailingTorch.torchPos}>
            <sphereGeometry args={[0.0042, 14, 14]} />
            <meshBasicMaterial color="#f59e0b" />
          </mesh>
          <Line
            points={[trailingTorch.torchPos, trailingTorch.laserMid]}
            color="#f59e0b"
            lineWidth={1.6}
            dashed
            dashSize={0.004}
            gapSize={0.003}
          />
        </group>
      )}

      {/* Path the tool has actually travelled so far */}
      <TravelledTrail points={tcpPath} upTo={stepIndex} />
    </>
  );
}

/** G7: follow error at the workpiece (from the report) and the track state at the playhead. */
function ObjectFollowStatus({ run, stepIndex }: { run: RunResponse; stepIndex: number }) {
  const step = run.log.steps[stepIndex];
  const rep = run.object_follow!;
  const mm = finiteOrNaN(rep.follow_pos_mm[stepIndex]);
  const deg = finiteOrNaN(rep.follow_rot_deg[stepIndex]);
  const phase = trackPhase(step);
  return (
    <span className="flex items-center gap-1.5">
      <span>
        follow {Number.isFinite(mm) ? mm.toFixed(2) : "—"} mm · {Number.isFinite(deg) ? deg.toFixed(2) : "—"}° ·{" "}
        {step?.command.status}
      </span>
      <span className="inline-flex items-center gap-1">
        <span className="inline-block h-0.5 w-2.5 rounded" style={{ backgroundColor: TRACK_PHASE_COLOUR[phase] }} />
        {TRACK_PHASE_LABEL[phase]}
      </span>
    </span>
  );
}

/** Controller status and error of the current step (DOM only). */
function StepStatus({ run }: { run: RunResponse }) {
  const stepIndex = useGuidanceStore((s) => s.stepIndex);
  const step = run.log.steps[stepIndex];
  if (!step) return null;
  return (
    <div className="mt-0.5 flex items-center gap-1.5 border-t border-line/60 pt-1 font-mono">
      <span
        className="inline-block size-2 shrink-0 rounded-full"
        style={{ backgroundColor: statusHex(step.command.status) }}
      />
      {run.object_follow ? (
        <ObjectFollowStatus run={run} stepIndex={stepIndex} />
      ) : run.pose_reach ? (
        <span>
          to goal {step.error.pose_pos_mm.toFixed(2)} mm · {step.error.pose_rot_deg.toFixed(2)}° ·{" "}
          {step.command.status}
        </span>
      ) : familyFlags(runFamily(run)).laser ? (
        <span>
          ct {step.error.cross_track_mm >= 0 ? "+" : "−"}
          {Math.abs(step.error.cross_track_mm).toFixed(2)} mm · standoff{" "}
          {step.error.standoff_mm >= 0 ? "+" : "−"}
          {Math.abs(step.error.standoff_mm).toFixed(2)} mm · normal{" "}
          {Math.abs(step.error.yaw_deg).toFixed(2)}° · {step.command.status}
        </span>
      ) : (
        <span>
          error {step.error.cross_track_mm >= 0 ? "+" : "−"}
          {Math.abs(step.error.cross_track_mm).toFixed(2)} mm · yaw {step.error.yaw_deg >= 0 ? "+" : "−"}
          {Math.abs(step.error.yaw_deg).toFixed(1)}° · {step.command.status}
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
  const runData = useGuidanceStore((s) => s.runData);
  const robotInfo = useGuidanceStore((s) => s.robotInfo);
  const meshHealth = useGuidanceStore((s) => s.robotMeshHealth);
  const setMeshHealth = useGuidanceStore((s) => s.setRobotMeshHealth);
  const activeCamera = useGuidanceStore((s) => s.activeCamera);
  const setActiveCamera = useGuidanceStore((s) => s.setActiveCamera);
  const showGuides = useViewStore((s) => s.showGuides);
  const setShowGuides = useViewStore((s) => s.setShowGuides);
  const viewpoint = useViewStore((s) => s.viewpoint);
  const setViewpoint = useViewStore((s) => s.setViewpoint);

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
  const plannedClosed = runData?.log.scenario_id.startsWith("e1_") === false;

  const pose = runData?.pose_reach;
  const asset = runData?.object_asset;
  const follow = runData?.object_follow;
  // Pose reach and object following are about the camera's pose, so their travelled path is
  // the camera's; contour following travels with the tool.
  const { laser, cameraPath } = familyFlags(runFamily(runData));
  const tcpPath = useMemo<[number, number, number][]>(
    () =>
      runData?.log.steps.map((s) =>
        cameraPath ? s.true_world_se3_cam.translation : s.true_world_se3_tcp.translation,
      ) ?? [],
    [runData, cameraPath],
  );
  // G7: frame the object's travel and the camera above it rather than the whole cell.
  const objectFocus = useMemo(() => {
    if (!runData?.object_asset) return null;
    const c = objectTravelCentre(runData.log.steps);
    // Halfway up to the camera, which follows about 0.3 m above the part.
    return c ? ([c[0], c[1], c[2] + 0.13] as [number, number, number]) : null;
  }, [runData]);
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
        Waiting for UR5e cell telemetry…
      </div>
    );
  }

  const tc = runData.table_centre_world_m;
  const tableHeight = Math.max(0.024, tc[2]);
  const ext = runData.external_camera_pose;
  // "View from the external camera": the orbit eye at the camera, looking at the table point
  // under it (a hair off-axis so the +Z-up orbit is not degenerate); its vertical FOV.
  const extView = viewpoint === "external" && cell != null;
  const extFovDeg = 2 * Math.atan(240 / 950) * (180 / Math.PI);
  // Bare (presentation) mode frames the table and the arm closer than the Studio's overview.
  const f = objectFocus;
  const eye: [number, number, number] = extView
    ? [ext.translation[0], ext.translation[1] - 1e-4, ext.translation[2]]
    : f
      ? bare
        ? [f[0] + 0.37, f[1] - 0.58, f[2] + 0.3]
        : [f[0] + 0.62, f[1] - 0.78, f[2] + 0.3]
      : bare
        ? [tc[0] * 0.6 + 0.62, tc[1] * 0.6 - 0.92, tc[2] + 0.66]
        : [tc[0] * 0.5 + 0.85, tc[1] * 0.5 - 1.05, tc[2] + 0.85];
  const target: [number, number, number] = extView
    ? [ext.translation[0], ext.translation[1], tc[2]]
    : f
      ? bare
        ? // A little higher, and right of the part so it sits left of the camera-image inset.
          [f[0] + 0.07, f[1] + 0.035, f[2] + 0.05]
        : f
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
              {extView ? "As the external camera sees the cell (robot hidden: tier B images do not render it)." : "Drag to orbit. Click a camera frustum to view through it."}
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
        <SceneCanvas
          // A new viewpoint is a new opening view (the orbit eye is read once).
          key={extView ? "external" : "orbit"}
          className="h-full w-full"
          up={[0, 0, 1]}
          // Frame the whole cell: robot base (origin), the arm, the table and the workpiece.
          eye={eye}
          target={target}
          {...(extView ? { fov: extFovDeg } : {})}
          label="UR5e visual guidance cell"
          {...(cell ? CELL_CANVAS_PROPS : { grid: 1.4 })}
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
            {/* The external view matches the tier B image, which has no robot (ADR 0012). */}
            {!extView && drawing.kind === "meshes" && robotInfo && (
              <RobotMeshes info={robotInfo} guardFrameRate={!meshHealth.forced} lit={cell != null} />
            )}

            {/* True workpiece: the solid part (or 3D laser surface / outline) and its frame */}
            <AtFrame name={OBJECT_FRAME}>
              {guides && <FrameAxes size={0.045} />}
              {workpiece && cell && <Workpiece workpiece={workpiece} cell={cell} />}
              {runData.surface_mesh && cell && (
                <SurfaceWorkpiece mesh={runData.surface_mesh} cell={cell} />
              )}
              {contourLocal.length >= 2 && <Line points={contourLocal} color={TARGET_COLOR} lineWidth={2.8} />}
              {/* G7: the real workpiece (full mesh) on its platform, at the true pose */}
              {asset && <ObjectAssetMesh asset={asset} />}
            </AtFrame>

            {/* G7: the tracker's estimate (wireframe ghost) and the commanded goal camera */}
            {asset && baked.objectTrack && (
              <AtFrame name={EST_OBJECT_FRAME}>
                <EstimateGhost run={runData} asset={asset} visible={baked.objectTrack.est} playhead={PLAYHEAD} />
              </AtFrame>
            )}
            {asset && baked.objectTrack && guides && (
              <AtFrame name={GOAL_FRAME}>
                <GoalCameraMarker
                  visible={baked.objectTrack.goal}
                  playhead={PLAYHEAD}
                  borderRays={runData.eih_border_rays_z1}
                />
              </AtFrame>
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

          {!extView && drawing.kind === "primitives" && <PrimitiveArm run={runData} />}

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
              {guides && runData.ext_border_rays_z1.length >= 12 && (
                <CameraFrustum
                  borderRays={runData.ext_border_rays_z1}
                  depth={0.68}
                  active={activeCamera === "ext"}
                  onSelect={() => setActiveCamera("ext")}
                />
              )}
            </group>
          )}
        </SceneCanvas>

        {!bare && <StalePill />}
        {hint && !bare && (
          <div
            className="absolute top-2 left-2 max-w-[calc(100%-1rem)] rounded-control border border-line bg-surface/85 px-2 py-1 text-[10px] leading-snug text-fg-muted backdrop-blur-xs"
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
                  onClick={() => setMeshHealth({ forced: true })}
                >
                  Show meshes anyway
                </button>
              </>
            )}
          </div>
        )}
        <div
          className={`pointer-events-none absolute bottom-2 left-2 ${bare ? "hidden" : "flex"} max-w-[calc(100%-1rem)] flex-col gap-1 rounded-control border border-line bg-surface/85 px-2 py-1.5 text-[11px] text-fg backdrop-blur-xs`}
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
          {follow && (
            <>
              <LegendRow color="#d6d3d1" label="Workpiece, true pose (full mesh)" />
              <LegendRow color={TRACK_PHASE_COLOUR.tracked} label="Estimated pose (tracking edges; colour = track state)" />
              {guides && <LegendRow color={GOAL_COLOUR} label="Goal camera pose (commanded)" />}
            </>
          )}
          <LegendRow
            color={TRAVELLED_COLOR}
            label={cameraPath ? "Camera path (so far)" : "Travelled path (so far)"}
          />
          {follow ? null : pose ? (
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
          {((runData.log.config as { laser?: { control?: { tool_lookahead_m?: number } } })?.laser?.control?.tool_lookahead_m ?? 0) > 0.001 && (
            <LegendRow color="#f59e0b" dot label="Trailing torch (look-ahead)" />
          )}
          <StepStatus run={runData} />
        </div>
        </div>
      </div>
    </SceneColorsProvider>
  );
}
