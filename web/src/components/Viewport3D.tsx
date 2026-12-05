import { useLayoutEffect, useMemo, useRef } from "react";
import { useThree } from "@react-three/fiber";
import * as THREE from "three";
import { Line } from "@react-three/drei";
import {
  CameraFrustum,
  FrameAxes,
  SceneCanvas,
  SceneColorsProvider,
} from "@vitavision/three-react";
import { useGuidanceStore } from "../store/useGuidanceStore";
import type { ControllerStatus, Isometry3Json } from "../types/api";
import { StalePill } from "./StalePill";

const TARGET_COLOR = "#22d3ee"; // target path (true contour)
const TRAVELLED_COLOR = "#f59e0b"; // path the tool has actually travelled
const TARGET_POINT_COLOR = "#a3e635"; // where on the target the tool should be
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
  return <Line ref={ref as never} points={points} color={TRAVELLED_COLOR} lineWidth={2.5} />;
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

export function Viewport3D() {
  const runData = useGuidanceStore((s) => s.runData);
  const stepIndex = useGuidanceStore((s) => s.stepIndex);
  const activeCamera = useGuidanceStore((s) => s.activeCamera);
  const setActiveCamera = useGuidanceStore((s) => s.setActiveCamera);

  const step = runData?.log.steps[stepIndex];
  const joints = runData?.link_keyframes[stepIndex];

  const trueContourPts = useMemo<[number, number, number][]>(() => {
    if (!runData || !step || runData.true_contour_obj_mm.length === 0) return [];
    const pts = runData.true_contour_obj_mm.map((p) =>
      transformObjMmToWorld(step.true_world_se3_object, p, 0.002),
    );
    if (pts.length > 0) pts.push(pts[0]!);
    return pts;
  }, [runData, step]);

  // The target path in the workpiece's own frame: built once per run, posed by a group.
  const contourLocal = useMemo<[number, number, number][]>(() => {
    if (!runData || runData.true_contour_obj_mm.length === 0) return [];
    const pts = runData.true_contour_obj_mm.map(
      (p) => [p[0] / 1000, p[1] / 1000, 0.002] as [number, number, number],
    );
    pts.push(pts[0]!);
    return pts;
  }, [runData]);

  // The point on the target path closest to the tool's footprint on the table.
  const targetPoint = useMemo<[number, number, number] | null>(() => {
    if (!step || trueContourPts.length === 0) return null;
    const [tx, ty] = step.true_world_se3_tcp.translation;
    let best = trueContourPts[0]!;
    let bestD = Infinity;
    for (const p of trueContourPts) {
      const d = (p[0] - tx) ** 2 + (p[1] - ty) ** 2;
      if (d < bestD) {
        bestD = d;
        best = p;
      }
    }
    return best;
  }, [step, trueContourPts]);

  const pose = runData?.pose_reach;
  // Pose reach is about the camera's pose, so its travelled path is the camera's; contour
  // following travels with the tool.
  const tcpPath = useMemo<[number, number, number][]>(
    () =>
      runData?.log.steps.map((s) =>
        pose ? s.true_world_se3_cam.translation : s.true_world_se3_tcp.translation,
      ) ?? [],
    [runData, pose],
  );
  const startPose = runData?.log.steps[0]?.true_world_se3_cam;

  const laserProfile = step?.profile_3d_world_m ?? [];
  const normalArrow = useMemo<[number, number, number][]>(() => {
    if (!step?.estimated_normal_world || laserProfile.length === 0) return [];
    const mid = laserProfile[Math.floor(laserProfile.length / 2)]!;
    const n = step.estimated_normal_world;
    return [mid, [mid[0] + n[0] * 0.06, mid[1] + n[1] * 0.06, mid[2] + n[2] * 0.06]];
  }, [step, laserProfile]);

  if (!runData || !step) {
    return (
      <div className="grid h-full w-full place-items-center bg-ground text-xs text-fg-muted">
        Waiting for UR5e cell telemetry…
      </div>
    );
  }

  const tc = runData.table_centre_world_m;

  return (
    <SceneColorsProvider colors={{}}>
      <div className="flex h-full w-full flex-col bg-surface">
        <div className="flex h-9 shrink-0 items-center justify-between gap-2 overflow-hidden border-b border-line px-2.5 text-xs">
          <span className="font-semibold whitespace-nowrap text-fg">3D scene</span>
          <span className="truncate text-[11px] text-fg-muted">
            Drag to orbit. Click a camera frustum to view through it.
          </span>
        </div>
        <div className="relative min-h-0 flex-1 bg-ground">
        <SceneCanvas
          className="h-full w-full"
          up={[0, 0, 1]}
          // Frame the whole cell: robot base (origin), the arm, the table and the workpiece.
          eye={[tc[0] * 0.5 + 0.85, tc[1] * 0.5 - 1.05, tc[2] + 0.85]}
          target={[tc[0] * 0.5, tc[1] * 0.5, tc[2] + 0.2]}
          grid={1.4}
          label="UR5e visual guidance cell"
        >
          <FrameAxes size={0.08} />

          {/* Worktable surface */}
          <mesh position={[tc[0], tc[1], tc[2] - 0.012]}>
            <boxGeometry args={[0.42, 0.34, 0.024]} />
            <meshStandardMaterial color="#1e293b" metalness={0.15} roughness={0.8} />
          </mesh>

          {/* True workpiece contour at current simulated time */}
          {contourLocal.length >= 2 && (
            <group
              position={step.true_world_se3_object.translation}
              quaternion={step.true_world_se3_object.rotation}
            >
              <Line points={contourLocal} color={TARGET_COLOR} lineWidth={2.8} />
            </group>
          )}

          {/* Where the tool should be right now: the closest point on the target path */}
          {!pose && targetPoint && (
            <mesh position={targetPoint}>
              <sphereGeometry args={[0.008, 16, 16]} />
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
          {normalArrow.length === 2 && (
            <Line points={normalArrow} color="#a855f7" lineWidth={2.6} />
          )}

          {/* Object frame axes */}
          <group
            position={step.true_world_se3_object.translation}
            quaternion={step.true_world_se3_object.rotation}
          >
            <FrameAxes size={0.045} />
          </group>

          {/* Articulated UR5e kinematic links */}
          {joints && joints.length >= 2 && (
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
          )}

          {/* Path the tool has actually travelled so far */}
          <TravelledTrail points={tcpPath} upTo={stepIndex} />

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

          {/* TCP frame */}
          <group
            position={step.true_world_se3_tcp.translation}
            quaternion={step.true_world_se3_tcp.rotation}
          >
            <FrameAxes size={0.05} />
          </group>

          {/* Eye-in-hand camera frustum */}
          <group
            position={step.true_world_se3_cam.translation}
            quaternion={step.true_world_se3_cam.rotation}
          >
            <FrameAxes size={0.03} />
            {runData.eih_border_rays_z1.length >= 12 && (
              <CameraFrustum
                borderRays={runData.eih_border_rays_z1}
                depth={0.34}
                active={activeCamera === "eih"}
                onSelect={() => setActiveCamera("eih")}
              />
            )}
          </group>

          {/* External overhead camera frustum */}
          <group
            position={runData.external_camera_pose.translation}
            quaternion={runData.external_camera_pose.rotation}
          >
            <FrameAxes size={0.035} />
            {runData.ext_border_rays_z1.length >= 12 && (
              <CameraFrustum
                borderRays={runData.ext_border_rays_z1}
                depth={0.68}
                active={activeCamera === "ext"}
                onSelect={() => setActiveCamera("ext")}
              />
            )}
          </group>
        </SceneCanvas>

        <StalePill />
        <div className="pointer-events-none absolute bottom-2 left-2 flex max-w-[calc(100%-1rem)] flex-col gap-1 rounded-control border border-line bg-surface/85 px-2 py-1.5 text-[11px] text-fg backdrop-blur-xs">
          <LegendRow color={TARGET_COLOR} label={pose ? "Part outline" : "Target path (to follow)"} />
          <LegendRow
            color={TRAVELLED_COLOR}
            label={pose ? "Camera path (so far)" : "Travelled path (so far)"}
          />
          {pose ? (
            <>
              <LegendRow color={TARGET_POINT_COLOR} label="Goal camera pose (ghost frustum + axes)" />
              <LegendRow color={START_COLOR} dot label="Start pose" />
            </>
          ) : (
            <LegendRow color={TARGET_POINT_COLOR} dot label="Target point (nearest now)" />
          )}
          {laserProfile.length >= 2 && (
            <LegendRow color="#ef4444" label="Laser stripe" />
          )}
          {normalArrow.length === 2 && <LegendRow color="#a855f7" label="Surface normal" />}
          <div className="mt-0.5 flex items-center gap-1.5 border-t border-line/60 pt-1 font-mono">
            <span
              className="inline-block size-2 shrink-0 rounded-full"
              style={{ backgroundColor: statusHex(step.command.status) }}
            />
            {pose ? (
              <span>
                to goal {step.error.pose_pos_mm.toFixed(2)} mm · {step.error.pose_rot_deg.toFixed(2)}° ·{" "}
                {step.command.status}
              </span>
            ) : (
              <span>
                error {step.error.cross_track_mm >= 0 ? "+" : "−"}
                {Math.abs(step.error.cross_track_mm).toFixed(2)} mm · yaw{" "}
                {step.error.yaw_deg >= 0 ? "+" : "−"}
                {Math.abs(step.error.yaw_deg).toFixed(1)}° · {step.command.status}
              </span>
            )}
          </div>
        </div>
        </div>
      </div>
    </SceneColorsProvider>
  );
}
