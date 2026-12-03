import { useMemo } from "react";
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
  const va = new THREE.Vector3(...a);
  const vb = new THREE.Vector3(...b);
  const diff = new THREE.Vector3().subVectors(vb, va);
  const len = diff.length();
  if (len < 1e-4) return null;
  const mid = new THREE.Vector3().addVectors(va, vb).multiplyScalar(0.5);
  const quat = new THREE.Quaternion().setFromUnitVectors(
    new THREE.Vector3(0, 1, 0),
    diff.clone().normalize(),
  );
  return (
    <mesh position={[mid.x, mid.y, mid.z]} quaternion={quat}>
      <cylinderGeometry args={[radius, radius, len, 14]} />
      <meshStandardMaterial color={color} metalness={0.45} roughness={0.35} />
    </mesh>
  );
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

  const tcpTrail = useMemo<[number, number, number][]>(() => {
    if (!runData) return [];
    const slice = runData.log.steps.slice(0, stepIndex + 1);
    return slice.map((s) => s.true_world_se3_tcp.translation);
  }, [runData, stepIndex]);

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
      <div className="relative h-full w-full bg-ground">
        <SceneCanvas
          className="h-full w-full"
          up={[0, 0, 1]}
          eye={[tc[0] + 0.72, tc[1] - 0.72, tc[2] + 0.62]}
          target={[tc[0] * 0.65, tc[1] * 0.65, tc[2] + 0.16]}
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
          {trueContourPts.length >= 2 && (
            <Line points={trueContourPts} color="#22d3ee" lineWidth={2.2} />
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

          {/* Executed TCP trajectory trail */}
          {tcpTrail.length >= 2 && (
            <Line
              points={tcpTrail}
              color={statusHex(step.command.status)}
              lineWidth={2.5}
            />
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

        <div className="pointer-events-none absolute top-2.5 left-2.5 flex flex-wrap items-center gap-2 rounded-control border border-line bg-surface/85 px-2 py-1 text-[11px] text-fg backdrop-blur-xs">
          <span className="inline-block size-2 rounded-full bg-cyan-400" />
          <span>True Contour</span>
          <span
            className="ml-1 inline-block size-2 rounded-full"
            style={{ backgroundColor: statusHex(step.command.status) }}
          />
          <span>TCP Trail</span>
          {laserProfile.length >= 2 && (
            <>
              <span className="ml-1 inline-block size-2 rounded-full bg-red-500" />
              <span>Laser 3D</span>
              <span className="ml-1 inline-block size-2 rounded-full bg-purple-500" />
              <span>Normal</span>
            </>
          )}
        </div>
      </div>
    </SceneColorsProvider>
  );
}
