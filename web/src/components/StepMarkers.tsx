/**
 * Per-step markers of the contour, laser and pose-reach families: the nearest target point,
 * the laser profile with its sheet and surface normal, the trailing torch and the travelled
 * path. Only this component (and the status line) re-renders during playback.
 */

import { useMemo } from "react";
import * as THREE from "three";
import { Line } from "@react-three/drei";
import { runConfig } from "../lib/runFamily";
import { useGuidanceStore } from "../store/useGuidanceStore";
import type { Isometry3Json, RunResponse } from "../types/api";
import { ProgressiveLine } from "./SceneParts";

export const TRAVELLED_COLOR = "#f59e0b"; // path the tool has actually travelled
export const TARGET_POINT_COLOR = "#a3e635"; // where on the target the tool should be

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

/** The few things that are a function of the step and not of a frame. */
export function StepMarkers({ run, tcpPath }: { run: RunResponse; tcpPath: [number, number, number][] }) {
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
    const cfg = runConfig(run) as { laser?: { control?: { tool_lookahead_m?: number } } };
    const v = cfg.laser?.control?.tool_lookahead_m;
    return typeof v === "number" && Number.isFinite(v) && v > 0.001 ? v : 0;
  }, [run]);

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
      <ProgressiveLine points={tcpPath} upTo={stepIndex} color={TRAVELLED_COLOR} />
    </>
  );
}
