/** The robot in the 3D views: its link meshes, or a fallback drawn from primitives. */

import { useCallback, useMemo, useRef } from "react";
import { useFrame } from "@react-three/fiber";
import * as THREE from "three";
import { Robot } from "@vitavision/three-react";
import { SlowFrameDetector } from "../lib/frameRateGuard";
import { cachedMeshLoader } from "../lib/meshCache";
import { meshUrl } from "../lib/robotScene";
import { useCellStore } from "../store/useCellStore";
import { useGuidanceStore } from "../store/useGuidanceStore";
import type { RobotInfo, RunResponse } from "../types/api";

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
 * The robot's link meshes on the link frames of the enclosing `FrameTree`. Reports a mesh that
 * does not load, and (unless `guardFrameRate` is off) a view that stays too slow with them.
 */
export function RobotMeshes({ info, guardFrameRate, lit }: { info: RobotInfo; guardFrameRate: boolean; lit: boolean }) {
  const report = useCellStore((s) => s.reportMeshes);
  const visuals = useMemo(() => info.visuals.map(({ link, mesh }) => ({ link, mesh })), [info]);
  const resolve = useCallback((meshPath: string) => meshUrl(info, meshPath), [info]);
  const loaded = useRef(false);
  const detector = useRef(new SlowFrameDetector());
  const onLoaded = useCallback(
    (failed: { link: string; error: string }[]) => {
      if (failed.length > 0) {
        console.warn("Robot meshes that did not load", failed);
        report(info, { loadError: failed.map((f) => f.link).join(", ") });
      } else {
        loaded.current = true;
      }
    },
    [report, info],
  );
  useFrame((_, deltaS) => {
    if (!guardFrameRate || !loaded.current) return;
    const slowMs = detector.current.push(deltaS * 1000);
    if (slowMs !== null) report(info, { slowFrameMs: slowMs });
  });
  // Lit: the robot in its own colours, casting no shadow: the tier B camera images contain no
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
export function PrimitiveArm({ run }: { run: RunResponse }) {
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
