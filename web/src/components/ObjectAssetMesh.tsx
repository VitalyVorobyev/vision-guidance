/**
 * G7 object following in the 3D view: the real workpiece (full-resolution GLB) on its carrier
 * platform at the true pose, a wireframe ghost of the tracker's estimated pose coloured by
 * track state, and the commanded goal camera. Truth and estimate are drawn differently on
 * purpose: the solid mesh is where the object is, the ghost is where the filter thinks it is.
 *
 * Every per-step change (visibility, colour) is applied in `useFrame` from the playhead, like
 * the frame tree's poses, so playback does not re-render React.
 */

import { useEffect, useMemo, useRef, useState } from "react";
import { useFrame, useThree } from "@react-three/fiber";
import { Line } from "@react-three/drei";
import * as THREE from "three";
import { CameraFrustum, FrameAxes, type PlayheadSource } from "@vitavision/three-react";
import { cachedMeshLoader } from "../lib/meshCache";
import { albedoColour } from "../lib/cellScene";
import { TRACK_PHASE_COLOUR, polylineSegments, trackPhase } from "../lib/objectFollow";
import { instanceTint } from "../lib/g7Story";
import type { ObjectAssetWire, ObjectInstanceWire, RunResponse } from "../types/api";

/** Tracking edges while the mesh loads or when it cannot be loaded. */
const FALLBACK_EDGE_COLOUR = "#cbd5e1";
/** The goal camera (same colour as the G1 goal ghost). */
export const GOAL_COLOUR = "#a3e635";

/** The display GLB of `url`, or its load state. */
function useWorkpieceMesh(url: string): { mesh: THREE.Object3D | null; failed: boolean } {
  const [state, setState] = useState<{ url: string; mesh: THREE.Object3D | null; failed: boolean }>({
    url,
    mesh: null,
    failed: false,
  });
  const invalidate = useThree((s) => s.invalidate);
  useEffect(() => {
    let cancelled = false;
    cachedMeshLoader.load(url).then(
      (mesh) => {
        if (cancelled) return;
        mesh.traverse((o) => {
          if ((o as THREE.Mesh).isMesh) {
            o.castShadow = true;
            o.receiveShadow = true;
          }
        });
        setState({ url, mesh, failed: false });
        invalidate();
      },
      () => {
        if (!cancelled) setState({ url, mesh: null, failed: true });
      },
    );
    return () => {
      cancelled = true;
    };
  }, [url, invalidate]);
  return state.url === url ? state : { mesh: null, failed: false };
}

/**
 * The carrier slab: top face at object z = 0, down to z = -thickness. Moves with the object.
 * Under it, the stage post down to the tabletop (`stand_mm`; display only — the camera
 * renderer omits it, and from the wrist camera it is hidden under the slab).
 */
function Platform({ asset }: { asset: ObjectAssetWire }) {
  const p = asset.platform;
  const t = p.thickness_mm / 1000;
  const stand = (asset.stand_mm ?? 0) / 1000;
  const postRadius = Math.min(p.half_x_mm, p.half_y_mm) / 1000 / 3;
  const colour = useMemo(() => albedoColour(p.albedo, false), [p.albedo]);
  return (
    <group>
      <mesh position={[0, 0, -t / 2]} castShadow receiveShadow>
        <boxGeometry args={[(2 * p.half_x_mm) / 1000, (2 * p.half_y_mm) / 1000, t]} />
        {/* Back faces into the shadow map: no self-shadow stripes on the slab's sides. */}
        <meshStandardMaterial color={colour} roughness={0.8} metalness={0.05} shadowSide={THREE.BackSide} />
      </mesh>
      {stand > 0.001 && (
        // Cylinder axis is Y in three.js; the object frame is Z-up.
        <mesh position={[0, 0, -t - stand / 2]} rotation={[Math.PI / 2, 0, 0]} castShadow>
          <cylinderGeometry args={[postRadius, postRadius * 1.15, stand, 32]} />
          <meshStandardMaterial color="#3a3f45" roughness={0.45} metalness={0.6} />
        </mesh>
      )}
    </group>
  );
}

/** The target's carrier plate outlined on its top face (pink: nothing else in the scene is): where the robot should go. */
export const TARGET_MARK_COLOUR = "#f472b6";
function TargetMark({ asset }: { asset: ObjectAssetWire }) {
  const { half_x_mm: x, half_y_mm: y } = asset.platform;
  const pts = useMemo(
    () => [[-x, -y], [x, -y], [x, y], [-x, y], [-x, -y]].map(([a, b]) => [a! / 1000, b! / 1000, 0.0008] as [number, number, number]),
    [x, y],
  );
  return <Line points={pts} color={TARGET_MARK_COLOUR} lineWidth={1.6} transparent opacity={0.85} />;
}

/**
 * The workpiece in its object frame (place inside the true object frame): the GLB at
 * `object_se3_glb` on its platform; the tracking edges while the GLB loads or if it fails.
 * `marked`: outline the platform, so the true target stands out among distractors.
 */
export function ObjectAssetMesh({
  asset,
  marked,
  onLoadError,
}: {
  asset: ObjectAssetWire;
  marked?: boolean;
  onLoadError?: (failed: boolean) => void;
}) {
  const { mesh, failed } = useWorkpieceMesh(asset.glb_url);
  const segments = useMemo(() => polylineSegments(asset.tracking_edges_obj_m), [asset]);
  useEffect(() => onLoadError?.(failed), [failed, onLoadError]);
  const g = asset.object_se3_glb;
  return (
    <group>
      <Platform asset={asset} />
      {marked && <TargetMark asset={asset} />}
      {mesh ? (
        <group position={g.translation} quaternion={g.rotation}>
          <primitive object={mesh} />
        </group>
      ) : (
        segments.length >= 2 && <Line points={segments} segments color={FALLBACK_EDGE_COLOUR} lineWidth={1.6} />
      )}
    </group>
  );
}

/** A copy of `mesh` with its finish scaled by `factor` (the cached original stays as loaded). */
function tinted(mesh: THREE.Object3D, factor: number): THREE.Object3D {
  const copy = mesh.clone(true);
  copy.traverse((o) => {
    const m = o as THREE.Mesh;
    if (!m.isMesh) return;
    const tint = (mat: THREE.Material) => {
      const c = mat.clone() as THREE.MeshStandardMaterial;
      c.color?.multiplyScalar(factor);
      return c;
    };
    m.material = Array.isArray(m.material) ? m.material.map(tint) : tint(m.material);
  });
  return copy;
}

/**
 * A distractor of a cluttered scene (place in the world frame): the instance's GLB at its
 * static pose, scaled and with its finish scaled (`instanceTint`: muted, the brighter twin
 * brighter than the target), on a plate like the target's. Without its GLB: the tracking edges
 * when it is the target's own geometry, else a plain block.
 */
export function InstanceMesh({ asset, inst }: { asset: ObjectAssetWire; inst: ObjectInstanceWire }) {
  const { mesh } = useWorkpieceMesh(inst.glb_url);
  const factor = instanceTint(inst.albedo_scale);
  const shown = useMemo(() => (mesh ? tinted(mesh, factor) : null), [mesh, factor]);
  const segments = useMemo(() => polylineSegments(asset.tracking_edges_obj_m), [asset]);
  const g = asset.object_se3_glb;
  const iso = inst.world_se3_object;
  return (
    <group position={iso.translation} quaternion={iso.rotation}>
      <Platform asset={asset} />
      <group scale={inst.scale}>
        {shown ? (
          <group position={g.translation} quaternion={g.rotation}>
            <primitive object={shown} />
          </group>
        ) : inst.asset_id === asset.asset_id && segments.length >= 2 ? (
          <Line points={segments} segments color={FALLBACK_EDGE_COLOUR} lineWidth={1.6} />
        ) : (
          <mesh position={[0, 0, 0.015]}>
            <boxGeometry args={[0.07, 0.07, 0.03]} />
            <meshStandardMaterial color="#64748b" roughness={0.7} />
          </mesh>
        )}
      </group>
    </group>
  );
}

/** Line2-like object as drei's `Line` hands it out: only the material colour is touched. */
type LineRef = { material: { color: THREE.Color } } | null;

/**
 * The estimated pose: the model's tracking edges as a wireframe ghost (place inside the
 * estimate frame), coloured by the track state at the playhead and hidden on steps without an
 * estimate (before lock-on).
 */
export function EstimateGhost({
  run,
  asset,
  visible,
  playhead,
}: {
  run: RunResponse;
  asset: ObjectAssetWire;
  visible: readonly boolean[];
  playhead: PlayheadSource;
}) {
  const segments = useMemo(() => polylineSegments(asset.tracking_edges_obj_m), [asset]);
  const colours = useMemo(
    () => run.log.steps.map((s) => new THREE.Color(TRACK_PHASE_COLOUR[trackPhase(s)])),
    [run],
  );
  const group = useRef<THREE.Group>(null);
  const line = useRef<LineRef>(null);
  const shown = useRef(-1);
  useFrame(() => {
    const k = Math.max(0, Math.min(colours.length - 1, Math.round(playhead.get())));
    if (k === shown.current || !group.current) return;
    shown.current = k;
    group.current.visible = visible[k] ?? false;
    line.current?.material.color.copy(colours[k]!);
  });
  if (segments.length < 2) return null;
  return (
    <group ref={group} visible={false}>
      <Line ref={line as never} points={segments} segments color={TRACK_PHASE_COLOUR.tracked} lineWidth={1.4} depthTest={false} transparent opacity={0.85} renderOrder={2} />
    </group>
  );
}

/** The commanded goal camera (place inside the goal frame); hidden on steps without a goal. */
export function GoalCameraMarker({
  visible,
  playhead,
  borderRays,
}: {
  visible: readonly boolean[];
  playhead: PlayheadSource;
  borderRays: number[];
}) {
  const group = useRef<THREE.Group>(null);
  const shown = useRef(-1);
  useFrame(() => {
    const k = Math.max(0, Math.min(visible.length - 1, Math.round(playhead.get())));
    if (k === shown.current || !group.current) return;
    shown.current = k;
    group.current.visible = visible[k] ?? false;
  });
  return (
    <group ref={group} visible={false}>
      <FrameAxes size={0.035} />
      {borderRays.length >= 12 && (
        <CameraFrustum borderRays={borderRays} depth={0.08} active={false} onSelect={() => undefined} />
      )}
      <mesh>
        <sphereGeometry args={[0.005, 12, 12]} />
        <meshBasicMaterial color={GOAL_COLOUR} />
      </mesh>
    </group>
  );
}
