/**
 * G7 in the 3D view, detect → track → follow (place inside the run's `FrameTree`):
 *
 * - detect: for a moment after each detection, its rejected hypotheses as faint wireframes and
 *   the winner's fit; an ambiguous detection in violet, with no winner;
 * - track: the true part (solid) and the estimate (wireframe), their paths, the estimate's 3σ
 *   position ellipsoid (drawn ×`SIGMA_SCALE`), and the occluder while it blocks the view;
 * - follow: the commanded goal camera, the camera-to-goal error (drawn ×`ERROR_SCALE`) and,
 *   once run, the same seed's camera path with feedforward the other way.
 *
 * Cluttered scenes (ADR 0017) add the distractors, the true target outlined, a "survey" tag on
 * the camera while it looks down at the table, and the other proposal source's camera path.
 * A static-camera run (G8, ADR 0018) guides the tool, not the camera: the goal is a tool frame,
 * the error runs from the true tool frame, and the plate the robot holds is drawn on its flange.
 *
 * Truth is solid, estimates are wireframes or ghosts. Per-step changes are applied in
 * `useFrame` from the playhead, so playback does not re-render React (the trails and the
 * detection ghosts, which change rarely, are the exception).
 */

import { type ReactNode, type RefObject, useMemo, useRef } from "react";
import { useFrame } from "@react-three/fiber";
import { Html, Line } from "@react-three/drei";
import * as THREE from "three";
import { AtFrame } from "@vitavision/three-react";
import { runConfig, taskOf } from "../lib/runFamily";
import { CAMERA_FRAME, EST_OBJECT_FRAME, GOAL_FRAME, OBJECT_FRAME, WORLD, type BakedRun, toolFrame } from "../lib/robotScene";
import {
  TRACK_PHASE_COLOUR,
  feedforwardCounterpart,
  isStaticCamera,
  occluderWindow,
  polylineSegments,
  sceneCounterpart,
  trackPhase,
} from "../lib/objectFollow";
import {
  ERROR_SCALE,
  SIGMA_SCALE,
  type Vec3,
  applyIso,
  latestDetection,
  occluderCorners,
  posePath,
  sceneSourceLabel,
  scaledEnd,
  shownDetection,
  shownScene,
  sigmaRadii,
} from "../lib/g7Story";
import { CANDIDATE_COLOUR } from "../lib/frameOverlay";
import { useRobotInfo } from "../store/useCellStore";
import { useGuidanceStore } from "../store/useGuidanceStore";
import type { ObjectAssetWire, RunResponse } from "../types/api";
import { EstimateGhost, GOAL_COLOUR, GoalCameraMarker, InstanceMesh, ObjectAssetMesh, TARGET_MARK_COLOUR } from "./ObjectAssetMesh";
import { LegendRow, PLAYHEAD, ProgressiveLine, playheadStep } from "./SceneParts";
import { TRAVELLED_COLOR } from "./StepMarkers";

type TagPortal = RefObject<HTMLElement>;

const TRUE_PATH_COLOUR = "#e7e5e4";
const OCCLUDER_COLOUR = "#0f172a";
/** Depth of the occluder pane in the camera's view (m): near the lens, where it blocks the view. */
const OCCLUDER_DEPTH_M = 0.08;
const GHOST_PATH_COLOUR = "#fb7185";
const TWIN_PATH_COLOUR = "#fb923c";
/** G8: the plate held on the flange. */
const PLATE_COLOUR = "#cbd5e1";

/** Where the paths are drawn on the part: above its top, so the part does not hide them. */
function pathPoint(asset: ObjectAssetWire): Vec3 {
  return [0, 0, 2 * asset.center_obj_m[2] + 0.006];
}

/** True (solid) and estimated (dashed) paths of the part, up to the playhead. */
function ObjectPaths({ run, asset }: { run: RunResponse; asset: ObjectAssetWire }) {
  const stepIndex = useGuidanceStore((s) => s.stepIndex);
  const { truth, est } = useMemo(() => {
    const p = pathPoint(asset);
    const steps = run.log.steps;
    return {
      truth: posePath(steps.map((s) => s.true_world_se3_object), p),
      est: posePath(steps.map((s) => s.object_pose?.est_world_se3_object), p),
    };
  }, [run, asset]);
  return (
    <>
      {truth && <ProgressiveLine points={truth.points} upTo={stepIndex - truth.first} color={TRUE_PATH_COLOUR} lineWidth={1.6} />}
      {est && (
        <ProgressiveLine points={est.points} upTo={stepIndex - est.first} color={TRACK_PHASE_COLOUR.tracked} lineWidth={1.6} dashed />
      )}
    </>
  );
}

/** The estimate's 3σ position ellipsoid at its model centre, world-axis aligned, coloured by track state. */
function SigmaEllipsoid({ run, asset }: { run: RunResponse; asset: ObjectAssetWire }) {
  const per = useMemo(
    () =>
      run.log.steps.map((s) => {
        const op = s.object_pose;
        const est = op?.est_world_se3_object;
        const sg = op?.est_sigma_mm_deg;
        if (!est || !sg) return null;
        return {
          at: applyIso(est, asset.center_obj_m as Vec3),
          radii: sigmaRadii(sg),
          colour: new THREE.Color(TRACK_PHASE_COLOUR[trackPhase(s)]),
        };
      }),
    [run, asset],
  );
  const group = useRef<THREE.Group>(null);
  const shell = useRef<THREE.MeshBasicMaterial>(null);
  const wire = useRef<THREE.MeshBasicMaterial>(null);
  const shown = useRef(-1);
  useFrame(() => {
    const k = playheadStep(per.length);
    if (k === shown.current || !group.current) return;
    shown.current = k;
    const p = per[k];
    group.current.visible = p != null;
    if (!p) return;
    group.current.position.set(...p.at);
    group.current.scale.set(...p.radii);
    shell.current?.color.copy(p.colour);
    wire.current?.color.copy(p.colour);
  });
  return (
    <group ref={group} visible={false} renderOrder={3}>
      <mesh renderOrder={3}>
        <sphereGeometry args={[1, 32, 16]} />
        <meshBasicMaterial ref={shell} transparent opacity={0.16} depthTest={false} depthWrite={false} />
      </mesh>
      <mesh renderOrder={3}>
        <sphereGeometry args={[1, 12, 6]} />
        <meshBasicMaterial ref={wire} wireframe transparent opacity={0.45} depthTest={false} depthWrite={false} />
      </mesh>
    </group>
  );
}

/**
 * Camera to commanded goal camera, drawn `ERROR_SCALE` times longer, from the true camera. G8:
 * the true tool frame (tool link · `tool0_se3_tool`) to the commanded goal tool frame.
 */
function ErrorArrow({ run }: { run: RunResponse }) {
  const per = useMemo(() => {
    const tool = run.object_follow?.static_guide?.tool0_se3_tool;
    return run.log.steps.map((s) => {
      const op = s.object_pose;
      const goal = (tool ? op?.static_view?.goal_world_se3_tool : null)?.translation ?? op?.goal_world_se3_cam?.translation;
      // The logged true TCP of a static-camera run is the tool link.
      const from: Vec3 = tool ? applyIso(s.true_world_se3_tcp, tool.translation) : s.true_world_se3_cam.translation;
      return goal ? { from, to: scaledEnd(from, goal) } : null;
    });
  }, [run]);
  const arrow = useMemo(() => new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 0.01, GOAL_COLOUR), []);
  const shown = useRef(-1);
  const dir = useRef(new THREE.Vector3());
  useFrame(() => {
    const k = playheadStep(per.length);
    if (k === shown.current) return;
    shown.current = k;
    const p = per[k];
    const d = dir.current;
    if (p) d.set(p.to[0] - p.from[0], p.to[1] - p.from[1], p.to[2] - p.from[2]);
    const len = p ? d.length() : 0;
    arrow.visible = len > 1e-4;
    if (!p || !arrow.visible) return;
    arrow.position.set(p.from[0], p.from[1], p.from[2]);
    arrow.setDirection(d.divideScalar(len));
    const head = Math.min(0.012, 0.35 * len);
    arrow.setLength(len, head, head * 0.55);
  });
  return <primitive object={arrow} />;
}

/** The occluder as a dark pane on the lens (camera frame), while it covers the image. */
function OccluderPane({ run, borderRays }: { run: RunResponse; borderRays: number[] }) {
  const o = taskOf(runConfig(run), "part_following")?.occluder;
  const win = occluderWindow(run);
  const geom = useMemo(() => {
    if (!o) return null;
    const c = occluderCorners(borderRays, o.rect_frac, OCCLUDER_DEPTH_M);
    const g = new THREE.BufferGeometry();
    const [a, b, cc, d] = c as [Vec3, Vec3, Vec3, Vec3];
    g.setAttribute("position", new THREE.Float32BufferAttribute([...a, ...b, ...cc, ...a, ...cc, ...d], 3));
    return { g, outline: [a, b, cc, d, a] };
  }, [o, borderRays]);
  const visible = useMemo(
    () => run.log.steps.map((s) => win != null && s.sim_time_s >= win[0] && s.sim_time_s <= win[1]),
    [run, win],
  );
  const group = useRef<THREE.Group>(null);
  useFrame(() => {
    if (group.current) group.current.visible = visible[playheadStep(visible.length)] ?? false;
  });
  if (!geom) return null;
  return (
    <group ref={group} visible={false}>
      <mesh geometry={geom.g}>
        <meshBasicMaterial color={OCCLUDER_COLOUR} transparent opacity={0.8} side={THREE.DoubleSide} />
      </mesh>
      <Line points={geom.outline} color="#94a3b8" lineWidth={1.2} />
    </group>
  );
}

/**
 * G8: the plate the robot holds on its flange, a thin box at `tool0_se3_plate` (place inside
 * the tool link's frame). It is what hides the part from the static camera at the end.
 */
function HeldPlate({ run }: { run: RunResponse }) {
  const sg = run.object_follow?.static_guide;
  const half = sg?.plate_half_extents_mm;
  const pose = sg?.tool0_se3_plate;
  const size = useMemo(() => (half ? (half.map((h) => (2 * h) / 1000) as Vec3) : null), [half]);
  const edges = useMemo(() => (size ? new THREE.EdgesGeometry(new THREE.BoxGeometry(...size)) : null), [size]);
  if (!size || !pose || !edges) return null;
  return (
    <group position={pose.translation} quaternion={pose.rotation}>
      <mesh>
        <boxGeometry args={size} />
        <meshStandardMaterial color={PLATE_COLOUR} metalness={0.2} roughness={0.55} />
      </mesh>
      <lineSegments geometry={edges}>
        <lineBasicMaterial color="#475569" />
      </lineSegments>
    </group>
  );
}

/** Label next to a 3D point (DOM in `portal`, a stable overlay over the canvas), non-interactive. */
function Tag({ at, colour, portal, children }: { at: Vec3; colour: string; portal: TagPortal; children: ReactNode }) {
  return (
    <Html position={at} center portal={portal} zIndexRange={[20, 0]} style={{ pointerEvents: "none" }}>
      <span
        className="rounded-sm bg-black/60 px-1 py-px font-mono text-[10px] whitespace-nowrap text-white"
        style={{ borderLeft: `2px solid ${colour}` }}
      >
        {children}
      </span>
    </Html>
  );
}

/**
 * The detection on screen: its hypotheses at their poses. Unambiguous: the winner is the
 * estimate (the ghost), tagged with its fit; the others are faint. Ambiguous: every
 * hypothesis in violet and no winner. Each hypothesis's fit is written in the wrist image.
 */
function DetectionGhosts({ run, asset, portal }: { run: RunResponse; asset: ObjectAssetWire; portal: TagPortal }) {
  const steps = run.log.steps;
  const latest = useMemo(() => latestDetection(steps), [steps]);
  const d = useGuidanceStore((s) => shownDetection(steps, latest, Math.min(s.stepIndex, steps.length - 1)));
  const segments = useMemo(() => polylineSegments(asset.tracking_edges_obj_m), [asset]);
  const ev = d >= 0 ? steps[d]!.object_pose?.detect : null;
  const best = ev?.candidates[0];
  if (!ev || !best || segments.length < 2) return null;
  const colour = ev.ambiguous ? TRACK_PHASE_COLOUR.ambiguous : CANDIDATE_COLOUR;
  return (
    <>
      {ev.candidates.map((c, rank) =>
        !ev.ambiguous && rank === 0 ? null : (
          <group key={rank} position={c.est_world_se3_object.translation} quaternion={c.est_world_se3_object.rotation}>
            <Line points={segments} segments color={colour} lineWidth={1.4} transparent opacity={0.9} depthTest={false} renderOrder={2} />
          </group>
        ),
      )}
      <Tag
        at={applyIso(best.est_world_se3_object, [0, 0, 2 * asset.center_obj_m[2] + 0.02])}
        colour={ev.ambiguous ? colour : TRACK_PHASE_COLOUR.tracked}
        portal={portal}
      >
        {ev.ambiguous
          ? ev.refusal === "second_part"
            ? "ambiguous · two equal parts"
            : `ambiguous · ${ev.candidates.length} hypotheses`
          : `detected · fit ${(best.inlier_ratio * 100).toFixed(0)} % · ${ev.candidates.length - 1} rejected`}
      </Tag>
    </>
  );
}

/** While the survey frame is held: the camera is looking down at the table, and who proposes regions. */
function SurveyTag({ run, portal }: { run: RunResponse; portal: TagPortal }) {
  const steps = run.log.steps;
  const d = useGuidanceStore((s) => shownScene(steps, Math.min(s.stepIndex, steps.length - 1)));
  const rec = d >= 0 ? steps[d]!.object_pose?.scene : undefined;
  if (!rec) return null;
  const h = taskOf(runConfig(run), "part_following")?.scene?.survey_height_m;
  return (
    <Tag at={[0, 0, 0.3]} colour={TRACK_PHASE_COLOUR.detecting} portal={portal}>
      {`survey${h ? ` · looking down from ${h.toFixed(2)} m` : ""} · ${sceneSourceLabel(rec)}`}
    </Tag>
  );
}

/** The other cluttered showcase's camera path (same seed), once that run exists. */
function SceneTwinGhost({ run }: { run: RunResponse }) {
  const history = useGuidanceStore((s) => s.followHistory);
  const other = sceneCounterpart(history, run)?.record;
  if (!other || other.camPath.length < 2) return null;
  return <Line points={other.camPath} color={TWIN_PATH_COLOUR} lineWidth={1.4} dashed dashSize={0.006} gapSize={0.004} transparent opacity={0.85} />;
}

/** The same seed's camera path with feedforward the other way, once that run exists. */
function FeedforwardGhost({ run }: { run: RunResponse }) {
  const history = useGuidanceStore((s) => s.followHistory);
  const other = feedforwardCounterpart(history, run);
  if (!other || other.camPath.length < 2) return null;
  return <Line points={other.camPath} color={GHOST_PATH_COLOUR} lineWidth={1.4} dashed dashSize={0.006} gapSize={0.004} transparent opacity={0.8} />;
}

export function G7SceneLayer({
  run,
  asset,
  baked,
  borderRays,
  tagPortal,
}: {
  run: RunResponse;
  asset: ObjectAssetWire;
  baked: BakedRun;
  borderRays: number[];
  /** An empty element over the canvas for the DOM labels (React never renders into it). */
  tagPortal: TagPortal;
}) {
  const track = baked.objectTrack;
  const clutter = run.object_follow?.scene != null;
  const staticCam = isStaticCamera(run);
  const flange = toolFrame(useRobotInfo(run.cell?.id), baked);
  return (
    <>
      {/* Truth: the real workpiece (full mesh) on its platform */}
      <AtFrame name={OBJECT_FRAME}>
        <ObjectAssetMesh asset={asset} marked={clutter} />
      </AtFrame>
      {/* Distractors of a cluttered scene: static, on plates like the target's */}
      {clutter && (
        <AtFrame name={WORLD}>
          {asset.extra_instances?.map((inst) => <InstanceMesh key={inst.label} asset={asset} inst={inst} />)}
        </AtFrame>
      )}
      {/* Estimate: the tracker's wireframe ghost, coloured by track state */}
      {track && (
        <AtFrame name={EST_OBJECT_FRAME}>
          <EstimateGhost run={run} asset={asset} visible={track.est} playhead={PLAYHEAD} />
        </AtFrame>
      )}
      {/* Goal: of the wrist camera (G7, with its frustum) or of the tool frame (G8, axes only) */}
      {track && (
        <AtFrame name={GOAL_FRAME}>
          <GoalCameraMarker visible={track.goal} playhead={PLAYHEAD} borderRays={staticCam ? [] : borderRays} />
        </AtFrame>
      )}
      {staticCam && (
        <AtFrame name={flange}>
          <HeldPlate run={run} />
        </AtFrame>
      )}
      <AtFrame name={CAMERA_FRAME}>
        <OccluderPane run={run} borderRays={borderRays} />
        {clutter && <SurveyTag run={run} portal={tagPortal} />}
      </AtFrame>
      <ObjectPaths run={run} asset={asset} />
      <SigmaEllipsoid run={run} asset={asset} />
      <ErrorArrow run={run} />
      <DetectionGhosts run={run} asset={asset} portal={tagPortal} />
      <FeedforwardGhost run={run} />
      <SceneTwinGhost run={run} />
    </>
  );
}

/** The G7 rows of the 3D legend, with the scale of everything drawn larger than it is. */
export function G7LegendRows({ run }: { run: RunResponse }) {
  const history = useGuidanceStore((s) => s.followHistory);
  const other = feedforwardCounterpart(history, run);
  const twin = sceneCounterpart(history, run);
  const sg = run.object_follow?.static_guide;
  return (
    <>
      {run.object_follow?.scene && <LegendRow color={TARGET_MARK_COLOUR} label="Target part (outlined) · others are distractors" />}
      <LegendRow color={TRUE_PATH_COLOUR} label="Part, true pose (solid) · its path" />
      <LegendRow color={TRACK_PHASE_COLOUR.tracked} label="Estimate (wireframe, dashed path)" />
      <LegendRow color={TRACK_PHASE_COLOUR.tracked} dot label={`Estimate 3σ position, drawn ×${SIGMA_SCALE}`} />
      <LegendRow color={CANDIDATE_COLOUR} label="Detection candidates (fit = inliers)" />
      {sg ? (
        <>
          <LegendRow color={GOAL_COLOUR} label={`Goal tool frame · error drawn ×${ERROR_SCALE}`} />
          <LegendRow color={TRAVELLED_COLOR} label="Tool path (so far)" />
          {sg.plate_half_extents_mm && <LegendRow color={PLATE_COLOUR} label="Held plate (hides the part from the static camera)" />}
        </>
      ) : (
        <>
          <LegendRow color={GOAL_COLOUR} label={`Goal camera · error drawn ×${ERROR_SCALE}`} />
          <LegendRow color={TRAVELLED_COLOR} label="Camera path (so far)" />
        </>
      )}
      {occluderWindow(run) && <LegendRow color="#64748b" label="Occluder (blocks part of the view)" />}
      {twin?.record && <LegendRow color={TWIN_PATH_COLOUR} label={`Camera path of ${twin.slug}`} />}
      {twin && !twin.record && <LegendRow color={TWIN_PATH_COLOUR} label={`Run ${twin.slug} to compare its path`} />}
      {other && <LegendRow color={GHOST_PATH_COLOUR} label={`Camera path, feedforward ${other.feedforward ? "on" : "off"}`} />}
    </>
  );
}
