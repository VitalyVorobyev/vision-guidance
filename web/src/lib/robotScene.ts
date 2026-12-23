/**
 * Shapes a run response into what the 3D view's `FrameTree` consumes. No kinematics here:
 * every pose comes from the Rust runner (`link_frames` and the log's true poses).
 */

import type { BakedScenarioLike, Iso3Wire } from "@vitavision/three";
import { heldPoses } from "./objectFollow";
import type {
  Isometry3Json,
  LinkFramesWire,
  PreviewSceneResponse,
  PipelineStageMeta,
  RobotInfo,
  RunResponse,
} from "../types/api";

/** Numbers per pose in `LinkFramesWire.samples`: `[tx, ty, tz, qx, qy, qz, qw]`. */
export const LINK_POSE_STRIDE = 7;

/** The true TCP pose logged by the runner (`true_world_se3_tcp`). */
export const TCP_FRAME = "true/tcp";
/** The true eye-in-hand camera pose (`true_world_se3_cam`), a CV camera frame. */
export const CAMERA_FRAME = "true/cam_eih";
/** The true workpiece pose (`true_world_se3_object`). */
export const OBJECT_FRAME = "true/object";
/** G7: the filter's estimate of the workpiece pose (`object_pose.est_world_se3_object`). Not truth. */
export const EST_OBJECT_FRAME = "est/object";
/** G7: the commanded goal camera pose (`object_pose.goal_world_se3_cam`). */
export const GOAL_FRAME = "goal/cam";

/** The world frame (static things: distractors). */
export const WORLD = "world";
const IDENTITY: Iso3Wire = { rotation: [0, 0, 0, 1], translation: [0, 0, 0] };

/** A run's frames over time, ready for `FrameTree`. */
export interface BakedRun extends BakedScenarioLike {
  /** Robot whose link frames (`"<robotId>/<link>"`) are included, or null when the run has none. */
  readonly robotId: string | null;
  /**
   * G7 runs: per step, whether the step really has an estimate (`est`) and a commanded goal
   * (`goal`). Between them `EST_OBJECT_FRAME` / `GOAL_FRAME` hold the last known pose, so the
   * view must hide what a step does not have.
   */
  readonly objectTrack?: { readonly est: readonly boolean[]; readonly goal: readonly boolean[] } | undefined;
}

/** Why the packed link poses of a run cannot be used, or null when they can. */
export function linkFramesProblem(wire: LinkFramesWire | undefined, stepCount: number): string | null {
  if (!wire) return "the server sent no link poses";
  if (wire.frames[0] !== WORLD) return "the first link frame is not the world frame";
  if (wire.samples.length !== stepCount) {
    return `${wire.samples.length} link-pose samples for ${stepCount} steps`;
  }
  const expected = wire.frames.length * LINK_POSE_STRIDE;
  const bad = wire.samples.findIndex((s) => s.length !== expected);
  if (bad >= 0) return `link-pose sample ${bad} has ${wire.samples[bad]!.length} numbers, expected ${expected}`;
  return null;
}

function unpack(sample: readonly number[], frame: number): Iso3Wire {
  const o = frame * LINK_POSE_STRIDE;
  return { translation: sample.slice(o, o + 3), rotation: sample.slice(o + 3, o + 7) };
}

function wire(iso: Isometry3Json): Iso3Wire {
  return { rotation: iso.rotation, translation: iso.translation };
}

/**
 * One sample per log step with the world pose of: the world, every robot link (when the run
 * carries usable `link_frames`), and the true TCP, camera and workpiece frames from the log.
 */
export function bakeRunFrames(run: RunResponse): BakedRun {
  const steps = run.log.steps;
  const links = linkFramesProblem(run.link_frames, steps.length) === null ? run.link_frames! : null;
  // Link frames keep the server's order; a link frame may not shadow one of ours.
  const linkNames = links ? links.frames.slice(1) : [];
  const frames = [WORLD, ...linkNames, TCP_FRAME, CAMERA_FRAME, OBJECT_FRAME];
  // G7: the estimate and the commanded goal, held over steps that lack them.
  const est = heldPoses(steps, (s) => s.object_pose?.est_world_se3_object);
  const goal = heldPoses(steps, (s) => s.object_pose?.goal_world_se3_cam);
  if (est) frames.push(EST_OBJECT_FRAME);
  if (goal) frames.push(GOAL_FRAME);
  const samples = steps.map((step, k) => {
    const poses: Iso3Wire[] = [IDENTITY];
    if (links) {
      const sample = links.samples[k]!;
      for (let f = 1; f <= linkNames.length; f++) poses.push(unpack(sample, f));
    }
    poses.push(wire(step.true_world_se3_tcp), wire(step.true_world_se3_cam), wire(step.true_world_se3_object));
    if (est) poses.push(wire(est.poses[k]!));
    if (goal) poses.push(wire(goal.poses[k]!));
    return { t: step.sim_time_s, world_se3_frame: poses };
  });
  const spacing = steps.length > 1 ? steps[1]!.sim_time_s - steps[0]!.sim_time_s : 0;
  const dt = links?.dt ?? (spacing > 0 ? spacing : 0.01);
  const objectTrack =
    est || goal
      ? {
          est: est?.visible ?? steps.map(() => false),
          goal: goal?.visible ?? steps.map(() => false),
        }
      : undefined;
  return { dt, frames, samples, robotId: links?.robot_id ?? null, ...(objectTrack ? { objectTrack } : {}) };
}

/** Single-step frame bundle for `POST /api/preview-scene` (Editor live 3D view). */
export function bakePreviewFrames(preview: PreviewSceneResponse): BakedRun {
  const links = linkFramesProblem(preview.link_frames, 1) === null ? preview.link_frames : null;
  const linkNames = links ? links.frames.slice(1) : [];
  const frames = [WORLD, ...linkNames, TCP_FRAME, CAMERA_FRAME, OBJECT_FRAME];
  const poses: Iso3Wire[] = [IDENTITY];
  if (links) {
    const sample = links.samples[0]!;
    for (let f = 1; f <= linkNames.length; f++) poses.push(unpack(sample, f));
  }
  poses.push(
    wire(preview.true_world_se3_tcp),
    wire(preview.true_world_se3_cam),
    wire(preview.true_world_se3_object),
  );
  return {
    dt: links?.dt ?? 0.01,
    frames,
    samples: [{ t: 0, world_se3_frame: poses }],
    robotId: links?.robot_id ?? null,
  };
}

/** How the robot is drawn, and when it is not from meshes, why. */
export type RobotDrawing =
  | { kind: "meshes" }
  | {
      kind: "primitives";
      reason: "loading" | "no_robot_info" | "meshes_missing" | "no_link_poses" | "load_failed" | "too_slow";
    };

/** What the view has learned about the meshes since the page loaded. */
export interface MeshHealth {
  /** Links whose mesh the server offered but which did not load. */
  loadError: string | null;
  /** Mean frame time (ms) measured when the view could not draw the meshes at an interactive rate. */
  slowFrameMs: number | null;
  /** The viewer asked for the meshes despite `slowFrameMs`. */
  forced: boolean;
}

/** Nothing has gone wrong. */
export const HEALTHY: MeshHealth = { loadError: null, slowFrameMs: null, forced: false };

/**
 * Link meshes are drawn only when the server has all of them, the run carries a frame for
 * every meshed link, no load failed and the view keeps an interactive frame rate with them.
 * Anything else falls back to primitives. `info` is undefined while the robot is loading.
 */
export function robotDrawing(
  info: RobotInfo | null | undefined,
  baked: BakedRun | null,
  health: MeshHealth = HEALTHY,
): RobotDrawing {
  if (info === undefined) return { kind: "primitives", reason: "loading" };
  if (!info) return { kind: "primitives", reason: "no_robot_info" };
  if (!info.meshes_available || info.visuals.length === 0) return { kind: "primitives", reason: "meshes_missing" };
  if (health.loadError) return { kind: "primitives", reason: "load_failed" };
  if (health.slowFrameMs !== null && !health.forced) return { kind: "primitives", reason: "too_slow" };
  if (!baked || baked.robotId !== info.id) return { kind: "primitives", reason: "no_link_poses" };
  const frames = new Set(baked.frames);
  if (!info.visuals.every((v) => frames.has(`${info.id}/${v.link}`))) {
    return { kind: "primitives", reason: "no_link_poses" };
  }
  return { kind: "meshes" };
}

/** One line for the viewer: why primitives are drawn and what to do about it. */
export function fallbackHint(
  drawing: RobotDrawing,
  info: RobotInfo | null | undefined,
  health: MeshHealth = HEALTHY,
): string | null {
  if (drawing.kind === "meshes") return null;
  const robot = info?.name ?? "Robot";
  const hint = info ? ` ${info.meshes_hint}` : "";
  switch (drawing.reason) {
    case "loading":
      return null;
    case "meshes_missing":
      return `${robot}: the meshes are not available.${hint}`;
    case "load_failed":
      return `${robot}: the meshes of ${health.loadError ?? "some links"} did not load.${hint}`;
    case "too_slow":
      return `${robot}: the meshes draw too slowly here (${Math.round(health.slowFrameMs ?? 0)} ms per frame; no GPU acceleration?).`;
    case "no_robot_info":
      return "The server did not describe the robot of this cell.";
    case "no_link_poses":
      return "This run carries no link poses for the robot meshes.";
  }
}

/**
 * Frame of the robot's tool link, which carries what the robot holds: the link's own frame when
 * the run has link poses, else the logged tool pose.
 */
export function toolFrame(info: RobotInfo | null | undefined, baked: BakedRun): string {
  const link = info && baked.robotId === info.id ? `${info.id}/${info.tcp_link}` : null;
  return link !== null && baked.frames.includes(link) ? link : TCP_FRAME;
}

/** Label of a pipeline stage; the robot's stage says which robot it is. */
export function stageLabel(stage: PipelineStageMeta, info: RobotInfo | null | undefined): string {
  return stage.stage === "robot" && info ? `${stage.label}: ${info.name}` : stage.label;
}

/** URL of a manifest-relative mesh path. */
export function meshUrl(info: RobotInfo, meshPath: string): string {
  const base = info.assets_url.endsWith("/") ? info.assets_url : `${info.assets_url}/`;
  return base + meshPath.split("/").map(encodeURIComponent).join("/");
}
