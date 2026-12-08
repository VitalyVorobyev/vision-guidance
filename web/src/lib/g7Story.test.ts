import { describe, expect, it } from "vitest";
import type { Isometry3Json, ObjectDetectEvidence, ObjectPoseStep, RunResponse, StepRecord } from "../types/api";
import {
  DETECT_HOLD_S,
  applyIso,
  detectVerdict,
  latestDetection,
  occluderCorners,
  posePath,
  scaledEnd,
  shownDetection,
  sigmaRadii,
  storyPhase,
  stripReadout,
} from "./g7Story";

const iso = (x: number, y = 0, z = 0, rotation: Isometry3Json["rotation"] = [0, 0, 0, 1]): Isometry3Json => ({
  rotation,
  translation: [x, y, z],
});
const EST = iso(1, 2, 3);

function evidence(ambiguous: boolean, margin: number | null = 40): ObjectDetectEvidence {
  return {
    candidates: [
      { est_world_se3_object: EST, score: 200, inlier_ratio: 0.71, misses: 10 },
      { est_world_se3_object: iso(2), score: 70, inlier_ratio: 0.25, misses: 50 },
    ],
    margin_misses: margin,
    min_margin_misses: 6,
    ambiguous,
    hypotheses: 1000,
  };
}

/** A step at `k · 0.1 s`. */
function step(k: number, op: Partial<ObjectPoseStep> | null, status = "tracking"): StepRecord {
  return {
    step: k,
    sim_time_s: k * 0.1,
    observation: { status: "valid" },
    command: { status },
    ...(op ? { object_pose: { detection: false, coast_s: 0, object_in_view: true, ...op } } : {}),
  } as unknown as StepRecord;
}

describe("detection on screen", () => {
  const steps = [
    step(0, { detection: true, detect: evidence(false), track_state: "detecting", est_world_se3_object: EST }),
    ...Array.from({ length: 9 }, (_, i) => step(i + 1, { track_state: "tracked", est_world_se3_object: EST })),
    step(10, { detection: true, detect: evidence(true), track_state: null, est_world_se3_object: EST }),
  ];
  const latest = latestDetection(steps);

  it("indexes the latest detection per step", () => {
    expect([...latest]).toEqual([0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 10]);
  });

  it("shows a detection for the hold window only", () => {
    const holdSteps = Math.round(DETECT_HOLD_S / 0.1);
    expect(shownDetection(steps, latest, holdSteps)).toBe(0);
    expect(shownDetection(steps, latest, holdSteps + 1)).toBe(-1);
    expect(shownDetection(steps, latest, 10)).toBe(10);
    expect(shownDetection([step(0, null)], latestDetection([step(0, null)]), 0)).toBe(-1);
  });
});

describe("story phase", () => {
  it("detects without an estimate or while a detection is shown", () => {
    expect(storyPhase(undefined, false)).toBe("detect");
    expect(storyPhase(step(0, { track_state: "tracked" }), false)).toBe("detect");
    expect(storyPhase(step(0, { track_state: "tracked", est_world_se3_object: EST }), true)).toBe("detect");
    expect(storyPhase(step(0, { track_state: "detecting", est_world_se3_object: EST }), false)).toBe("detect");
  });

  it("tracks while lost, degraded or not following, follows otherwise", () => {
    expect(storyPhase(step(0, { track_state: "lost", est_world_se3_object: EST }), false)).toBe("track");
    expect(storyPhase(step(0, { track_state: "degraded", est_world_se3_object: EST }), false)).toBe("track");
    expect(storyPhase(step(0, { track_state: "tracked", est_world_se3_object: EST }, "hold"), false)).toBe("track");
    expect(storyPhase(step(0, { track_state: "tracked", est_world_se3_object: EST }), false)).toBe("follow");
  });

  it("states a detection's verdict honestly", () => {
    expect(detectVerdict(evidence(false))).toBe("2 cand. · margin 40/6");
    expect(detectVerdict(evidence(true, 3))).toBe("ambiguous · margin 3/6");
    expect(detectVerdict(evidence(true, 40))).toBe("ambiguous · fit unclear");
    expect(detectVerdict(evidence(false, null))).toBe("2 cand. · no runner-up");
  });
});

describe("status strip", () => {
  const steps = [
    step(0, { detection: true, detect: evidence(false), track_state: "detecting", est_world_se3_object: EST }),
    step(1, {
      track_state: "tracked",
      est_world_se3_object: EST,
      est_sigma_mm_deg: [0.3, 0.4, 0, 0.1, 0.1, 0.1],
      inlier_ratio: 0.8,
    }),
    step(2, { track_state: "lost", est_world_se3_object: EST, est_sigma_mm_deg: [3, 4, 0, 1, 1, 1], coast_s: 0.25 }),
  ];
  const run = {
    log: { steps },
    object_follow: { follow_pos_mm: [null, 1.234, 2], follow_rot_deg: [null, 0.1, 0.2] },
  } as unknown as RunResponse;
  const latest = latestDetection(steps);

  it("gives each phase its key number", () => {
    const r = stripReadout(run, latest, 1);
    expect(r.phase).toBe("detect"); // the detection at t = 0 is still on screen
    expect(r.detect.value).toBe("2 cand. · margin 40/6");
    expect(r.track.value).toBe("80 % inl. · σ 0.5 mm");
    expect(r.follow.value).toBe("1.23 mm · 0.10°");
  });

  it("reports coasting while lost", () => {
    expect(stripReadout(run, latest, 2).track.value).toBe("lost · coast 0.25 s · σ 5.0 mm");
  });
});

describe("geometry", () => {
  it("rotates then translates a point", () => {
    // 90° about z: x → y.
    const q: Isometry3Json["rotation"] = [0, 0, Math.SQRT1_2, Math.SQRT1_2];
    const p = applyIso(iso(1, 0, 0, q), [1, 0, 2]);
    expect(p[0]).toBeCloseTo(1);
    expect(p[1]).toBeCloseTo(1);
    expect(p[2]).toBeCloseTo(2);
  });

  it("traces a point's path from the first pose, holding over gaps", () => {
    expect(posePath([null, iso(1), null, iso(3)], [0, 0, 0.1])).toEqual({
      first: 1,
      points: [
        [1, 0, 0.1],
        [1, 0, 0.1],
        [3, 0, 0.1],
      ],
    });
    expect(posePath([null, undefined], [0, 0, 0])).toBeNull();
  });

  it("scales the 3σ ellipsoid and the error vector by their stated factors", () => {
    expect(sigmaRadii([1, 2, 0.5, 9, 9, 9], 5)).toEqual([0.015, 0.03, 0.0075]);
    expect(scaledEnd([0, 0, 1], [0.001, 0, 1], 10)).toEqual([0.01, 0, 1]);
  });

  it("maps an image rectangle onto a plane in front of the lens", () => {
    const rays = [-0.3, -0.2, 1, 0.3, -0.2, 1, 0.3, 0.2, 1, -0.3, 0.2, 1];
    const c = occluderCorners(rays, [0, 0, 0.5, 1], 0.1);
    const near = (a: number[], b: number[]) => a.forEach((v, i) => expect(v).toBeCloseTo(b[i]!, 12));
    near(c[0]!, [-0.03, -0.02, 0.1]);
    near(c[2]!, [0, 0.02, 0.1]);
  });
});
