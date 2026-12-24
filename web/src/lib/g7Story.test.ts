import { describe, expect, it } from "vitest";
import type { Isometry3Json, ObjectDetectEvidence, ObjectPoseStep, RunResponse, SceneRunReport, StepRecord } from "../types/api";
import clutter from "../types/__fixtures__/runResponse.g7Clutter";
import g8 from "../types/__fixtures__/runResponse.g8";
import { ROBOT_MASK_COLOUR } from "./objectFollow";
import {
  hiddenByRobot,
  hiddenSpans,
  latestCapture,
  shownStaticView,
  DETECT_HOLD_S,
  UNDERSTAND_HOLD_S,
  frameStepFor,
  instanceTint,
  scoreCell,
  sceneSourceLabel,
  shortModelVersion,
  shownScene,
  understandCell,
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

function evidence(ambiguous: boolean, odds: number | null = 9.6): ObjectDetectEvidence {
  return {
    candidates: [
      { est_world_se3_object: EST, score: 200, inlier_ratio: 0.71, misses: 10 },
      { est_world_se3_object: iso(2), score: 70, inlier_ratio: 0.25, misses: 50 },
    ],
    choice_log10_odds: odds,
    min_choice_log10_odds: 2,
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
    // A command slowed down to a speed limit still follows; singularity damping bends the motion.
    const limited = step(0, { track_state: "tracked", est_world_se3_object: EST }, "limit_saturated");
    expect(storyPhase(limited, false)).toBe("follow");
    const damped = step(0, { track_state: "tracked", est_world_se3_object: EST }, "singularity_guard");
    expect(storyPhase(damped, false)).toBe("track");
  });

  it("states a detection's verdict honestly", () => {
    expect(detectVerdict(evidence(false))).toBe("2 cand. · odds 10^9, needs 10^2");
    expect(detectVerdict({ ...evidence(true, 1.2), refusal: "poses_tie" })).toBe("ambiguous · odds 10^1, needs 10^2");
    expect(detectVerdict({ ...evidence(true, 1.2), refusal: "fit_unclear" })).toBe("ambiguous · fit unclear");
    expect(detectVerdict({ ...evidence(true, 1.2), refusal: "fit_unclear", needs_more_in_view: true })).toBe(
      "ambiguous · fit unclear · too much outside the image",
    );
    expect(detectVerdict({ ...evidence(true, 1.2), refusal: "poses_tie", needs_more_in_view: true })).toBe(
      "ambiguous · odds 10^1, needs 10^2 · edges that could decide are outside the image",
    );
    // Part of the piece is outside the image, but that is not the reason.
    expect(detectVerdict({ ...evidence(true, 1.2), refusal: "poses_tie", in_view_ratio: 0.9 })).toBe(
      "ambiguous · odds 10^1, needs 10^2",
    );
    // A reason that this page does not know yet.
    expect(detectVerdict({ ...evidence(true, 1.2), refusal: "too_dark" as never })).toBe("ambiguous · too_dark");
    expect(detectVerdict({ ...evidence(true, 40), refusal: "second_part" })).toBe("ambiguous · two equal parts");
    expect(detectVerdict(evidence(false, null))).toBe("2 cand. · no rival");
    const { min_choice_log10_odds: _, ...withMargin } = evidence(true, null);
    expect(detectVerdict(withMargin)).toBe("ambiguous");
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
    expect(r.detect.value).toBe("2 cand. · odds 10^9, needs 10^2");
    expect(r.track.value).toBe("80 % inl. · σ 0.5 mm");
    expect(r.follow.value).toBe("1.23 mm · 0.10°");
  });

  it("says that the robot looks from another place after a refused start", () => {
    const refused = step(0, { detection: true, detect: { ...evidence(true, 1.2), refusal: "poses_tie" } }, "hold");
    const moving = [refused, step(1, {}, "searching")];
    const r = stripReadout({ ...run, log: { ...run.log, steps: moving } }, latestDetection(moving), 1);
    expect(r.detect.value).toBe("looks again from another place");
    expect(r.phase).toBe("detect");
  });

  it("keeps the error on screen while a speed limit slows the robot down", () => {
    const limited = steps.map((s) => ({ ...s, command: { ...s.command, status: "limit_saturated" as const } }));
    expect(stripReadout({ ...run, log: { ...run.log, steps: limited } }, latest, 1).follow.value).toBe("1.23 mm · 0.10°");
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

describe("scene understanding (cluttered scenes)", () => {
  const run = clutter as unknown as RunResponse;
  const steps = run.log.steps;
  const rec = steps[0]!.object_pose!.scene!;

  it("holds the survey frame until the result arrived plus the hold, then lets go", () => {
    expect(shownScene(steps, 0)).toBe(0);
    expect(shownScene(steps, steps.length - 1)).toBe(0);
    // The result arrives at 0.22 s; with no hold the stage is over from the 0.22 s step.
    expect(shownScene(steps, 1, 0)).toBe(0);
    expect(shownScene(steps, 2, 0)).toBe(-1);
    const late = steps.map((s, k) => ({ ...s, sim_time_s: k === 5 ? rec.modelled_latency_s + UNDERSTAND_HOLD_S + 0.01 : s.sim_time_s }));
    expect(shownScene(late, 5)).toBe(-1);
  });

  it("requests the survey frame while it is held, the capture at the playhead otherwise", () => {
    expect(frameStepFor(steps, 4, 5)).toBe(0);
    const late = steps.map((s, k) => ({ ...s, sim_time_s: k === 4 ? 9 : s.sim_time_s }));
    expect(frameStepFor(late, 4, 5)).toBe(0);
    // Without a scene record the capture at the playhead is requested.
    const plain = late.map((s) => ({ ...s, object_pose: null }));
    expect(frameStepFor(plain, 4, 5)).toBe(0);
    expect(frameStepFor(plain, 4, 3)).toBe(3);
  });

  it("names the source and carries a model's provenance and licence", () => {
    expect(sceneSourceLabel({ source: "none" })).toBe("classical search");
    expect(sceneSourceLabel(rec)).toBe("simulated proposals");
    const frozen = {
      ...rec,
      source: "frozen",
      proposals: [{ ...rec.proposals![1]!, proposal: { ...rec.proposals![1]!.proposal, provider: "owlv2", model_version: "b16", license: "Apache-2.0" } }],
    };
    expect(sceneSourceLabel(frozen)).toBe("owlv2 b16");
    expect(
      shortModelVersion(
        "facebook/sam2.1-hiera-tiny@de431c4043854a71d8101e17995dfe596bf101a5 + facebook/dinov3-vits16-pretrain-lvd1689m@114c1379950215c8b35dfcd4e90a5c251dde0d32",
      ),
    ).toBe("sam2.1-hiera-tiny@de431c4 + dinov3-vits16-pretrain-lvd1689m@114c137");
    const cell = understandCell(frozen);
    expect(cell.badge).toBe("Apache-2.0");
    expect(cell.title).toContain("Apache-2.0");
    expect(understandCell(rec).badge).toBeUndefined();
  });

  it("summarises the stage: source, latency, hypotheses; outcome only when not found", () => {
    expect(understandCell(rec).value).toBe("simulated proposals · 0.22 s · 11.1k hyp");
    const { proposals: _p, ...bare } = rec;
    const none = { ...bare, source: "none", outcome: "ambiguous" as const };
    expect(understandCell(none).value).toBe("classical search · ambiguous · 0.22 s · 11.1k hyp");
  });

  it("scores the run: right part or wrong part, with the error to the target", () => {
    const rep = run.object_follow!.scene!;
    expect(scoreCell(rep)?.value).toBe("right part · 0.73 mm");
    const wrong: SceneRunReport = { ...rep, score: "wrong_object", error_mm_deg: [218.7, 19.9] };
    expect(scoreCell(wrong)?.value).toBe("wrong part · 218.7 mm");
    expect(scoreCell(wrong)?.colour).not.toBe(scoreCell(rep)?.colour);
    expect(scoreCell({ ...rep, score: null })).toBeUndefined();
  });

  it("opens the strip on Understand with the verdict chip; plain runs keep three cells", () => {
    const latest = latestDetection(steps);
    const r0 = stripReadout(run, latest, 0);
    expect(r0.phase).toBe("understand");
    expect(r0.understand?.value).toContain("simulated proposals");
    expect(r0.score?.value).toBe("right part · 0.73 mm");
    expect(stripReadout(run, latest, 3).phase).not.toBe("understand");
    const { scene: _s, ...fol } = run.object_follow!;
    const plain = { ...run, object_follow: fol } as RunResponse;
    const rp = stripReadout(plain, latest, 0);
    expect(rp.understand).toBeUndefined();
    expect(rp.score).toBeUndefined();
  });

  it("mutes distractors but lets the brighter twin outshine the target", () => {
    expect(instanceTint(1)).toBeLessThan(1);
    expect(instanceTint(1.5)).toBe(2.5);
    expect(instanceTint(0.85)).toBeLessThan(instanceTint(1));
  });
});

describe("static camera (G8)", () => {
  // Trimmed steps of a g8_static_guide_occluded run: 0 detect, 1 between captures, 2 tracked, all
  // at the speed limit; 3 tracked and 4 between captures below it; 5 a capture the robot made
  // blind, 6 between captures (the blind capture holds).
  const run = g8 as unknown as RunResponse;
  const steps = run.log.steps;
  const latest = latestDetection(steps);
  const g7 = clutter as unknown as RunResponse;

  it("holds the latest capture between captures", () => {
    expect([...latestCapture(steps)]).toEqual([0, 0, 2, 3, 3, 5, 5]);
    expect(shownStaticView(steps, 1)?.captured).toBe(true);
    expect(shownStaticView(steps, 6)?.blind).toBe(true);
    expect(shownStaticView(steps, 6)?.blind_reason).toBe("occluded by robot");
    expect(shownStaticView(g7.log.steps, 0)).toBeUndefined();
  });

  it("finds the spans hidden by the robot", () => {
    expect(hiddenByRobot(steps)).toEqual([false, false, false, false, false, true, true]);
    expect(hiddenSpans(steps)).toEqual([[steps[5]!.sim_time_s, steps[6]!.sim_time_s]]);
  });

  it("reads Detect · Track · Guide, and says when the robot hides the part", () => {
    const tracked = stripReadout(run, latest, 2);
    expect(tracked.staticCamera).toBe(true);
    expect(tracked.hidden).toBeUndefined();
    expect(tracked.track.value).toBe("96 % inl. · σ 0.3 mm");

    const hidden = stripReadout(run, latest, 6);
    // The runner's reason, held from the blind capture at step 5.
    expect(hidden.hidden?.value).toBe("occluded by robot");
    expect(hidden.hidden?.colour).toBe(ROBOT_MASK_COLOUR);
    expect(hidden.hidden?.title).toContain("39 % vis.");
    expect(hidden.hidden?.title).toContain("182 samples masked");
    expect(hidden.track.value).toBe("coast 0.08 s · σ 0.2 mm");
    expect(hidden.track.colour).toBe(ROBOT_MASK_COLOUR);
    // The tool keeps being guided on the held estimate: still the Guide phase.
    expect(hidden.phase).toBe("follow");
    // The tool's own error to its goal, from the step record.
    expect(hidden.follow.value).toBe("48.6 mm · 9.84°");
  });

  it("keeps G7 runs as they were", () => {
    const r = stripReadout(g7, latestDetection(g7.log.steps), 0);
    expect(r.staticCamera).toBeUndefined();
    expect(r.hidden).toBeUndefined();
  });

  it("guides through a hidden part only while the controller tracks", () => {
    const lost = { track_state: "lost" as const, est_world_se3_object: EST };
    expect(storyPhase(step(0, lost), false, false, true)).toBe("follow");
    expect(storyPhase(step(0, lost, "limit_saturated"), false, false, true)).toBe("follow");
    expect(storyPhase(step(0, lost, "hold"), false, false, true)).toBe("track");
    expect(storyPhase(step(0, { track_state: "tracked" }), false, false, true)).toBe("detect");
  });
});
