import { describe, expect, it } from "vitest";
import type { Isometry3Json, ObjectFollowReport, ObjectPoseStep, RunResponse, StepRecord } from "../types/api";
import g8 from "../types/__fixtures__/runResponse.g8";
import {
  isStaticCamera,
  trackerCamera,
  CAM_PATH_STRIDE,
  detectionTimes,
  feedforwardCounterpart,
  finiteOrNaN,
  followSeries,
  heldPoses,
  hiddenAtEnd,
  objectFollowGates,
  objectTravelCentre,
  occluderWindow,
  phaseBands,
  phaseSpans,
  polylineSegments,
  recordFollow,
  sceneCounterpart,
  sigmaNorms,
  trackPhase,
} from "./objectFollow";

function iso(x: number, y = 0, z = 0): Isometry3Json {
  return { rotation: [0, 0, 0, 1], translation: [x, y, z] };
}

type Obs = StepRecord["observation"]["status"];

/** A step at `k · 0.1 s` with an optional object-pose record. */
function step(k: number, op: Partial<ObjectPoseStep> | null, obs: Obs = "valid"): StepRecord {
  return {
    step: k,
    sim_time_s: k * 0.1,
    observation: { status: obs },
    true_world_se3_object: iso(k, -k, 0.1),
    ...(op ? { object_pose: { detection: false, coast_s: 0, object_in_view: true, ...op } } : {}),
  } as unknown as StepRecord;
}

const EST = iso(1, 2, 3);

describe("trackPhase and spans", () => {
  const steps = [
    step(0, null),
    step(1, { track_state: null }),
    step(2, { track_state: "detecting", est_world_se3_object: EST, detection: true }),
    step(3, { track_state: "tracked", est_world_se3_object: EST }),
    step(4, { track_state: "tracked", est_world_se3_object: EST }),
    step(5, { track_state: null, est_world_se3_object: EST, detection: true }, "ambiguous"),
    step(6, { track_state: null, est_world_se3_object: EST }, "lost"),
    step(7, { track_state: "degraded", est_world_se3_object: EST }),
  ];

  it("maps missing states to none, ambiguous or lost", () => {
    expect(steps.map((s) => trackPhase(s))).toEqual([
      "none",
      "none",
      "detecting",
      "tracked",
      "tracked",
      "ambiguous",
      "lost",
      "degraded",
    ]);
    expect(trackPhase(undefined)).toBe("none");
  });

  it("merges equal phases and ends each span where the next begins", () => {
    const spans = phaseSpans(steps);
    expect(spans.map((s) => [s.phase, s.from, s.to])).toEqual([
      ["none", 0, 1],
      ["detecting", 2, 2],
      ["tracked", 3, 4],
      ["ambiguous", 5, 5],
      ["lost", 6, 6],
      ["degraded", 7, 7],
    ]);
    expect(spans[2]!.t0).toBeCloseTo(0.3);
    expect(spans[2]!.t1).toBeCloseTo(0.5);
  });

  it("bands only the unhealthy phases", () => {
    const bands = phaseBands(phaseSpans(steps));
    expect(bands.map((b) => b.tone)).toEqual(["signal", "defect", "defect"]);
    expect(bands[0]).toMatchObject({ from: 0.2, to: 0.30000000000000004 });
  });

  it("lists the detection times", () => {
    expect(detectionTimes(steps)).toEqual([0.2, 0.5]);
  });
});

describe("heldPoses", () => {
  it("holds the last pose over gaps, the first before it, and flags the real ones", () => {
    const a = iso(1);
    const b = iso(2);
    const steps = [step(0, null), step(1, { est_world_se3_object: a }), step(2, {}), step(3, { est_world_se3_object: b })];
    const held = heldPoses(steps, (s) => s.object_pose?.est_world_se3_object)!;
    expect(held.poses).toEqual([a, a, a, b]);
    expect(held.visible).toEqual([false, true, false, true]);
    expect(heldPoses([step(0, null)], (s) => s.object_pose?.est_world_se3_object)).toBeNull();
  });
});

describe("series", () => {
  it("turns serde's null NaN into NaN and keeps the length of time_s", () => {
    const rep = {
      time_s: [0, 0.1, 0.2],
      follow_pos_mm: [3, 2, 1],
      follow_rot_deg: [0.3, 0.2, 0.1],
      est_pos_mm: [null, 0.5, 0.4],
      est_rot_deg: [null, 0.05],
    } as unknown as ObjectFollowReport;
    const s = followSeries(rep);
    expect(s.followMm).toEqual([3, 2, 1]);
    expect(s.estMm[0]).toBeNaN();
    expect(s.estDeg).toHaveLength(3);
    expect(s.estDeg[2]).toBeNaN();
    expect(finiteOrNaN(Infinity)).toBeNaN();
  });

  it("gives the filter σ as the root sum of squares, NaN without an estimate", () => {
    const steps = [
      step(0, { est_sigma_mm_deg: [1, 1, 1, 1, 1, 1] }),
      step(1, { est_world_se3_object: EST, est_sigma_mm_deg: [3, 4, 0, 0, 0.6, 0.8] }),
    ];
    const n = sigmaNorms(steps);
    expect(n.posMm[0]).toBeNaN();
    expect(n.posMm[1]).toBeCloseTo(5);
    expect(n.rotDeg[1]).toBeCloseTo(1);
  });
});

describe("config readers", () => {
  const run = {
    log: {
      config: {
        task: {
          kind: "part_following",
          gates: { max_follow_rms_mm: 1, forbid_stop: true },
          occluder: { start_s: 4, end_s: 4.6, rect_frac: [0, 0, 0.6, 1], dn: 20 },
        },
      },
    },
  } as unknown as RunResponse;
  it("reads the gates and the occluder window", () => {
    expect(objectFollowGates(run).max_follow_rms_mm).toBe(1);
    expect(occluderWindow(run)).toEqual([4, 4.6]);
    expect(objectFollowGates(null)).toEqual({});
    expect(occluderWindow({ log: { config: {} } } as RunResponse)).toBeNull();
  });

  it("tells a static-camera run (G8) from a wrist-camera one (G7)", () => {
    const g8Run = g8 as unknown as RunResponse;
    expect(isStaticCamera(g8Run)).toBe(true);
    expect(trackerCamera(g8Run)).toBe("ext");
    // Either the report or the config marks it.
    expect(isStaticCamera({ log: g8Run.log } as RunResponse)).toBe(true);
    expect(isStaticCamera({ log: { config: {} }, object_follow: g8Run.object_follow } as RunResponse)).toBe(true);
    expect(isStaticCamera(run)).toBe(false);
    expect(trackerCamera(run)).toBe("eih");
    expect(isStaticCamera(null)).toBe(false);
  });
});

describe("geometry helpers", () => {
  it("flattens polylines into segment end points", () => {
    const segs = polylineSegments([
      [
        [0, 0, 0],
        [1, 0, 0],
        [1, 1, 0],
      ],
      [[5, 5, 5]],
    ]);
    expect(segs).toEqual([
      [0, 0, 0],
      [1, 0, 0],
      [1, 0, 0],
      [1, 1, 0],
    ]);
  });

  it("centres the box of the object's travel", () => {
    expect(objectTravelCentre([step(0, null), step(4, null)])).toEqual([2, -2, 0.1]);
    expect(objectTravelCentre([])).toBeNull();
  });
});

describe("feedforward comparison", () => {
  function run(feedforward: boolean, rms: number, seed = 771, changed: object = {}): RunResponse {
    return {
      log: {
        scenario_id: "g7_dome_conveyor_wobble",
        seed,
        config: { seed, ...changed, task: { kind: "part_following", follow: { feedforward, fov: { enabled: true } } } },
        steps: Array.from({ length: 9 }, (_, k) => ({ true_world_se3_cam: iso(k, 0, 0.3) })),
      },
      object_follow: { feedforward, follow: { n: 10, rms_mm: rms, rms_deg: 0.1, p95_mm: 0, p95_deg: 0, max_mm: 0, max_deg: 0 } },
    } as unknown as RunResponse;
  }

  it("finds the same scenario and seed with feedforward the other way", () => {
    let h = recordFollow([], run(true, 0.21));
    expect(feedforwardCounterpart(h, run(true, 0.21))).toBeNull();
    h = recordFollow(h, run(false, 7.6));
    expect(feedforwardCounterpart(h, run(true, 0.21))?.follow?.rms_mm).toBe(7.6);
    expect(feedforwardCounterpart(h, run(false, 7.6))?.follow?.rms_mm).toBe(0.21);
    expect(feedforwardCounterpart(h, run(true, 0.3, 5))).toBeNull();
    // Under the same name, but with another setting it is another run. A title is no setting.
    expect(feedforwardCounterpart(h, run(true, 0.3, 771, { duration_s: 3 }))).toBeNull();
    expect(feedforwardCounterpart(h, run(true, 0.21, 771, { id: "x", custom_title: "Mine" }))?.follow?.rms_mm).toBe(7.6);
    // The camera path is kept every CAM_PATH_STRIDE steps, for the ghost path in 3D.
    expect(feedforwardCounterpart(h, run(true, 0.21))?.camPath).toEqual([
      [0, 0, 0.3],
      [CAM_PATH_STRIDE, 0, 0.3],
      [2 * CAM_PATH_STRIDE, 0, 0.3],
    ]);
    // A repeat takes the place of the run before it.
    expect(recordFollow(h, run(false, 7.5)).map((r) => [r.feedforward, r.follow?.rms_mm])).toEqual([[true, 0.21], [false, 7.5]]);
  });

  it("ignores runs without a report", () => {
    expect(recordFollow([], { log: { scenario_id: "e4", seed: 1, config: {} } } as unknown as RunResponse)).toEqual([]);
  });
});

describe("cluttered showcases compared", () => {
  const run = (scenario: string, proposals: string | null, over: object = {}): RunResponse =>
    ({
      ...over,
      log: {
        scenario_id: scenario,
        seed: 776,
        config: {
          id: scenario,
          task: {
            kind: "part_following",
            follow: { feedforward: true, fov: { enabled: true } },
            ...(proposals && { scene: { proposals, survey_height_m: 0.55 } }),
          },
        },
        steps: [{ true_world_se3_cam: iso(0, 0, 0.5) }],
      },
      object_follow: { feedforward: true, follow: { n: 10, rms_mm: 1, rms_deg: 0.1, p95_mm: 0, p95_deg: 0, max_mm: 0, max_deg: 0 } },
    }) as unknown as RunResponse;

  it("points each showcase at the other and finds its run once it exists", () => {
    const classical = run("g7_clutter_classical", "none");
    expect(sceneCounterpart([], classical)).toEqual({ slug: "g7_clutter_proposals", record: null });
    const h = recordFollow([], run("g7_clutter_proposals", "simulated"));
    expect(sceneCounterpart(h, classical)?.record?.camPath).toEqual([[0, 0, 0.5]]);
    expect(sceneCounterpart(h, run("g7_clutter_proposals", "simulated"))?.slug).toBe("g7_clutter_classical");
    expect(sceneCounterpart(h, run("g7_dome_conveyor_wobble", null))).toBeNull();
  });

  it("goes by the scene and not by the name", () => {
    const h = recordFollow([], run("g7_clutter_proposals", "simulated"));
    const changed = { changes: ["Seed: 5 (scenario: 776)"] };
    expect(sceneCounterpart(h, run("e4_x", "none", changed))?.slug).toBe("g7_clutter_proposals");
    expect(sceneCounterpart([], run("g7_clutter_classical", "none", changed))).toBeNull();
  });

  it("calls the other run by the name that the user gave", () => {
    const own = run("g7_clutter_proposals", "simulated");
    // The name of a scenario, which it is not.
    own.log.config!.custom_title = "g7_clutter_classical";
    expect(sceneCounterpart(recordFollow([], own), run("g7_clutter_classical", "none"))?.slug).toBe(
      "g7_clutter_classical (own, from g7_clutter_proposals)",
    );
  });
});

describe("hiddenAtEnd", () => {
  it("is scored on truth when the log has it, and says so", () => {
    expect(hiddenAtEnd({ hidden_at_end: false, true_hidden_at_end: true })).toEqual({
      hidden: true,
      onTruth: true,
      label: "Hidden at the end (truth)",
    });
  });
  it("falls back to the tracker's verdict on older logs, labelled as the tracker's", () => {
    expect(hiddenAtEnd({ hidden_at_end: true })).toEqual({
      hidden: true,
      onTruth: false,
      label: "Hidden at the end (tracker's verdict)",
    });
  });
  it("reads the truth field of the G8 fixture", () => {
    const sg = g8.object_follow!.static_guide!;
    expect(hiddenAtEnd(sg).onTruth).toBe(true);
  });
});
