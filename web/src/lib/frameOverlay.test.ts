import { describe, expect, it } from "vitest";
import type { FrameResponse, ObjectDetectEvidence, RunResponse } from "../types/api";
import clutter from "../types/__fixtures__/runResponse.g7Clutter";
import { TRACK_PHASE_COLOUR } from "./objectFollow";
import {
  ALL_LAYERS,
  PROPOSAL_COLOUR,
  frameScene,
  sceneMarks,
  CANDIDATE_COLOUR,
  candidateAnchors,
  spreadLabels,
  LAYER_COLOUR,
  MODEL_FIT_LABEL,
  hasStereoPairForCamera,
  layerOf,
  nextCorner,
  otherCamera,
  overlayPoints,
  overlayPolylines,
  primaryCamera,
  stereoBaselineMm,
} from "./frameOverlay";

function frame(camera: "eih" | "ext"): FrameResponse {
  return {
    camera,
    overlay: {
      polylines: [
        { label: "semantic_prior", points: [[0, 0], [10, 0], [10, 10]], closed: true },
        { label: "refined_contour", points: [[1, 1], [2, 2]], closed: false },
        { label: "uncertainty_2sigma", points: [[3, 3], [4, 4]], closed: false },
      ],
      points: [
        { u: 5, v: 5, valid: true },
        { u: 6, v: 6, valid: false },
      ],
    },
  } as unknown as FrameResponse;
}

describe("overlay", () => {
  it("classifies server labels into layers", () => {
    expect(layerOf("registered_model")).toBe("prior");
    expect(layerOf("goal_features")).toBe("offset");
    expect(layerOf("uncertainty_2sigma")).toBe("uncertainty");
    expect(layerOf("lsd_line")).toBe("refined");
  });

  it("closes loops, dashes priors and honours visibility", () => {
    const all = overlayPolylines(frame("eih"), ALL_LAYERS);
    expect(all.map((p) => p.id)).toEqual(["semantic_prior", "refined_contour", "uncertainty_2sigma"]);
    expect(all[0]!.points).toHaveLength(8);
    expect(all[0]!.dash).toBeDefined();
    const noPrior = overlayPolylines(frame("eih"), { ...ALL_LAYERS, prior: false });
    expect(noPrior.map((p) => p.id)).not.toContain("semantic_prior");
  });

  it("draws pose-reach error lines on the wrist camera only", () => {
    const pose = { goal_pixels: [[7, 7], [8, 8]] } as never;
    expect(overlayPolylines(frame("eih"), ALL_LAYERS, pose).filter((p) => p.id.startsWith("err_"))).toHaveLength(2);
    expect(overlayPolylines(frame("ext"), ALL_LAYERS, pose).filter((p) => p.id.startsWith("err_"))).toHaveLength(0);
  });

  it("keys repeated labels uniquely and draws G7 model segments in the refined cyan", () => {
    const g7 = {
      camera: "eih",
      overlay: {
        polylines: [
          { label: "model_fit", points: [[0, 0], [5, 0]], closed: false },
          { label: "model_fit", points: [[5, 0], [5, 5]], closed: false },
          { label: "model_fit", points: [[5, 5], [0, 5]], closed: false },
        ],
        points: [],
      },
    } as unknown as FrameResponse;
    const lines = overlayPolylines(g7, ALL_LAYERS);
    expect(lines.map((l) => l.id)).toEqual(["model_fit", "model_fit#1", "model_fit#2"]);
    expect(new Set(lines.map((l) => l.stroke))).toEqual(new Set([LAYER_COLOUR.refined]));
    expect(lines.every((l) => l.dash === undefined && l.points.length === 4)).toBe(true);
    expect(layerOf(MODEL_FIT_LABEL)).toBe("refined");
    expect(overlayPolylines(g7, { ...ALL_LAYERS, refined: false })).toEqual([]);
  });

  it("keeps invalid stations as points", () => {
    expect(overlayPoints(frame("eih"), ALL_LAYERS).map((p) => p.valid)).toEqual([true, false]);
    expect(overlayPoints(frame("eih"), { ...ALL_LAYERS, stations: false })).toEqual([]);
  });
});

describe("G7 detection candidates", () => {
  const g7 = {
    camera: "eih",
    overlay: {
      polylines: [
        { label: MODEL_FIT_LABEL, points: [[0, 0], [1, 1]], closed: false },
        { label: "candidate_0", points: [[10, 20], [12, 18]], closed: false },
        { label: "candidate_1", points: [[30, 40], [31, 35]], closed: false },
        { label: "candidate_1", points: [[33, 30], [34, 41]], closed: false },
      ],
      points: [],
    },
  } as unknown as FrameResponse;
  const ev = (ambiguous: boolean): ObjectDetectEvidence => ({
    candidates: [],
    margin_misses: 3,
    min_margin_misses: 6,
    ambiguous,
    hypotheses: 100,
  });

  it("draws losers faint and dashed and leaves the winner to the model fit", () => {
    const items = overlayPolylines(g7, ALL_LAYERS, undefined, ev(false));
    expect(items.map((i) => i.id)).toEqual(["model_fit", "candidate_1", "candidate_1#1"]);
    expect(items[1]!.stroke).toBe(CANDIDATE_COLOUR);
    expect(items[1]!.dash).toEqual([3, 3]);
  });

  it("draws every candidate in violet when ambiguous, none without evidence or with priors off", () => {
    const amb = overlayPolylines(g7, ALL_LAYERS, undefined, ev(true));
    expect(amb.filter((i) => i.id.startsWith("candidate_")).map((i) => i.stroke)).toEqual([
      "#a855f7",
      "#a855f7",
      "#a855f7",
    ]);
    expect(overlayPolylines(g7, ALL_LAYERS).map((i) => i.id)).toEqual(["model_fit"]);
    expect(overlayPolylines(g7, { ...ALL_LAYERS, prior: false }, undefined, ev(true)).length).toBe(1);
  });

  it("moves overlapping labels apart, upwards", () => {
    const placed = spreadLabels(
      [
        { x: 0, y: 100 },
        { x: 5, y: 102 },
        { x: 300, y: 100 },
        { x: 2, y: 99 },
      ],
      50,
      10,
    );
    expect(placed.map((p) => p.y)).toEqual([100, 82, 100, 69]);
  });

  it("anchors each candidate's label at the top of its outline", () => {
    expect(candidateAnchors(g7)).toEqual([
      { rank: 0, x: 12, y: 18 },
      { rank: 1, x: 33, y: 30 },
    ]);
  });
});

describe("camera layout", () => {
  it("leads with the camera that drives perception", () => {
    expect(primaryCamera("e1_external_line_open_loop")).toBe("ext");
    expect(primaryCamera("e4_eye_in_hand_contour_follow")).toBe("eih");
    expect(primaryCamera("g1_pose_reach_pbvs")).toBe("eih");
    expect(primaryCamera("e2_unknown_contour_suite", ["external camera", "open loop"])).toBe("ext");
    expect(primaryCamera("e2_whatever", ["wrist camera", "closed loop"])).toBe("eih");
    expect(otherCamera("eih")).toBe("ext");
  });

  it("cycles the inset clockwise through all four corners", () => {
    let c = nextCorner("top-right");
    const seen = new Set([c]);
    for (let i = 0; i < 3; i++) seen.add((c = nextCorner(c)));
    expect(seen.size).toBe(4);
    expect(c).toBe("top-right");
  });

  it("detects active stereo pairs and baselines per camera", () => {
    const idIso = { rotation: [0, 0, 0, 1] as [number, number, number, number], translation: [0, 0, 0] as [number, number, number] };
    const wristRun = {
      stereo_rig: {
        mode: "wrist_stereo" as const,
        eih_left_in_cam: idIso,
        eih_right_in_cam: idIso,
        eih_baseline_mm: 80,
        ext_left_world: null,
        ext_right_world: null,
        ext_baseline_mm: 240,
      },
    };
    expect(hasStereoPairForCamera(wristRun, "eih")).toBe(true);
    expect(hasStereoPairForCamera(wristRun, "ext")).toBe(false);
    expect(stereoBaselineMm(wristRun, "eih")).toBe(80);
    expect(stereoBaselineMm(wristRun, "ext")).toBeNull();
  });
});

describe("survey proposals", () => {
  const rec = (clutter as unknown as RunResponse).log.steps[0]!.object_pose!.scene!;
  const size = { width: 640, height: 480 };

  it("draws each proposal in the colour of its verdict, with label, confidence and verdict", () => {
    const [label, chosen] = sceneMarks(rec, size);
    expect(label!.colour).toBe(PROPOSAL_COLOUR.rejected_label);
    expect(label!.text).toBe("dome_fixture_a1.50 78 % · wrong part");
    expect(label!.polyline.dash).toBeDefined();
    expect(chosen!.colour).toBe(TRACK_PHASE_COLOUR.tracked);
    expect(chosen!.text).toBe("dome_fixture 68 % · chosen");
    expect(chosen!.polyline.dash).toBeUndefined();
    // A closed box: five points, back to the first.
    expect(chosen!.polyline.points).toEqual([252.5182, 160.36238, 586.89374, 160.36238, 586.89374, 479, 252.5182, 479, 252.5182, 160.36238]);
    expect(PROPOSAL_COLOUR.rejected_verification).not.toBe(PROPOSAL_COLOUR.rejected_label);
  });

  it("keeps a label inside the image when its box touches the top edge", () => {
    expect(sceneMarks(rec, size)[0]!.y).toBeGreaterThan(2.6);
  });

  it("shows the classical source's whole-frame search instead of proposals", () => {
    const { proposals: _p, ...bare } = rec;
    const marks = sceneMarks({ ...bare, source: "none" }, size);
    expect(marks).toHaveLength(1);
    expect(marks[0]!.text).toBe("whole frame searched · 11.1k hypotheses");
    expect(marks[0]!.polyline.points.slice(0, 4)).toEqual([3, 3, 637, 3]);
  });

  it("drops the server's proposal boxes (drawn from the record) and finds the record of a frame", () => {
    const f = frame("eih");
    f.overlay.polylines.push({ label: "proposal_chosen", points: [[0, 0], [1, 1]], closed: true });
    expect(overlayPolylines(f, ALL_LAYERS).some((p) => p.id.startsWith("proposal"))).toBe(false);
    expect(frameScene(clutter as unknown as RunResponse, { camera: "eih", step_index: 0 })).toBe(rec);
    expect(frameScene(clutter as unknown as RunResponse, { camera: "ext", step_index: 0 })).toBeUndefined();
    expect(frameScene(clutter as unknown as RunResponse, { camera: "eih", step_index: 3 })).toBeUndefined();
  });
});

