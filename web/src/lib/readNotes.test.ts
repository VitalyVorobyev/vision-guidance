import { describe, expect, it } from "vitest";
import e4 from "../types/__fixtures__/runResponse.e4";
import g7 from "../types/__fixtures__/runResponse.g7";
import { readNotes } from "./readNotes";

const read = { id: "e4", seed: 5, dt_s: 0.01, tilt: [0, 0], gate: { max_mm: null }, title: "a" };

describe("what the server did not take as written", () => {
  it("is nothing for a configuration it returns unchanged, however its numbers are written", () => {
    for (const run of [e4, g7]) {
      const config = run.log.config;
      expect(readNotes(JSON.stringify(config, null, 2), config)).toEqual([]);
    }
    expect(readNotes('{"id":"e4","seed":5.0,"dt_s":1e-2,"tilt":[0.0,-0],"title":"1e999 \\" 9007199254740993"}', { ...read, title: '1e999 " 9007199254740993' })).toEqual([]);
  });

  it("does not judge a field that is not in the answer: the server left it out as empty, or refused it by name", () => {
    expect(readNotes('{"id":"e4","part_elevation":60,"gate":{"max":1},"drop":null}', read)).toEqual([]);
  });

  it("is nothing for a laser configuration without a limit on the normal error, or with an empty one", () => {
    const answer = { gate: { max_yaw_rms_deg: 4.5 } };
    expect(readNotes('{"gate":{"max_yaw_rms_deg":4.5}}', answer)).toEqual([]);
    expect(readNotes('{"gate":{"max_yaw_rms_deg":4.5,"max_normal_rms_deg":null}}', answer)).toEqual([]);
  });

  it("reports a value that changed", () => {
    expect(readNotes('{"id":"old_name","tilt":[0,0,1]}', read)).toEqual([
      'id was read as "e4" instead of "old_name".',
      "tilt was read as [0,0] instead of [0,0,1].",
    ]);
  });

  it("does not repeat what the server has said about a setting", () => {
    const told = ["external_prior_mode coarse_mask_only is replaced by straight_line: this configuration is older."];
    const text = '{"id":"old_name","external_prior_mode":{"mode":"coarse_mask_only"}}';
    const config = { id: "e1", external_prior_mode: { mode: "straight_line", use_render: true } };
    expect(readNotes(text, config, told)).toEqual(['id was read as "e1" instead of "old_name".']);
    expect(readNotes(text, config)).toHaveLength(2);
  });

  it("compares the items of a list", () => {
    expect(readNotes('{"tilt":[0,7]}', read)).toEqual(["tilt[1] was read as 0 instead of 7."]);
  });

  it("does not report a single-precision value that the server writes shorter", () => {
    // As in a Vision Lab run's log, and as the server answers.
    const logged = { confidence: Math.fround(0.3), polygon_px: [[Math.fround(123.456), 0.5]] };
    expect(JSON.stringify(logged)).toContain("0.30000001192092896");
    expect(readNotes(JSON.stringify(logged), { confidence: 0.3, polygon_px: [[123.456, 0.5]] })).toEqual([]);
  });

  it("reports a change below single precision in any other number", () => {
    for (const [written, now] of [
      [0.3000000001, 0.3],
      [0.3, Math.fround(0.3)],
      [0.5, 0.500000001],
      [Math.fround(0.3), 0.31],
    ]) {
      expect(readNotes(`{"dt_s":${written}}`, { dt_s: now })).toEqual([`dt_s was read as ${now} instead of ${written}.`]);
    }
  });

  it("says that a field has a new name, and still compares its value", () => {
    const now = { contour: { use_delay_filter: true, delay_filter: { chi2_gate: 36 } } };
    expect(readNotes('{"contour":{"use_ekf_delay_comp":true,"ekf":{"chi2_gate":9}}}', now)).toEqual([
      "contour.use_ekf_delay_comp is the former name of use_delay_filter; its value was used.",
      "contour.ekf is the former name of delay_filter; its value was used.",
      "contour.ekf.chi2_gate was read as 36 instead of 9.",
    ]);
  });

  it("says that the form is an older one, and compares the settings that have another place now", () => {
    const now = { seed: 5, task: { kind: "set_point", height_m: 0.4, pbvs: { gain_pos: 3 } } };
    const text = '{"seed":6,"task":"set_point","set_point_height_m":0.35,"pbvs":{"gain_pos":3},"ibvs":{"gain":1}}';
    const form = 'The text has the form of an older version. The settings of task set_point now stand in the block "task".';
    expect(readNotes(text, now)).toEqual([
      form,
      "seed was read as 5 instead of 6.",
      "set_point_height_m was read as 0.4 instead of 0.35.",
    ]);
    const reach = { task: { kind: "pose_reach", goal_standoff_m: 0.3 } };
    expect(readNotes('{"pose_reach":{"goal_standoff_m":1e999}}', reach).slice(1)).toEqual([
      "pose_reach.goal_standoff_m was read as 0.3 instead of 1e999.",
    ]);
  });

  it("reports numbers this page or the server cannot hold", () => {
    expect(readNotes('{"seed":9007199254740993}', { seed: 9007199254740992 })).toEqual([
      "seed was read as 9007199254740992 instead of 9007199254740993.",
    ]);
    expect(readNotes('{"seed":9007199254740992}', { seed: 9007199254740992 })).toEqual([]);
    expect(readNotes('{"gate":{"max_mm":1e999}}', read)).toEqual(["gate.max_mm was read as null instead of 1e999."]);
  });
});
