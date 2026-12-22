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

  it("names a field it does not know, at any depth, but not one it filled in", () => {
    expect(readNotes('{"id":"e4","part_elevation":60,"gate":{"max":1}}', read)).toEqual([
      "part_elevation was ignored: the server knows no such field here.",
      "gate.max was ignored: the server knows no such field here.",
    ]);
    expect(readNotes('{"id":"e4","drop":0}', read)).toHaveLength(1);
  });

  it("does not report what the server leaves out because it is empty", () => {
    expect(readNotes('{"custom_title":null,"calibration_mismatch":{"ext_d_mm":[0,0.0,0]},"render":{"lit_lens_psf":false}}', { calibration_mismatch: {}, render: {} })).toEqual([]);
    expect(readNotes('{"calibration_mismatch":{"ext_d_mm":[0,1,0]}}', { calibration_mismatch: {} })).toHaveLength(1);
  });

  it("reports a value that changed", () => {
    expect(readNotes('{"id":"old_name","tilt":[0,0,1]}', read)).toEqual([
      'id was read as "e4" instead of "old_name".',
      "tilt was read as [0,0] instead of [0,0,1].",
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
