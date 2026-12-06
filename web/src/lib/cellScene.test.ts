import { describe, expect, it } from "vitest";
import { albedoColour, outlineToShape, shapeArea, signedArea, topViewUv } from "./cellScene";

function rect(w: number, h: number, ccw = true): [number, number][] {
  const pts: [number, number][] = [
    [-w / 2, -h / 2],
    [w / 2, -h / 2],
    [w / 2, h / 2],
    [-w / 2, h / 2],
  ];
  return ccw ? pts : pts.reverse();
}

function circle(cx: number, cy: number, r: number, n = 64, ccw = false): [number, number][] {
  const pts: [number, number][] = [];
  for (let i = 0; i < n; i++) {
    const a = ((ccw ? 1 : -1) * 2 * Math.PI * i) / n;
    pts.push([cx + r * Math.cos(a), cy + r * Math.sin(a)]);
  }
  return pts;
}

describe("outlineToShape", () => {
  it("keeps the hole and converts mm to metres", () => {
    const shape = outlineToShape({ outer_mm: rect(110, 80), holes_mm: [circle(12, -5, 16)] })!;
    expect(shape.holes).toHaveLength(1);
    const expected = 0.11 * 0.08 - Math.PI * 0.016 ** 2;
    expect(shapeArea(shape)).toBeCloseTo(expected, 5);
  });

  it("normalises winding whatever the input order", () => {
    const shape = outlineToShape({ outer_mm: rect(50, 20, false), holes_mm: [circle(0, 0, 5, 32, true)] })!;
    const outer = shape.getPoints().map((p) => [p.x, p.y] as [number, number]);
    const hole = shape.holes[0]!.getPoints().map((p) => [p.x, p.y] as [number, number]);
    expect(signedArea(outer)).toBeGreaterThan(0);
    expect(signedArea(hole)).toBeLessThan(0);
  });

  it("rejects a degenerate outline", () => {
    expect(outlineToShape({ outer_mm: [[0, 0]], holes_mm: [] })).toBeNull();
  });
});

describe("albedoColour", () => {
  it("compensates the 128-mean texture so colour x texel = albedo", () => {
    const c = albedoColour(0.25, true);
    expect(c.r * (128 / 255)).toBeCloseTo(0.25, 6);
    expect(albedoColour(0.25, false).r).toBeCloseTo(0.25, 6);
  });
});

describe("topViewUv", () => {
  it("maps the -X/+Y corner to the image's first texel", () => {
    expect(topViewUv(-0.3, 0.25, [0.6, 0.5])).toEqual([0, 1]);
    expect(topViewUv(0.3, -0.25, [0.6, 0.5])).toEqual([1, 0]);
  });
});
