/**
 * Pure helpers that turn the server's cell description (ADR 0012) into three.js inputs:
 * part outlines into extrudable shapes, and the renderer's albedos into material colours.
 */

import * as THREE from "three";
import type { CellWire, OutlineWire } from "../types/api";

/** Signed area of a closed polygon (positive when counter-clockwise). */
export function signedArea(pts: readonly (readonly [number, number])[]): number {
  let a = 0;
  for (let i = 0; i < pts.length; i++) {
    const p = pts[i]!;
    const q = pts[(i + 1) % pts.length]!;
    a += p[0] * q[1] - q[0] * p[1];
  }
  return a / 2;
}

/**
 * A part outline (object frame, mm) as a `THREE.Shape` in metres, holes included. Winding is
 * normalised (outer counter-clockwise, holes clockwise), which is what `ExtrudeGeometry`
 * expects.
 */
export function outlineToShape(outline: OutlineWire): THREE.Shape | null {
  if (outline.outer_mm.length < 3) return null;
  const toVec = (pts: readonly [number, number][], ccw: boolean) => {
    const v = pts.map(([x, y]) => new THREE.Vector2(x / 1000, y / 1000));
    if (signedArea(pts) > 0 !== ccw) v.reverse();
    return v;
  };
  const shape = new THREE.Shape(toVec(outline.outer_mm, true));
  for (const hole of outline.holes_mm) {
    if (hole.length >= 3) shape.holes.push(new THREE.Path(toVec(hole, false)));
  }
  return shape;
}

/** Net area of a shape (outer minus holes), square metres. */
export function shapeArea(shape: THREE.Shape): number {
  const area = (pts: THREE.Vector2[]) => Math.abs(THREE.ShapeUtils.area(pts));
  return area(shape.getPoints()) - shape.holes.reduce((s, h) => s + area(h.getPoints()), 0);
}

/**
 * Material colour for a surface of `albedo` whose texture stores relative albedo with 128 as
 * the mean (`NoColorSpace`, so it is sampled linearly as 128/255): colour × texel = albedo.
 */
export function albedoColour(albedo: number, textured: boolean): THREE.Color {
  const k = textured ? 255 / 128 : 1;
  const v = Math.min(1, Math.max(0, albedo * k));
  return new THREE.Color().setRGB(v, v, v, THREE.LinearSRGBColorSpace);
}

/**
 * UVs for a plane of `size` metres whose texture's row 0 is the `+Y` edge and column 0 the
 * `-X` edge (the server's convention). three's default `flipY` maps image row 0 to v = 1, so
 * u = (x + w/2) / w and v = (y + h/2) / h.
 */
export function topViewUv(x: number, y: number, size: readonly [number, number]): [number, number] {
  return [(x + size[0] / 2) / size[0], (y + size[1] / 2) / size[1]];
}

/** The tabletop slab thickness, and how far the table frame reaches down to the floor. */
export function tableLegHeight(cell: CellWire): number {
  return Math.max(0, cell.table.world_se3_top.translation[2] - cell.floor_z_m);
}
