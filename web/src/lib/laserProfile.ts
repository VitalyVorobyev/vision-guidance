import type { StepRecord } from "../types/api";

type Vec3 = [number, number, number];

/** One laser profile as the inset draws it: `vMm` along the lit line, `zMm` square to it. */
export interface ProfileView {
  coords: { vMm: number; zMm: number }[];
  /** Index of the lowest point. */
  minIdx: number;
  /**
   * Whether `zMm` is a height above the surface. Without a measured normal it is the distance from
   * the lit line within the light sheet, which is inclined, so it is no depth.
   */
  normalKnown: boolean;
}

const dot = (a: Vec3, b: Vec3) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const minus = (a: Vec3, b: Vec3, k = 1): Vec3 => [a[0] - k * b[0], a[1] - k * b[1], a[2] - k * b[2]];
const unit = (a: Vec3): Vec3 | null => {
  const len = Math.hypot(...a);
  return len > 1e-6 ? [a[0] / len, a[1] / len, a[2] / len] : null;
};
const mean = (pts: Vec3[]): Vec3 => {
  const s = pts.reduce<Vec3>((acc, p) => [acc[0] + p[0], acc[1] + p[1], acc[2] + p[2]], [0, 0, 0]);
  return [s[0] / pts.length, s[1] / pts.length, s[2] / pts.length];
};

/** The profile of `step` in the plane of its lit line; `null` without a profile. */
export function profileView(step: StepRecord | undefined): ProfileView | null {
  const pts = step?.profile_3d_world_m ?? [];
  if (pts.length < 4) return null;
  const flank = Math.max(2, Math.floor(pts.length / 5));
  const left = mean(pts.slice(0, flank));
  const right = mean(pts.slice(pts.length - flank));
  const along = unit(minus(right, left));
  if (!along) return null;
  const mid = mean([left, right]);
  const square = (a: Vec3) => minus(a, along, dot(a, along));

  const normal = step?.estimated_normal_world;
  const measured = normal ? unit(square(normal)) : null;
  // Without a normal: the side on which the profile leaves the lit line, up towards the camera.
  let up = measured;
  if (!up) {
    const off = pts.map((p) => square(minus(p, mid)));
    up = unit(off.reduce((a, b) => (Math.hypot(...b) > Math.hypot(...a) ? b : a)));
    const camera = step?.assumed_world_se3_cam?.translation;
    if (up && camera && dot(up, minus(camera as Vec3, mid)) < 0) up = [-up[0], -up[1], -up[2]];
  }

  const coords = pts.map((p) => {
    const r = minus(p, mid);
    return { vMm: dot(r, along) * 1000, zMm: up ? dot(r, up) * 1000 : 0 };
  });
  const minIdx = coords.reduce((best, c, i) => (c.zMm < coords[best]!.zMm ? i : best), 0);
  return { coords, minIdx, normalKnown: measured !== null };
}
