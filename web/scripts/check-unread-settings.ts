/**
 * Checks the table of settings that a run does not read (`src/lib/allSettings.ts`): for every kind
 * of run it changes all settings that the form hides, and the steps of the run must stay the same.
 *
 * Start `cargo run --release -p vg-server`, then `bun scripts/check-unread-settings.ts` in `web/`.
 * `VG_SERVER` names another address. The exit code is 1 if a run reads a setting that is hidden.
 */

import { type JsonSchema, fieldAt, getAtPath, setAtPath } from "@vitavision/forms";
import { LEFT_OUT, unreadSettings } from "../src/lib/allSettings";
import type { ScenarioConfig } from "../src/types/api";

const SERVER = process.env.VG_SERVER ?? "http://127.0.0.1:8787";
const CONTOUR = "e4_eye_in_hand_contour_follow";

/** Scenario, seconds to run, and what differs from the preset. */
const RUNS: [slug: string, seconds: number, change?: (cfg: ScenarioConfig) => Partial<ScenarioConfig>][] = [
  ["e0_ibvs_converge", 2],
  [CONTOUR, 2, () => ({ fidelity: "analytical" })],
  [CONTOUR, 2],
  [CONTOUR, 1, (cfg) => ({ render: { ...cfg.render, shading: "photometric", noise_std_dn: 2 } })],
  ["e5_tilted_plane_laser", 2],
  ["e5_cross_sensor_calib_watchdog", 2],
  ["e5_overhead_guided_laser_lock", 2],
  ["g1_pose_reach_nominal", 2],
  ["g1_pose_reach_nominal", 2, () => ({ fidelity: "synthetic_image" })],
  ["g7_occlusion_reacquire", 4],
  ["g8_static_guide", 2],
];

const get = async (path: string) => {
  const answer = await fetch(SERVER + path);
  if (!answer.ok) throw new Error(`${path}: ${await answer.text()}`);
  return answer.json();
};

interface Refusal { path: string; text: string }

/** The steps of the run without the time of the computer, or what the server refuses. */
async function run(config: ScenarioConfig): Promise<{ steps?: string[]; refused: Refusal[] }> {
  const answer = await fetch(`${SERVER}/api/run-config`, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ config }),
  });
  const body = await answer.json();
  if (answer.ok) return { steps: body.log.steps.map((s: object) => JSON.stringify(s, (k, v) => (k.includes("wall") ? undefined : v))), refused: [] };
  if (!body.validation_errors) throw new Error(JSON.stringify(body));
  return { refused: body.validation_errors };
}

/** Paths of the numbers and switches at and below `path`. */
function leaves(value: unknown, path: string): string[] {
  if (value !== null && typeof value === "object") {
    return Object.entries(value).flatMap(([key, v]) => leaves(v, `${path}.${key}`));
  }
  return typeof value === "number" || typeof value === "boolean" ? [path] : [];
}

function changed(schema: JsonSchema, cfg: ScenarioConfig, paths: string[]): ScenarioConfig {
  return paths.reduce((c, path) => {
    const value = getAtPath(cfg, path) as number | boolean;
    const whole = JSON.stringify(fieldAt(schema, path, schema, cfg)?.schema.type ?? "").includes("integer");
    return setAtPath(c, path, typeof value === "boolean" ? !value : whole ? value + 1 : value * 1.1 + 0.013) as ScenarioConfig;
  }, cfg);
}

const schema: JsonSchema = await get("/api/scenario-schema");
let wrong = 0;
for (const [slug, seconds, change] of RUNS) {
  const preset: ScenarioConfig = await get(`/api/scenarios/${slug}/config`);
  const cfg = { ...preset, duration_s: Math.min(preset.duration_s, seconds), ...change?.(preset) };
  const before = await run(cfg);
  if (!before.steps) throw new Error(`${slug}: ${before.refused.map((r) => r.text).join("; ")}`);

  const hidden = [...unreadSettings(schema, cfg), ...LEFT_OUT.filter((path) => path !== "id")];
  let paths = [...new Set(hidden.flatMap((path) => leaves(getAtPath(cfg, path), path)))];
  const all = paths.length;
  const refused: string[] = [];
  let after = await run(changed(schema, cfg, paths));
  while (!after.steps) {
    // A refused value is not compared: the server says itself that it has no effect or no such value.
    const at = (path: string) => after.refused.some((r) => (r.path ? `${path}.`.startsWith(`${r.path}.`) || r.path.startsWith(`${path}.`) : r.text.includes(path)));
    const kept = paths.filter((path) => !at(path));
    if (kept.length === paths.length) throw new Error(`${slug}: ${after.refused.map((r) => r.text).join("; ")}`);
    refused.push(...paths.filter(at));
    paths = kept;
    after = await run(changed(schema, cfg, paths));
  }
  const same = (steps?: string[]) => steps?.join() === before.steps!.join();
  console.log(`${slug} ${JSON.stringify(change ? Object.keys(change(preset)) : [])}: ${paths.length} of ${all} changed, ${same(after.steps) ? "same steps" : "OTHER STEPS"}`);
  if (refused.length > 0) console.log(`  not compared, refused: ${refused.join(", ")}`);
  if (same(after.steps)) continue;
  wrong++;
  for (const block of hidden) {
    const own = paths.filter((path) => `${path}.`.startsWith(`${block}.`));
    if (own.length === 0) continue;
    const alone = await run(changed(schema, cfg, own));
    if (alone.steps && !same(alone.steps)) {
      const k = alone.steps.findIndex((s, i) => s !== before.steps![i]);
      const [a, b] = [JSON.parse(before.steps[k]!), JSON.parse(alone.steps[k]!)];
      const keys = Object.keys(a).filter((key) => JSON.stringify(a[key]) !== JSON.stringify(b[key]));
      console.log(`  reads ${block}: first in step ${k}, ${keys.join(", ")}`);
    }
  }
}
process.exit(wrong > 0 ? 1 : 0);
