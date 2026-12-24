/**
 * The API of the hosted demo. It answers from files next to the page, which
 * `scripts/export-demo.mjs` recorded from a real server. Nothing is computed.
 */

import type { FrameCameraId, FrameResponse, RunRequest, RunResponse } from "../types/api";

/** What the recording holds of a camera image. The pictures of a camera are one file of WebP images in a row. */
export interface RecordedFrame extends Omit<FrameResponse, "run_id" | "png_base64" | "image_url"> {
  /** Where the picture is in that file, in bytes. */
  offset: number;
  bytes: number;
}

async function load(path: string): Promise<Response> {
  const answer = await fetch(`${import.meta.env.BASE_URL}data/${path}`).catch(() => null);
  if (!answer?.ok) throw new Error(`The recording ${path} did not load. Check the connection and load the page again.`);
  return answer;
}

const json = async <T>(path: string): Promise<T> => (await (await load(path)).json()) as T;

/** The last image that was taken at or before `step`. */
export function frameAt(frames: readonly RecordedFrame[], step: number): RecordedFrame | undefined {
  const later = frames.findIndex((f) => f.step_index > step);
  return later < 0 ? frames[frames.length - 1] : frames[Math.max(0, later - 1)];
}

interface Camera {
  frames: RecordedFrame[];
  pictures: ArrayBuffer;
  urls: Map<number, string>;
}

/** Cameras by run id (the slug of its scenario) and camera, loaded once and as a whole, so that playing never waits. */
const cameras = new Map<string, Promise<Camera>>();

function camera(run: string, id: FrameCameraId): Promise<Camera> {
  const key = `${run}/${id}`;
  let found = cameras.get(key);
  if (!found) {
    found = Promise.all([json<RecordedFrame[]>(`${key}.json`), load(`${key}.webps`).then((r) => r.arrayBuffer())]).then(
      ([frames, pictures]) => ({ frames, pictures, urls: new Map() }),
    );
    found.catch(() => cameras.delete(key));
    cameras.set(key, found);
  }
  return found;
}

export const recorded = {
  scenarios: () => json("scenarios.json"),
  allScenarios: () => json("scenarios.json"),
  cells: () => json("cells.json"),
  robot: () => json("robot.json"),
  savedRun: async () => null,
  // With its images, because the run plays as soon as it is here.
  run: async ({ scenario }: RunRequest) => {
    const [run] = await Promise.all([
      json<RunResponse>(`${scenario}/run.json`),
      camera(scenario, "eih"),
      camera(scenario, "ext"),
    ]);
    return run;
  },
  frame: async (runId: string, step: number, id: FrameCameraId): Promise<FrameResponse> => {
    const { frames, pictures, urls } = await camera(runId, id);
    const found = frameAt(frames, step);
    if (!found) throw new Error(`No image of the ${id} camera was recorded.`);
    const { offset, bytes, ...frame } = found;
    let url = urls.get(offset);
    if (!url) {
      url = URL.createObjectURL(new Blob([pictures.slice(offset, offset + bytes)], { type: "image/webp" }));
      urls.set(offset, url);
    }
    return { ...frame, run_id: runId, requested_step_index: step, png_base64: "", image_url: url };
  },
};
