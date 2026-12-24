import type { FrameResponse } from "../types/api";

/** This page is the hosted demo: recorded runs, no server (`bun run build:demo`). */
export const DEMO = import.meta.env.MODE === "demo";

/** The camera image of a frame as an image source. */
export function frameSrc(frame: Pick<FrameResponse, "png_base64" | "image_url">): string {
  return frame.image_url ?? `data:image/png;base64,${frame.png_base64}`;
}
