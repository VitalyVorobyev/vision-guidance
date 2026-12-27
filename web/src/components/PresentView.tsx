/**
 * Presentation mode (`?present=1`): the lit cell full-bleed, the lead camera's synthetic image
 * with its overlay in a corner, and a caption that says what is shown and at which evidence
 * tier. No controls. The capture script (`web/scripts/capture-media.mjs`) drives the playhead
 * through `window.__vgStore` and orbits the view through `window.__vgView`.
 */

import { useEffect } from "react";
import { useCellStore } from "../store/useCellStore";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { useViewStore } from "../store/useViewStore";
import { FIDELITY_NAME } from "../lib/scenarioBrowser";
import { seedText } from "../lib/runModel";
import { runName } from "../lib/runName";
import { FrameView } from "./CameraInset";
import { frameScene } from "../lib/frameOverlay";
import { ERROR_SCALE, SIGMA_SCALE, frameStepFor } from "../lib/g7Story";
import { isStaticCamera, measuredStats, occluderWindow, trackerCamera } from "../lib/objectFollow";
import type { ShapePreset } from "../types/api";
import { ErrorCallout } from "./ErrorCallout";
import { Viewport3D } from "./Viewport3D";
import { G7StatusStrip } from "./G7StatusStrip";

declare global {
  interface Window {
    __vgStore?: typeof useGuidanceStore;
    __vgView?: typeof useViewStore;
    /** The capture step whose frame the viewer requests at step `k` (media capture waits for it). */
    __vgFrameStep?: (k: number) => number;
  }
}

const CAMERA_CAPTION = {
  eih: "Wrist camera",
  ext: "Overhead camera",
} as const;
/** G8: the external camera is the static camera that guides the tool. */
const STATIC_CAMERA_CAPTION = {
  eih: "Wrist camera",
  ext: "Static camera",
} as const;

/** `shape`: the workpiece asked for in the address. `short`: a caption that can be read in a small image. */
export function PresentView({ shape, short }: { shape?: ShapePreset | undefined; short?: boolean | undefined }) {
  const runData = useGuidanceStore((s) => s.runData);
  const follow = measuredStats(runData?.object_follow?.follow);
  const frame = useGuidanceStore((s) => s.frameData);
  const scenarios = useGuidanceStore((s) => s.scenarios);
  const error = useGuidanceStore((s) => s.error);
  const forceMeshes = useCellStore((s) => s.forceMeshes);

  useEffect(() => {
    // Media capture needs the real meshes whatever the frame rate, and the photo look.
    forceMeshes();
    // Not the remembered Studio preferences: the bare 3D view hides guides by itself.
    useViewStore.setState({ presenting: true, viewpoint: "orbit" });
    window.__vgStore = useGuidanceStore;
    window.__vgView = useViewStore;
    window.__vgFrameStep = (k) => {
      const run = useGuidanceStore.getState().runData;
      return run ? frameStepFor(run.log.steps, k, run.capture_stride_steps) : k;
    };
    return () => {
      delete window.__vgStore;
      delete window.__vgView;
      delete window.__vgFrameStep;
    };
  }, [forceMeshes]);

  const sc = scenarios.find((d) => d.slug === runData?.log.scenario_id);
  const called = sc && runData && runName(runData, sc.title);
  const tierB = runData?.log.fidelity === "synthetic_image";
  const staticCam = isStaticCamera(runData);

  return (
    <div className="relative h-screen w-screen overflow-hidden bg-ground" data-present-ready={runData && (frame || runData.no_scene !== undefined) ? "1" : "0"}>
      <Viewport3D bare />

      {error && (
        <ErrorCallout
          title="The run failed"
          messages={error.messages}
          className="absolute top-4 left-1/2 w-[min(560px,90vw)] -translate-x-1/2 bg-surface"
        />
      )}

      {called && short && (
        <div className="pointer-events-none absolute top-4 left-4 rounded-control bg-black/55 px-4 py-2.5 text-white">
          <div className="text-[26px] leading-tight font-semibold tracking-tight wrap-anywhere">{called.name}</div>
          {called.from && <div className="mt-0.5 text-[18px] text-white/85 wrap-anywhere">{called.from}</div>}
          <div className="mt-0.5 text-[18px] text-white/85">
            Simulated{tierB && ", with images drawn by a program"}
          </div>
        </div>
      )}
      {called && !short && (
        <div
          className={`pointer-events-none absolute top-4 left-4 ${runData.object_follow?.scene ? "max-w-[64%]" : "max-w-[46%]"} rounded-control bg-black/45 px-3 py-2 text-white backdrop-blur-sm`}
        >
          <div className="text-[13px] font-semibold tracking-tight wrap-anywhere">
            {called.name}
          </div>
          {called.from && <div className="mt-0.5 text-[11px] text-white/80 wrap-anywhere">{called.from}</div>}
          <div className="mt-0.5 text-[11px] text-white/80">
            {FIDELITY_NAME[runData.log.fidelity] ?? runData.log.fidelity}
            {tierB && " (rendered, not a real camera)"} · seed {seedText(runData.log.seed)}
            {!!runData.changes?.length && ` · changed: ${runData.changes.join("; ")}`}
          </div>
          {shape && sc.settings.shape_preset === null && (
            <div className="mt-0.5 text-[11px] text-white/80">
              This scenario has a workpiece of its own: shape={shape} in the address has no effect.
            </div>
          )}
          {runData.object_follow && (
            <>
              <div className="mt-0.5 text-[11px] text-white/80">
                Solid part: true pose · cyan wireframe: the tracker's estimate, its 3σ drawn ×{SIGMA_SCALE} · lime
                arrow: {staticCam ? "tool" : "camera"}-to-goal error ×{ERROR_SCALE}
                {occluderWindow(runData) && " · dark pane: the occluder"}
                {!staticCam &&
                  follow &&
                  ` · steady follow error ${follow.rms_mm.toFixed(2)} mm RMS at the part`}
              </div>
              <div className="mt-1.5">
                <G7StatusStrip run={runData} variant="present" />
              </div>
            </>
          )}
        </div>
      )}

      {frame && (
        <figure
          className="absolute right-4 bottom-4 w-[34%] max-w-[560px] overflow-hidden rounded-control border border-white/20 bg-black shadow-xl"
          aria-label="Camera image"
        >
          <div className="relative w-full" style={{ aspectRatio: `${frame.width} / ${frame.height}` }}>
            <FrameView
              frame={frame}
              pose={runData?.pose_reach}
              detect={frame.camera === trackerCamera(runData) ? runData?.log.steps[frame.step_index]?.object_pose?.detect : null}
              scene={frameScene(runData, frame)}
            />
          </div>
          <figcaption
            className={`flex items-center justify-between bg-black/80 px-2 py-1 text-white/85 ${short ? "text-[18px]" : "text-[11px]"}`}
          >
            <span>{(staticCam ? STATIC_CAMERA_CAPTION : CAMERA_CAPTION)[frame.camera]} · what perception sees</span>
            <span className="font-mono text-white/60">t {(frame.sim_time_s ?? 0).toFixed(2)} s</span>
          </figcaption>
        </figure>
      )}
    </div>
  );
}
