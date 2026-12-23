import { runnerReads } from "../../lib/runnerReads";
import { NumberField, RangeField, type SectionProps, inUnit } from "./shared";
import { Button, Section, Switch } from "@vitavision/ui";

/** The dropout window a scenario without one gets (s). */
const NEW_DROPOUT: [number, number] = [0.8, 1.45];

const STAGED_NOTE = "staged-latency";
const ms = (seconds: number) => `${inUnit(seconds, 1000)} ms`;

export function TimingSection({ draft, update }: SectionProps) {
  const reads = runnerReads(draft);
  const occ = reads.image ? draft.render_occlusion_window : null;
  const staged = draft.timing.pipeline_latency;
  const dropouts = draft.timing.dropout_windows;
  const windows = (dropouts.length > 0 ? dropouts : [NEW_DROPOUT]).map(([a, b]) => `${a}–${b} s`).join(", ");

  return (
    <Section title="Camera Timing & Occlusion">
      <div className="flex flex-col gap-3">
        <div className="grid grid-cols-2 gap-2">
          <RangeField
            label="Camera FPS"
            value={draft.timing.camera_fps}
            min={5}
            max={60}
            step={1}
            unit="Hz"
            onChange={(v) =>
              update((c) => ({ ...c, timing: { ...c.timing, camera_fps: v } }))
            }
          />
          <fieldset
            aria-label="Latency"
            disabled={staged != null}
            className="contents"
            {...(staged ? { "aria-describedby": STAGED_NOTE } : {})}
          >
            <RangeField
              label="Delay"
              value={draft.timing.delay_s}
              scale={1000}
              min={0}
              max={200}
              step={5}
              unit="ms"
              disabled={staged != null}
              onChange={(v) =>
                update((c) => ({ ...c, timing: { ...c.timing, delay_s: v } }))
              }
            />
            <RangeField
              label="Timing jitter"
              value={draft.timing.jitter_s}
              scale={1000}
              min={0}
              max={50}
              step={1}
              unit="ms"
              disabled={staged != null}
              onChange={(v) =>
                update((c) => ({ ...c, timing: { ...c.timing, jitter_s: v } }))
              }
            />
          </fieldset>
          {reads.pixelNoise && (
            <RangeField
              label="Pixel noise"
              value={draft.timing.pixel_noise_std_px}
              min={0}
              max={2}
              step={0.05}
              unit="px"
              onChange={(v) =>
                update((c) => ({ ...c, timing: { ...c.timing, pixel_noise_std_px: v } }))
              }
            />
          )}
        </div>
        {staged && (
          <div className="flex flex-col items-start gap-1.5 rounded-control border border-line bg-ground/50 px-2.5 py-2 text-[11px]">
            <p id={STAGED_NOTE} className="leading-snug text-fg">
              Delay and Timing jitter have no effect: this configuration gives its latency by stages (
              <code>timing.pipeline_latency</code>). Exposure {ms(staged.exposure_s)}, readout and transfer{" "}
              {ms(staged.readout_transfer_s)}, inference {ms(staged.inference_mean_s)} ± {ms(staged.inference_jitter_s)},
              transport {ms(staged.transport_s)}. The JSON section changes them.
            </p>
            <Button
              size="sm"
              variant="secondary"
              onClick={() =>
                update((c) => {
                  const { pipeline_latency: _, ...timing } = c.timing;
                  return { ...c, timing };
                })
              }
            >
              Remove the stages and use Delay and Timing jitter
            </Button>
          </div>
        )}
        {reads.image && (
          <Switch
            checked={occ != null}
            onCheckedChange={(on) =>
              update((c) => ({ ...c, render_occlusion_window: on ? [0.8, 1.45] : null }))
            }
            label="Occlusion window (dark EIH frames)"
          />
        )}
        {occ && (
          <div className="grid grid-cols-2 gap-2">
            <NumberField
              label="Start (s)"
              value={occ[0]}
              step={0.05}
              onChange={(v) =>
                update((c) => ({ ...c, render_occlusion_window: [v, occ[1]] }))
              }
            />
            <NumberField
              label="End (s)"
              value={occ[1]}
              step={0.05}
              onChange={(v) =>
                update((c) => ({ ...c, render_occlusion_window: [occ[0], v] }))
              }
            />
          </div>
        )}
        <Switch
          checked={dropouts.length > 0}
          onCheckedChange={(on) =>
            update((c) => ({
              ...c,
              timing: { ...c.timing, dropout_windows: on ? [NEW_DROPOUT] : [] },
            }))
          }
          label={`Transport dropout window (${windows})`}
        />
      </div>
    </Section>
  );
}
