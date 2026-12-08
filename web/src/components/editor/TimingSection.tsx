import type { SectionProps } from "./shared";
import { Field, NumberInput, Section, Slider, Switch } from "@vitavision/ui";

export function TimingSection({ draft, update }: SectionProps) {
  const occ = draft.render_occlusion_window;
  const drop = draft.timing.dropout_windows[0] ?? null;

  return (
    <Section title="Camera Timing & Occlusion">
      <div className="flex flex-col gap-3">
        <div className="grid grid-cols-2 gap-2">
          <Field label="Camera FPS">
            <Slider
              value={draft.timing.camera_fps}
              min={5}
              max={60}
              step={1}
              readout={`${draft.timing.camera_fps.toFixed(0)} Hz`}
              onValueChange={(v) =>
                update((c) => ({ ...c, timing: { ...c.timing, camera_fps: v } }))
              }
            />
          </Field>
          <Field label="Delay">
            <Slider
              value={Math.round(draft.timing.delay_s * 1000)}
              min={0}
              max={200}
              step={5}
              readout={`${Math.round(draft.timing.delay_s * 1000)} ms`}
              onValueChange={(v) =>
                update((c) => ({ ...c, timing: { ...c.timing, delay_s: v / 1000 } }))
              }
            />
          </Field>
          <Field label="Timing jitter">
            <Slider
              value={Math.round(draft.timing.jitter_s * 1000)}
              min={0}
              max={50}
              step={1}
              readout={`${Math.round(draft.timing.jitter_s * 1000)} ms`}
              onValueChange={(v) =>
                update((c) => ({ ...c, timing: { ...c.timing, jitter_s: v / 1000 } }))
              }
            />
          </Field>
          <Field label="Pixel noise">
            <Slider
              value={draft.timing.pixel_noise_std_px}
              min={0}
              max={2}
              step={0.05}
              readout={`${draft.timing.pixel_noise_std_px.toFixed(2)} px`}
              onValueChange={(v) =>
                update((c) => ({ ...c, timing: { ...c.timing, pixel_noise_std_px: v } }))
              }
            />
          </Field>
        </div>
        <Switch
          checked={occ != null}
          onCheckedChange={(on) =>
            update((c) => ({ ...c, render_occlusion_window: on ? [0.8, 1.45] : null }))
          }
          label="Occlusion window (dark EIH frames)"
        />
        {occ && (
          <div className="grid grid-cols-2 gap-2">
            <Field label="Start (s)">
              <NumberInput
                value={occ[0]}
                min={0}
                max={draft.duration_s}
                step={0.05}
                onValueChange={(v) =>
                  update((c) => ({ ...c, render_occlusion_window: [v, occ[1]] }))
                }
              />
            </Field>
            <Field label="End (s)">
              <NumberInput
                value={occ[1]}
                min={0.05}
                max={draft.duration_s}
                step={0.05}
                onValueChange={(v) =>
                  update((c) => ({ ...c, render_occlusion_window: [occ[0], v] }))
                }
              />
            </Field>
          </div>
        )}
        <Switch
          checked={drop != null}
          onCheckedChange={(on) =>
            update((c) => ({
              ...c,
              timing: { ...c.timing, dropout_windows: on ? [[0.8, 1.45]] : [] },
            }))
          }
          label="Transport dropout window (0.8–1.45 s)"
        />
      </div>
    </Section>
  );
}
