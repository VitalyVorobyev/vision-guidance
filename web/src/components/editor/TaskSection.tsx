import { useState } from "react";
import { configFamily, familyFlags, fidelityOf } from "../../lib/runFamily";
import { useEditorStore } from "../../store/useEditorStore";
import { Field, Section } from "@vitavision/ui";
import type { FidelityTier, StopCause } from "../../types/api";
import { STOP_CAUSE_TEXT } from "../../lib/runModel";
import { runnerReads, unmeasuredLimits } from "../../lib/runnerReads";
import { ChoiceGroup } from "../ChoiceGroup";
import { NumberField, OptionalNumberField, type SectionProps } from "./shared";

const LIMIT_NAMES = { max_yaw_rms_deg: "the yaw error", max_tilt_rms_deg: "the tilt", max_normal_rms_deg: "the normal error" };

export function TaskSection({ draft, update }: SectionProps) {
  const { laser: isLaser, objectFollow } = familyFlags(configFamily(draft));
  const changeTask = useEditorStore((s) => s.changeTask);
  // The seed in use when a larger one than the page can hold was typed.
  const [keptSeed, setKeptSeed] = useState<number | null>(null);
  return (
    <div className="flex flex-col gap-4">
      <Section title="Execution & Fidelity">
        <div className="flex flex-col gap-3">
          <Field as="group" label="Fidelity tier">
            <ChoiceGroup<FidelityTier>
              ariaLabel="Fidelity tier"
              value={fidelityOf(draft)}
              options={[
                // These two tasks have images only, and no such setting.
                { value: "analytical", label: "Tier A · Analytical", disabled: isLaser || objectFollow },
                { value: "synthetic_image", label: "Tier B · Synthetic" },
              ]}
              onValueChange={(v) => void changeTask({ fidelity: v })}
              columns={2}
            />
          </Field>
          <div className="grid grid-cols-3 gap-2">
            <NumberField
              label="Duration (s)"
              value={draft.duration_s}
              step={0.2}
              onChange={(v) => update((c) => ({ ...c, duration_s: v }))}
            />
            <NumberField
              label="dt (s)"
              value={draft.dt_s}
              step={0.002}
              onChange={(v) => update((c) => ({ ...c, dt_s: v }))}
            />
            <NumberField
              label="Seed"
              value={draft.seed}
              step={1}
              error={
                keptSeed === draft.seed
                  ? `The largest seed this page keeps exactly is ${Number.MAX_SAFE_INTEGER}. The seed is still ${keptSeed}.`
                  : undefined
              }
              onChange={(v) => {
                const tooLarge = v > Number.MAX_SAFE_INTEGER;
                setKeptSeed(tooLarge ? draft.seed : null);
                if (!tooLarge) update((c) => ({ ...c, seed: v }));
              }}
            />
          </div>
        </div>
      </Section>

      <Section title="Acceptance Gates">
        <div className="flex flex-col gap-2">
          <OptionalNumberField
            label="Max cross-track RMS (mm)"
            value={draft.gate.max_cross_track_rms_mm}
            step={0.1}
            start={0.2}
            onChange={(v) =>
              update((c) => ({ ...c, gate: { ...c.gate, max_cross_track_rms_mm: v } }))
            }
          />
          {(runnerReads(draft).normalGate || draft.gate.max_normal_rms_deg != null) && (
            <OptionalNumberField
              label="Max normal error RMS (°)"
              value={draft.gate.max_normal_rms_deg ?? null}
              step={0.2}
              start={0.3}
              onChange={(v) =>
                update((c) => ({ ...c, gate: { ...c.gate, max_normal_rms_deg: v } }))
              }
              tip="Angle between the tool axis and the surface normal."
            />
          )}
          {(runnerReads(draft).yawGate || draft.gate.max_yaw_rms_deg != null) && (
            <OptionalNumberField
              label={isLaser ? "Max rotation about normal RMS (°)" : "Max yaw RMS (°)"}
              value={draft.gate.max_yaw_rms_deg}
              step={0.2}
              start={0.3}
              onChange={(v) => update((c) => ({ ...c, gate: { ...c.gate, max_yaw_rms_deg: v } }))}
            />
          )}
          {(runnerReads(draft).tiltGate || draft.gate.max_tilt_rms_deg != null) && (
            <OptionalNumberField
              label="Max tilt RMS (°)"
              value={draft.gate.max_tilt_rms_deg ?? null}
              step={0.2}
              start={0.3}
              onChange={(v) => update((c) => ({ ...c, gate: { ...c.gate, max_tilt_rms_deg: v } }))}
              tip="Lean of the tool along and across the path together. The yaw has its own limit."
            />
          )}
          {unmeasuredLimits(draft).length > 0 && (
            <p className="text-xs text-fg">
              This kind of run does not measure{" "}
              {unmeasuredLimits(draft).map((key) => LIMIT_NAMES[key]).join(" and ")}, so it fails while such a limit is set.
            </p>
          )}
          <OptionalNumberField
            label="Max standoff RMS (mm)"
            value={draft.gate.max_standoff_rms_mm ?? null}
            step={0.1}
            start={0.2}
            onChange={(v) =>
              update((c) => ({ ...c, gate: { ...c.gate, max_standoff_rms_mm: v } }))
            }
            tip="Required for 3D laser triangulation runs (E5) to bound depth calibration drift."
          />
          <OptionalNumberField
            label="Max final pos error (mm)"
            value={draft.gate.max_final_pos_mm}
            step={0.1}
            start={0.2}
            onChange={(v) => update((c) => ({ ...c, gate: { ...c.gate, max_final_pos_mm: v } }))}
          />
          <Field label="Safe stop">
            <select
              aria-label="Safe stop"
              value={draft.gate.expect_stopped ?? ""}
              onChange={(e) => {
                const cause = (e.target.value || undefined) as StopCause | undefined;
                update((c) => {
                  // The limits up to the loss of the observation need a stop because of it.
                  const {
                    expect_stopped: _,
                    view_lost_from_start: fromStart,
                    max_cross_track_before_event_mm: crossTrack,
                    max_yaw_before_event_deg: yaw,
                    ...gate
                  } = c.gate;
                  if (!cause) return { ...c, gate };
                  if (cause !== "observation_lost") return { ...c, gate: { ...gate, expect_stopped: cause } };
                  return {
                    ...c,
                    gate: {
                      ...gate,
                      expect_stopped: cause,
                      view_lost_from_start: fromStart,
                      max_cross_track_before_event_mm: crossTrack,
                      max_yaw_before_event_deg: yaw,
                    },
                  };
                });
              }}
              className="h-7 w-full rounded-control border border-line bg-ground px-2 text-xs text-fg focus:border-signal focus:outline-none"
            >
              <option value="">A stop fails the run</option>
              {Object.entries(STOP_CAUSE_TEXT).map(([cause, text]) => (
                <option key={cause} value={cause}>
                  Required because of {text}
                </option>
              ))}
            </select>
          </Field>
          {draft.gate.expect_stopped === "observation_lost" && (
            <>
              <OptionalNumberField
                label="Max cross-track before the loss (mm)"
                value={draft.gate.max_cross_track_before_event_mm ?? null}
                step={0.1}
                start={1}
                onChange={(v) =>
                  update((c) => ({ ...c, gate: { ...c.gate, max_cross_track_before_event_mm: v ?? undefined } }))
                }
                tip="RMS over the last 0.3 s before the scenario drops the frames or covers the view."
              />
              <OptionalNumberField
                label="Max yaw before the loss (°)"
                value={draft.gate.max_yaw_before_event_deg ?? null}
                step={0.1}
                start={1}
                onChange={(v) =>
                  update((c) => ({ ...c, gate: { ...c.gate, max_yaw_before_event_deg: v ?? undefined } }))
                }
                tip="RMS over the last 0.3 s before the scenario drops the frames or covers the view."
              />
            </>
          )}
        </div>
      </Section>
    </div>
  );
}
