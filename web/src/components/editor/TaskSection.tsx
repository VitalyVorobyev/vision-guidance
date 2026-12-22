import { configFamily, familyFlags } from "../../lib/runFamily";
import { Field, NumberInput, Section, Switch } from "@vitavision/ui";
import type { FidelityTier } from "../../types/api";
import { ChoiceGroup } from "../ChoiceGroup";
import { OptionalNumberField, type SectionProps } from "./shared";

export function TaskSection({ draft, update }: SectionProps) {
  const isLaser = familyFlags(configFamily(draft)).laser;
  return (
    <div className="flex flex-col gap-4">
      <Section title="Execution & Fidelity">
        <div className="flex flex-col gap-3">
          <Field as="group" label="Fidelity tier">
            <ChoiceGroup<FidelityTier>
              ariaLabel="Fidelity tier"
              value={draft.fidelity}
              options={[
                { value: "analytical", label: "Tier A · Analytical", disabled: isLaser || draft.object_follow != null },
                { value: "synthetic_image", label: "Tier B · Synthetic" },
              ]}
              onValueChange={(v) => update((c) => ({ ...c, fidelity: v }))}
              columns={2}
            />
          </Field>
          <div className="grid grid-cols-3 gap-2">
            <Field label="Duration (s)">
              <NumberInput
                value={draft.duration_s}
                min={0.2}
                max={30}
                step={0.2}
                onValueChange={(v) => update((c) => ({ ...c, duration_s: v }))}
              />
            </Field>
            <Field label="dt (s)">
              <NumberInput
                value={draft.dt_s}
                min={0.002}
                max={0.05}
                step={0.002}
                onValueChange={(v) => update((c) => ({ ...c, dt_s: v }))}
              />
            </Field>
            <Field label="Seed">
              <NumberInput
                value={draft.seed}
                min={0}
                max={999999}
                step={1}
                onValueChange={(v) => update((c) => ({ ...c, seed: Math.max(0, Math.round(v)) }))}
              />
            </Field>
          </div>
        </div>
      </Section>

      <Section title="Acceptance Gates">
        <div className="flex flex-col gap-2">
          <OptionalNumberField
            label="Max cross-track RMS (mm)"
            value={draft.gate.max_cross_track_rms_mm}
            min={0.1}
            max={25}
            step={0.1}
            onChange={(v) =>
              update((c) => ({ ...c, gate: { ...c.gate, max_cross_track_rms_mm: v } }))
            }
          />
          <OptionalNumberField
            label={isLaser ? "Max normal error RMS (°)" : "Max yaw RMS (°)"}
            value={draft.gate.max_yaw_rms_deg}
            min={0.1}
            max={30}
            step={0.2}
            onChange={(v) => update((c) => ({ ...c, gate: { ...c.gate, max_yaw_rms_deg: v } }))}
          />
          <OptionalNumberField
            label="Max standoff RMS (mm)"
            value={draft.gate.max_standoff_rms_mm ?? null}
            min={0.1}
            max={25}
            step={0.1}
            onChange={(v) =>
              update((c) => ({ ...c, gate: { ...c.gate, max_standoff_rms_mm: v } }))
            }
            tip="Required for 3D laser triangulation runs (E5) to bound depth calibration drift."
          />
          <OptionalNumberField
            label="Max final pos error (mm)"
            value={draft.gate.max_final_pos_mm}
            min={0.1}
            max={25}
            step={0.1}
            onChange={(v) => update((c) => ({ ...c, gate: { ...c.gate, max_final_pos_mm: v } }))}
          />
          <Switch
            checked={draft.gate.expect_stopped}
            onCheckedChange={(v) =>
              update((c) => ({ ...c, gate: { ...c.gate, expect_stopped: v } }))
            }
            label="Require latched safe stop before end"
          />
        </div>
      </Section>
    </div>
  );
}
