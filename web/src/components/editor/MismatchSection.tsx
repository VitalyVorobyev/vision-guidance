import { configFamily, familyFlags } from "../../lib/runFamily";
import { Field, Section, Slider, Switch } from "@vitavision/ui";
import type { LaserSensorMode } from "../../types/api";
import { ChoiceGroup } from "../ChoiceGroup";
import { defaultLaserConfig, type SectionProps } from "./shared";

const EIH_MISMATCH_FIELDS: {
  key: "eih_dx_mm" | "eih_dy_mm" | "eih_dz_mm" | "eih_dyaw_deg";
  label: string;
  limit: number;
  step: number;
  digits: number;
  unit: string;
}[] = [
  { key: "eih_dx_mm", label: "EIH ΔX", limit: 10, step: 0.5, digits: 1, unit: " mm" },
  { key: "eih_dy_mm", label: "EIH ΔY", limit: 10, step: 0.5, digits: 1, unit: " mm" },
  { key: "eih_dz_mm", label: "EIH ΔZ", limit: 15, step: 0.5, digits: 1, unit: " mm" },
  { key: "eih_dyaw_deg", label: "EIH ΔYaw", limit: 5, step: 0.25, digits: 2, unit: "°" },
];

export function MismatchSection({ draft, update }: SectionProps) {
  const isLaser = familyFlags(configFamily(draft)).laser;

  return (
    <Section title="Unmodeled Calibration Mismatch">
      <div className="flex flex-col gap-2">
        <div className="grid grid-cols-2 gap-2">
          {EIH_MISMATCH_FIELDS.map(({ key, label, limit, step, digits, unit }) => (
            <Field key={key} label={label}>
              <Slider
                value={draft.calibration_mismatch[key]}
                min={-limit}
                max={limit}
                step={step}
                readout={`${draft.calibration_mismatch[key].toFixed(digits)}${unit}`}
                onValueChange={(v) =>
                  update((c) => ({
                    ...c,
                    calibration_mismatch: { ...c.calibration_mismatch, [key]: v },
                  }))
                }
              />
            </Field>
          ))}
        </div>
        {isLaser && (
          <div className="mt-1 grid grid-cols-2 gap-2 border-t border-line pt-2">
            <Field label="Laser tilt">
              <Slider
                value={draft.laser_mismatch.normal_tilt_deg}
                min={-5}
                max={5}
                step={0.25}
                readout={`${draft.laser_mismatch.normal_tilt_deg.toFixed(2)}°`}
                onValueChange={(v) =>
                  update((c) => ({
                    ...c,
                    laser_mismatch: { ...c.laser_mismatch, normal_tilt_deg: v },
                  }))
                }
              />
            </Field>
            <Field label="Laser offset">
              <Slider
                value={draft.laser_mismatch.offset_mm}
                min={-10}
                max={10}
                step={0.5}
                readout={`${draft.laser_mismatch.offset_mm.toFixed(1)} mm`}
                onValueChange={(v) =>
                  update((c) => ({
                    ...c,
                    laser_mismatch: { ...c.laser_mismatch, offset_mm: v },
                  }))
                }
              />
            </Field>
            <div className="col-span-2">
              <Switch
                checked={draft.laser_mismatch.force_grazing_incidence}
                onCheckedChange={(v) =>
                  update((c) => ({
                    ...c,
                    laser_mismatch: { ...c.laser_mismatch, force_grazing_incidence: v },
                  }))
                }
                label="Force grazing ray incidence"
              />
            </div>
            <div className="col-span-2 mt-1 flex flex-col gap-2 border-t border-line pt-2">
              <ChoiceGroup<LaserSensorMode>
                ariaLabel="Laser sensor architecture"
                value={(draft.laser ?? defaultLaserConfig(draft)).sensor_mode}
                options={[
                  { value: "wrist_only", label: "Wrist laser" },
                  { value: "overhead_guided", label: "Overhead + lock" },
                  { value: "overhead_watchdog", label: "Watchdog" },
                ]}
                onValueChange={(mode) =>
                  update((c) => ({
                    ...c,
                    laser: { ...defaultLaserConfig(c), sensor_mode: mode },
                  }))
                }
                columns={3}
              />
              <div className="grid grid-cols-2 gap-2">
                <Field label="Ghost stripe">
                  <Slider
                    value={(draft.laser ?? defaultLaserConfig(draft)).hazards.ghost_reflection_strength}
                    min={0}
                    max={1}
                    step={0.05}
                    readout={`${Math.round((draft.laser ?? defaultLaserConfig(draft)).hazards.ghost_reflection_strength * 100)}%`}
                    onValueChange={(v) =>
                      update((c) => {
                        const l = defaultLaserConfig(c);
                        return {
                          ...c,
                          laser: { ...l, hazards: { ...l.hazards, ghost_reflection_strength: v } },
                        };
                      })
                    }
                  />
                </Field>
                <Field label="Spatter sparks">
                  <Slider
                    value={(draft.laser ?? defaultLaserConfig(draft)).hazards.spatter_blob_count}
                    min={0}
                    max={12}
                    step={1}
                    readout={`${(draft.laser ?? defaultLaserConfig(draft)).hazards.spatter_blob_count}`}
                    onValueChange={(v) =>
                      update((c) => {
                        const l = defaultLaserConfig(c);
                        return {
                          ...c,
                          laser: { ...l, hazards: { ...l.hazards, spatter_blob_count: Math.round(v) } },
                        };
                      })
                    }
                  />
                </Field>
              </div>
            </div>
          </div>
        )}
      </div>
    </Section>
  );
}
