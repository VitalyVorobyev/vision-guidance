import { configFamily, familyFlags } from "../../lib/runFamily";
import { Section, Switch } from "@vitavision/ui";
import type { LaserSensorMode } from "../../types/api";
import { runnerReads } from "../../lib/runnerReads";
import { ChoiceGroup } from "../ChoiceGroup";
import { RangeField, defaultLaserConfig, type SectionProps } from "./shared";

const EIH_MISMATCH_FIELDS: {
  key: "eih_dx_mm" | "eih_dy_mm" | "eih_dz_mm" | "eih_dyaw_deg";
  label: string;
  limit: number;
  step: number;
  unit: string;
}[] = [
  { key: "eih_dx_mm", label: "EIH ΔX", limit: 10, step: 0.5, unit: "mm" },
  { key: "eih_dy_mm", label: "EIH ΔY", limit: 10, step: 0.5, unit: "mm" },
  { key: "eih_dz_mm", label: "EIH ΔZ", limit: 15, step: 0.5, unit: "mm" },
  { key: "eih_dyaw_deg", label: "EIH ΔYaw", limit: 5, step: 0.25, unit: "°" },
];

export function MismatchSection({ draft, update }: SectionProps) {
  const isLaser = familyFlags(configFamily(draft)).laser;
  if (!runnerReads(draft).handEyeError) return null;

  return (
    <Section title="Unmodeled Calibration Mismatch">
      <div className="flex flex-col gap-2">
        <div className="grid grid-cols-2 gap-2">
          {EIH_MISMATCH_FIELDS.map(({ key, label, limit, step, unit }) => (
            <RangeField
              key={key}
              label={label}
              value={draft.calibration_mismatch[key]}
              min={-limit}
              max={limit}
              step={step}
              unit={unit}
              onChange={(v) =>
                update((c) => ({
                  ...c,
                  calibration_mismatch: { ...c.calibration_mismatch, [key]: v },
                }))
              }
            />
          ))}
        </div>
        {isLaser && (
          <div className="mt-1 grid grid-cols-2 gap-2 border-t border-line pt-2">
            <RangeField
              label="Laser tilt"
              value={draft.laser_mismatch.normal_tilt_deg}
              min={-5}
              max={5}
              step={0.25}
              unit="°"
              onChange={(v) =>
                update((c) => ({
                  ...c,
                  laser_mismatch: { ...c.laser_mismatch, normal_tilt_deg: v },
                }))
              }
            />
            <RangeField
              label="Laser offset"
              value={draft.laser_mismatch.offset_mm}
              min={-10}
              max={10}
              step={0.5}
              unit="mm"
              onChange={(v) =>
                update((c) => ({
                  ...c,
                  laser_mismatch: { ...c.laser_mismatch, offset_mm: v },
                }))
              }
            />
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
                <RangeField
                  label="Ghost stripe"
                  value={(draft.laser ?? defaultLaserConfig(draft)).hazards.ghost_reflection_strength}
                  scale={100}
                  min={0}
                  max={100}
                  step={5}
                  unit="%"
                  onChange={(v) =>
                    update((c) => {
                      const l = defaultLaserConfig(c);
                      return {
                        ...c,
                        laser: { ...l, hazards: { ...l.hazards, ghost_reflection_strength: v } },
                      };
                    })
                  }
                />
                <RangeField
                  label="Spatter sparks"
                  value={(draft.laser ?? defaultLaserConfig(draft)).hazards.spatter_blob_count}
                  min={0}
                  max={12}
                  step={1}
                  unit=""
                  onChange={(v) =>
                    update((c) => {
                      const l = defaultLaserConfig(c);
                      return {
                        ...c,
                        laser: { ...l, hazards: { ...l.hazards, spatter_blob_count: v } },
                      };
                    })
                  }
                />
              </div>
            </div>
          </div>
        )}
      </div>
    </Section>
  );
}
