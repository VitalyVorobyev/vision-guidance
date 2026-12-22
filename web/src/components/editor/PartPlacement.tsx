import type { SectionProps } from "./shared";
import { Field, NumberInput } from "@vitavision/ui";

/** Where the part lies on the table at the start. */
export function PartPoseFields({ draft, update }: SectionProps) {
  return (
    <div className="grid grid-cols-3 gap-2">
      <Field label="Part X (mm)">
        <NumberInput
          value={Number((draft.initial_object_pose.x_m * 1000).toFixed(1))}
          min={-150}
          max={150}
          step={2}
          onValueChange={(v) =>
            update((c) => ({
              ...c,
              initial_object_pose: { ...c.initial_object_pose, x_m: v / 1000 },
            }))
          }
        />
      </Field>
      <Field label="Part Y (mm)">
        <NumberInput
          value={Number((draft.initial_object_pose.y_m * 1000).toFixed(1))}
          min={-150}
          max={150}
          step={2}
          onValueChange={(v) =>
            update((c) => ({
              ...c,
              initial_object_pose: { ...c.initial_object_pose, y_m: v / 1000 },
            }))
          }
        />
      </Field>
      <Field label="Part yaw (°)">
        <NumberInput
          value={Number(((draft.initial_object_pose.yaw_rad * 180) / Math.PI).toFixed(1))}
          min={-180}
          max={180}
          step={5}
          onValueChange={(v) =>
            update((c) => ({
              ...c,
              initial_object_pose: {
                ...c.initial_object_pose,
                yaw_rad: (v * Math.PI) / 180,
              },
            }))
          }
        />
      </Field>
    </div>
  );
}

/** Height and tilt of the plane the part lies on. */
export function PartPlaneFields({ draft, update }: SectionProps) {
  return (
    <div className="grid grid-cols-3 gap-2">
      <Field label="Elevation (mm)">
        <NumberInput
          value={draft.part_elevation_mm ?? 0}
          step={5}
          onValueChange={(v) => update((c) => ({ ...c, part_elevation_mm: v }))}
        />
      </Field>
      <Field label="Plane roll (°)">
        <NumberInput
          value={draft.part_tilt_deg?.[0] ?? 0}
          step={1}
          onValueChange={(v) =>
            update((c) => ({
              ...c,
              part_tilt_deg: [v, c.part_tilt_deg?.[1] ?? 0],
            }))
          }
        />
      </Field>
      <Field label="Plane pitch (°)">
        <NumberInput
          value={draft.part_tilt_deg?.[1] ?? 0}
          step={1}
          onValueChange={(v) =>
            update((c) => ({
              ...c,
              part_tilt_deg: [c.part_tilt_deg?.[0] ?? 0, v],
            }))
          }
        />
      </Field>
    </div>
  );
}
