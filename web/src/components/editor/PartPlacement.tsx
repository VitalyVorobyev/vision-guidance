import { NumberField, type SectionProps } from "./shared";

/** Where the part lies on the table at the start. */
export function PartPoseFields({ draft, update }: SectionProps) {
  return (
    <div className="grid grid-cols-3 gap-2">
      <NumberField
        label="Part X (mm)"
        value={draft.initial_object_pose.x_m}
        scale={1000}
        step={2}
        onChange={(v) =>
          update((c) => ({
            ...c,
            initial_object_pose: { ...c.initial_object_pose, x_m: v },
          }))
        }
      />
      <NumberField
        label="Part Y (mm)"
        value={draft.initial_object_pose.y_m}
        scale={1000}
        step={2}
        onChange={(v) =>
          update((c) => ({
            ...c,
            initial_object_pose: { ...c.initial_object_pose, y_m: v },
          }))
        }
      />
      <NumberField
        label="Part yaw (°)"
        value={draft.initial_object_pose.yaw_rad}
        scale={180 / Math.PI}
        step={5}
        onChange={(v) =>
          update((c) => ({
            ...c,
            initial_object_pose: {
              ...c.initial_object_pose,
              yaw_rad: v,
            },
          }))
        }
      />
    </div>
  );
}

/** Height and tilt of the plane the part lies on. */
export function PartPlaneFields({ draft, update }: SectionProps) {
  return (
    <div className="grid grid-cols-3 gap-2">
      <NumberField
        label="Elevation (mm)"
        value={draft.part_elevation_mm ?? 0}
        step={5}
        onChange={(v) => update((c) => ({ ...c, part_elevation_mm: v }))}
      />
      <NumberField
        label="Plane roll (°)"
        value={draft.part_tilt_deg?.[0] ?? 0}
        step={1}
        onChange={(v) =>
          update((c) => ({
            ...c,
            part_tilt_deg: [v, c.part_tilt_deg?.[1] ?? 0],
          }))
        }
      />
      <NumberField
        label="Plane pitch (°)"
        value={draft.part_tilt_deg?.[1] ?? 0}
        step={1}
        onChange={(v) =>
          update((c) => ({
            ...c,
            part_tilt_deg: [c.part_tilt_deg?.[0] ?? 0, v],
          }))
        }
      />
    </div>
  );
}
