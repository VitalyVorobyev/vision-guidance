import type { SectionProps } from "./shared";
import { Field, NumberInput, Section } from "@vitavision/ui";
import type { ShapePreset } from "../../types/api";
import { onRadioKeyDown, radioTabStop } from "../../lib/radioKeys";
import { ShapeThumbnail } from "../WorkpieceGlyph";

const SHAPE_CHOICES: { value: ShapePreset; label: string }[] = [
  { value: "kidney", label: "Kidney" },
  { value: "bracket_l", label: "Bracket L" },
  { value: "plate_with_hole", label: "Plate+Hole" },
  { value: "plate", label: "Plate" },
  { value: "plate_variant", label: "Variant" },
  { value: "straight_edge", label: "Bar" },
];

export function PlanarWorkpieceSection({ draft, update }: SectionProps) {
  const tabStop = radioTabStop(SHAPE_CHOICES, draft.shape_preset);
  return (
    <Section title="Planar Workpiece & Start Pose">
      <div className="flex flex-col gap-3">
        <div role="radiogroup" aria-label="Workpiece shape" onKeyDown={onRadioKeyDown} className="grid grid-cols-3 gap-1.5">
          {SHAPE_CHOICES.map((opt) => {
            const active = opt.value === draft.shape_preset;
            return (
              <button
                key={opt.value}
                type="button"
                role="radio"
                aria-checked={active}
                tabIndex={opt.value === tabStop ? 0 : -1}
                onClick={() => update((c) => ({ ...c, shape_preset: opt.value }))}
                className={`flex flex-col items-center gap-1 rounded-control border px-1.5 py-1.5 text-[11px] transition-colors ${
                  active
                    ? "border-signal bg-signal/12 font-medium text-fg"
                    : "border-line bg-ground/50 text-fg-muted hover:border-fg-muted/50 hover:text-fg"
                }`}
              >
                <ShapeThumbnail shape={opt.value} className="h-6 w-9" />
                <span className="truncate">{opt.label}</span>
              </button>
            );
          })}
        </div>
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
        <div className="grid grid-cols-2 gap-2">
          <Field label="Contour offset (mm)">
            <NumberInput
              value={draft.contour_offset_mm}
              min={-15}
              max={15}
              step={0.5}
              onValueChange={(v) =>
                update((c) => ({
                  ...c,
                  contour_offset_mm: v,
                  contour: { ...c.contour, desired_lateral_offset_mm: v },
                }))
              }
            />
          </Field>
          <Field label="Start ΔZ (mm)">
            <NumberInput
              value={draft.initial_offset_mm_deg[2]}
              min={-60}
              max={120}
              step={5}
              onValueChange={(v) =>
                update((c) => ({
                  ...c,
                  initial_offset_mm_deg: [
                    c.initial_offset_mm_deg[0],
                    c.initial_offset_mm_deg[1],
                    v,
                    c.initial_offset_mm_deg[3],
                  ],
                }))
              }
            />
          </Field>
        </div>
      </div>
    </Section>
  );
}
