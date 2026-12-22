import type { SectionProps } from "./shared";
import { Field, NumberInput, Section } from "@vitavision/ui";
import type { ShapePreset } from "../../types/api";
import { onRadioKeyDown, radioTabStop } from "../../lib/radioKeys";
import { ShapeThumbnail } from "../WorkpieceGlyph";
import { PartPlaneFields, PartPoseFields } from "./PartPlacement";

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
        <PartPoseFields draft={draft} update={update} />
        <PartPlaneFields draft={draft} update={update} />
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
