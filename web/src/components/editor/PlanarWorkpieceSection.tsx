import { NumberField, type SectionProps } from "./shared";
import { Section } from "@vitavision/ui";
import type { ShapePreset } from "../../types/api";
import { partPlane, taskOf, withTask } from "../../lib/runFamily";
import { runnerReads } from "../../lib/runnerReads";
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
  const reads = runnerReads(draft);
  const contour = taskOf(draft, "planar_contour");
  const target = contour ?? taskOf(draft, "set_point");
  const shape = contour?.shape_preset ?? "straight_edge";
  const tabStop = radioTabStop(SHAPE_CHOICES, shape);
  // The server refuses such a part in a run without images, so the way back stays open.
  const raised = !!partPlane(draft).part_elevation_mm || !!partPlane(draft).part_tilt_deg?.some((deg) => deg !== 0);
  return (
    <Section title="Planar Workpiece & Start Pose">
      <div className="flex flex-col gap-3">
        {reads.contourPart ? (
          <div role="radiogroup" aria-label="Workpiece shape" onKeyDown={onRadioKeyDown} className="grid grid-cols-3 gap-1.5">
            {SHAPE_CHOICES.map((opt) => {
              const active = opt.value === shape;
              return (
                <button
                  key={opt.value}
                  type="button"
                  role="radio"
                  aria-checked={active}
                  tabIndex={opt.value === tabStop ? 0 : -1}
                  onClick={() => update((c) => withTask(c, { shape_preset: opt.value }))}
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
        ) : (
          <p className="text-[11px] leading-snug text-fg-muted">
            Without images the run follows a straight edge lying flat on the table. The part's shape,
            height and tilt need Tier B (Task section).
          </p>
        )}
        <PartPoseFields draft={draft} update={update} />
        {(reads.contourPart || raised) && <PartPlaneFields draft={draft} update={update} />}
        <div className="grid grid-cols-2 gap-2">
          {contour?.contour && (
            <NumberField
              label="Contour offset (mm)"
              value={contour.contour_offset_mm}
              step={0.5}
              onChange={(v) =>
                update((c) =>
                  withTask(c, {
                    contour_offset_mm: v,
                    contour: { ...taskOf(c, "planar_contour")?.contour, desired_lateral_offset_mm: v },
                  }),
                )
              }
            />
          )}
          {reads.startOffset && target?.initial_offset_mm_deg && (
            <NumberField
              label="Start ΔZ (mm)"
              value={target.initial_offset_mm_deg[2]}
              step={5}
              onChange={(v) =>
                update((c) => {
                  const at = (taskOf(c, "planar_contour") ?? taskOf(c, "set_point"))?.initial_offset_mm_deg ?? [0, 0, 0, 0];
                  return withTask(c, { initial_offset_mm_deg: [at[0], at[1], v, at[3]] });
                })
              }
            />
          )}
        </div>
      </div>
    </Section>
  );
}
