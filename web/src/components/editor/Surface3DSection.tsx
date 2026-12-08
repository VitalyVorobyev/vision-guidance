import { Field, NumberInput, Section, Slider } from "@vitavision/ui";
import type { LaserRunConfig, Surface3D } from "../../types/api";
import { ChoiceGroup } from "../ChoiceGroup";
import { defaultLaserConfig, type SectionProps } from "./shared";

export function Surface3DSection({ draft, update }: SectionProps) {
  const surf = draft.surface_3d;
  if (!surf) return null;
  const setSurface = (next: Surface3D) => update((c) => ({ ...c, surface_3d: next }));
  const laserCfg = defaultLaserConfig(draft);
  const updateLaser = (fn: (prev: LaserRunConfig) => LaserRunConfig) =>
    update((c) => ({ ...c, laser: fn(defaultLaserConfig(c)) }));

  return (
    <Section title="3D Seam Surface (Laser Triangulation)">
      <div className="flex flex-col gap-3">
        <ChoiceGroup<Surface3D["kind"]>
          ariaLabel="3D surface geometry"
          value={surf.kind}
          options={[
            { value: "tilted_plane_seam", label: "Tilted V-groove" },
            { value: "cylindrical_fillet_seam", label: "Cylinder groove" },
            { value: "lap_joint_seam", label: "Lap step" },
            { value: "fillet_corner_seam", label: "Fillet T-joint" },
            { value: "curved_variable_gap_seam", label: "S-curve var gap" },
          ]}
          onValueChange={(kind) => {
            if (kind === surf.kind) return;
            if (kind === "tilted_plane_seam") {
              setSurface({
                kind,
                origin_world_m: surf.origin_world_m,
                tilt_x_deg: 9,
                tilt_y_deg: -10,
                seam_half_length_m: surf.seam_half_length_m,
                groove_depth_m: 0.0035,
                groove_half_width_m: 0.0055,
              });
            } else if (kind === "cylindrical_fillet_seam") {
              setSurface({
                kind,
                origin_world_m: surf.origin_world_m,
                radius_m: 0.28,
                roll_deg: 8,
                seam_half_length_m: surf.seam_half_length_m,
                groove_depth_m: 0.0035,
                groove_half_width_m: 0.0055,
              });
            } else if (kind === "lap_joint_seam") {
              setSurface({
                kind,
                origin_world_m: surf.origin_world_m,
                tilt_x_deg: 7,
                tilt_y_deg: -8,
                seam_half_length_m: surf.seam_half_length_m,
                step_height_m: 0.004,
              });
            } else if (kind === "fillet_corner_seam") {
              setSurface({
                kind,
                origin_world_m: surf.origin_world_m,
                tilt_x_deg: 6,
                tilt_y_deg: -7,
                seam_half_length_m: surf.seam_half_length_m,
                dihedral_deg: 100,
              });
            } else {
              setSurface({
                kind,
                origin_world_m: surf.origin_world_m,
                tilt_x_deg: 6,
                tilt_y_deg: -8,
                seam_half_length_m: surf.seam_half_length_m,
                lateral_amp_m: 0.012,
                lateral_wavelength_m: 0.24,
                groove_depth_min_m: 0.002,
                groove_depth_max_m: 0.0048,
                groove_half_width_min_m: 0.0038,
                groove_half_width_max_m: 0.008,
              });
            }
          }}
          columns={2}
        />
        {surf.kind === "cylindrical_fillet_seam" ? (
          <div className="grid grid-cols-2 gap-2">
            <Field label="Cylinder radius">
              <Slider
                value={surf.radius_m * 1000}
                min={100}
                max={600}
                step={10}
                readout={`${Math.round(surf.radius_m * 1000)} mm`}
                onValueChange={(v) => setSurface({ ...surf, radius_m: v / 1000 })}
              />
            </Field>
            <Field label="Roll angle">
              <Slider
                value={surf.roll_deg}
                min={-25}
                max={25}
                step={0.5}
                readout={`${surf.roll_deg.toFixed(1)}°`}
                onValueChange={(v) => setSurface({ ...surf, roll_deg: v })}
              />
            </Field>
          </div>
        ) : (
          <div className="grid grid-cols-2 gap-2">
            <Field label="Tilt X (roll)">
              <Slider
                value={surf.tilt_x_deg}
                min={-25}
                max={25}
                step={0.5}
                readout={`${surf.tilt_x_deg.toFixed(1)}°`}
                onValueChange={(v) => setSurface({ ...surf, tilt_x_deg: v })}
              />
            </Field>
            <Field label="Tilt Y (pitch)">
              <Slider
                value={surf.tilt_y_deg}
                min={-25}
                max={25}
                step={0.5}
                readout={`${surf.tilt_y_deg.toFixed(1)}°`}
                onValueChange={(v) => setSurface({ ...surf, tilt_y_deg: v })}
              />
            </Field>
          </div>
        )}
        <div className="grid grid-cols-3 gap-2">
          <Field label="Seam ±len (mm)">
            <NumberInput
              value={Math.round(surf.seam_half_length_m * 1000)}
              min={30}
              max={250}
              step={5}
              onValueChange={(v) => setSurface({ ...surf, seam_half_length_m: v / 1000 })}
            />
          </Field>
          {(surf.kind === "tilted_plane_seam" || surf.kind === "cylindrical_fillet_seam") && (
            <>
              <Field label="Groove depth (mm)">
                <NumberInput
                  value={Number((surf.groove_depth_m * 1000).toFixed(2))}
                  min={0.5}
                  max={12}
                  step={0.2}
                  onValueChange={(v) => setSurface({ ...surf, groove_depth_m: v / 1000 })}
                />
              </Field>
              <Field label="Half-width (mm)">
                <NumberInput
                  value={Number((surf.groove_half_width_m * 1000).toFixed(2))}
                  min={1}
                  max={20}
                  step={0.2}
                  onValueChange={(v) => setSurface({ ...surf, groove_half_width_m: v / 1000 })}
                />
              </Field>
            </>
          )}
          {surf.kind === "lap_joint_seam" && (
            <Field label="Step height (mm)">
              <NumberInput
                value={Number((surf.step_height_m * 1000).toFixed(2))}
                min={1}
                max={15}
                step={0.2}
                onValueChange={(v) => setSurface({ ...surf, step_height_m: v / 1000 })}
              />
            </Field>
          )}
          {surf.kind === "fillet_corner_seam" && (
            <Field label="Dihedral (°)">
              <NumberInput
                value={Number(surf.dihedral_deg.toFixed(1))}
                min={85}
                max={150}
                step={2}
                onValueChange={(v) => setSurface({ ...surf, dihedral_deg: v })}
              />
            </Field>
          )}
          {surf.kind === "curved_variable_gap_seam" && (
            <>
              <Field label="S-amp (mm)">
                <NumberInput
                  value={Number((surf.lateral_amp_m * 1000).toFixed(1))}
                  min={0}
                  max={30}
                  step={1}
                  onValueChange={(v) => setSurface({ ...surf, lateral_amp_m: v / 1000 })}
                />
              </Field>
              <Field label="Max depth (mm)">
                <NumberInput
                  value={Number((surf.groove_depth_max_m * 1000).toFixed(2))}
                  min={1}
                  max={12}
                  step={0.2}
                  onValueChange={(v) => setSurface({ ...surf, groove_depth_max_m: v / 1000 })}
                />
              </Field>
            </>
          )}
        </div>
        <div className="grid grid-cols-3 gap-2 border-t border-line pt-2">
          <Field label="Panel ΔX (mm)">
            <NumberInput
              value={laserCfg.panel_pose_offset_mm_deg[0]}
              min={-95}
              max={95}
              step={5}
              onValueChange={(v) =>
                updateLaser((l) => ({
                  ...l,
                  panel_pose_offset_mm_deg: [
                    v,
                    l.panel_pose_offset_mm_deg[1],
                    l.panel_pose_offset_mm_deg[2],
                  ],
                }))
              }
            />
          </Field>
          <Field label="Panel ΔY (mm)">
            <NumberInput
              value={laserCfg.panel_pose_offset_mm_deg[1]}
              min={-95}
              max={95}
              step={5}
              onValueChange={(v) =>
                updateLaser((l) => ({
                  ...l,
                  panel_pose_offset_mm_deg: [
                    l.panel_pose_offset_mm_deg[0],
                    v,
                    l.panel_pose_offset_mm_deg[2],
                  ],
                }))
              }
            />
          </Field>
          <Field label="Panel ΔYaw (°)">
            <NumberInput
              value={laserCfg.panel_pose_offset_mm_deg[2]}
              min={-30}
              max={30}
              step={2}
              onValueChange={(v) =>
                updateLaser((l) => ({
                  ...l,
                  panel_pose_offset_mm_deg: [
                    l.panel_pose_offset_mm_deg[0],
                    l.panel_pose_offset_mm_deg[1],
                    v,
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
