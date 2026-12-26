import { Section } from "@vitavision/ui";
import type { LaserRunConfig, Surface3D } from "../../types/api";
import { taskOf, withTask } from "../../lib/runFamily";
import { ChoiceGroup } from "../ChoiceGroup";
import { PanelPlacement } from "./PanelPlacement";
import { NumberField, RangeField, laserOf, type SectionProps } from "./shared";

export function Surface3DSection({ draft, update }: SectionProps) {
  const seam = taskOf(draft, "seam");
  const surf = seam?.surface_3d;
  if (!surf) {
    return (
      <Section title="3D Seam Surface (Laser Triangulation)">
        <p className="text-[11px] leading-snug text-fg-muted">
          {seam?.seam_kind
            ? `This configuration states only the kind of its seam, ${seam.seam_kind.replaceAll("_", " ")}. The run puts a panel of it on the table.`
            : "This configuration states no seam. Choose a kind of seam in All settings."}
        </p>
      </Section>
    );
  }
  const turn = surf.yaw_deg === undefined ? {} : { yaw_deg: surf.yaw_deg };
  const setSurface = (next: Surface3D) => update((c) => withTask(c, { surface_3d: next }));
  const laserCfg = laserOf(draft);
  const updateLaser = (fn: (prev: LaserRunConfig) => LaserRunConfig) =>
    update((c) => withTask(c, { laser: fn(laserOf(c)) }));

  return (
    <Section title="3D Seam Surface (Laser Triangulation)">
      <div className="flex flex-col gap-3">
        <PanelPlacement surface={surf} onMove={(place) => setSurface({ ...surf, ...place })} />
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
                ...turn,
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
                ...turn,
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
                ...turn,
                tilt_x_deg: 7,
                tilt_y_deg: -8,
                seam_half_length_m: surf.seam_half_length_m,
                step_height_m: 0.004,
              });
            } else if (kind === "fillet_corner_seam") {
              setSurface({
                kind,
                origin_world_m: surf.origin_world_m,
                ...turn,
                tilt_x_deg: 6,
                tilt_y_deg: -7,
                seam_half_length_m: surf.seam_half_length_m,
                dihedral_deg: 100,
              });
            } else {
              setSurface({
                kind,
                origin_world_m: surf.origin_world_m,
                ...turn,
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
            <RangeField
              label="Cylinder radius"
              value={surf.radius_m}
              scale={1000}
              min={100}
              max={600}
              step={10}
              unit="mm"
              onChange={(v) => setSurface({ ...surf, radius_m: v })}
            />
            <RangeField
              label="Roll angle"
              value={surf.roll_deg}
              min={-25}
              max={25}
              step={0.5}
              unit="°"
              onChange={(v) => setSurface({ ...surf, roll_deg: v })}
            />
          </div>
        ) : (
          <div className="grid grid-cols-2 gap-2">
            <RangeField
              label="Tilt X (roll)"
              value={surf.tilt_x_deg}
              min={-25}
              max={25}
              step={0.5}
              unit="°"
              onChange={(v) => setSurface({ ...surf, tilt_x_deg: v })}
            />
            <RangeField
              label="Tilt Y (pitch)"
              value={surf.tilt_y_deg}
              min={-25}
              max={25}
              step={0.5}
              unit="°"
              onChange={(v) => setSurface({ ...surf, tilt_y_deg: v })}
            />
          </div>
        )}
        <div className="grid grid-cols-3 gap-2">
          <NumberField
            label="Seam ±len (mm)"
            value={surf.seam_half_length_m}
            scale={1000}
            step={5}
            onChange={(v) => setSurface({ ...surf, seam_half_length_m: v })}
          />
          {(surf.kind === "tilted_plane_seam" || surf.kind === "cylindrical_fillet_seam") && (
            <>
              <NumberField
                label="Groove depth (mm)"
                value={surf.groove_depth_m}
                scale={1000}
                step={0.2}
                onChange={(v) => setSurface({ ...surf, groove_depth_m: v })}
              />
              <NumberField
                label="Half-width (mm)"
                value={surf.groove_half_width_m}
                scale={1000}
                step={0.2}
                onChange={(v) => setSurface({ ...surf, groove_half_width_m: v })}
              />
            </>
          )}
          {surf.kind === "lap_joint_seam" && (
            <NumberField
              label="Step height (mm)"
              value={surf.step_height_m}
              scale={1000}
              step={0.2}
              onChange={(v) => setSurface({ ...surf, step_height_m: v })}
            />
          )}
          {surf.kind === "fillet_corner_seam" && (
            <NumberField
              label="Dihedral (°)"
              value={surf.dihedral_deg}
              step={2}
              onChange={(v) => setSurface({ ...surf, dihedral_deg: v })}
            />
          )}
          {surf.kind === "curved_variable_gap_seam" && (
            <>
              <NumberField
                label="S-amp (mm)"
                value={surf.lateral_amp_m}
                scale={1000}
                step={1}
                onChange={(v) => setSurface({ ...surf, lateral_amp_m: v })}
              />
              <NumberField
                label="Max depth (mm)"
                value={surf.groove_depth_max_m}
                scale={1000}
                step={0.2}
                onChange={(v) => setSurface({ ...surf, groove_depth_max_m: v })}
              />
            </>
          )}
        </div>
        <div className="grid grid-cols-3 gap-2 border-t border-line pt-2">
          <NumberField
            label="Panel ΔX (mm)"
            value={laserCfg.panel_pose_offset_mm_deg[0]}
            step={5}
            onChange={(v) =>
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
          <NumberField
            label="Panel ΔY (mm)"
            value={laserCfg.panel_pose_offset_mm_deg[1]}
            step={5}
            onChange={(v) =>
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
          <NumberField
            label="Panel ΔYaw (°)"
            value={laserCfg.panel_pose_offset_mm_deg[2]}
            step={2}
            onChange={(v) =>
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
        </div>
      </div>
    </Section>
  );
}
