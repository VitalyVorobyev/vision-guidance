import { configFamily, familyFlags } from "../../lib/runFamily";
import { runnerReads } from "../../lib/runnerReads";
import { RangeField, type SectionProps } from "./shared";
import { Badge, Field, Section, Switch } from "@vitavision/ui";
import type { PhotometricConfig, PhotometricLightRig, PhotometricMaterialPreset, PhotometricPolarization } from "../../types/api";
import { ChoiceGroup } from "../ChoiceGroup";

const DEFAULT_PHOTOMETRIC_CONFIG: PhotometricConfig = {
  part_material: "brushed_steel",
  table_material: "anodized_dark",
  light_rig: "overhead_panel",
  polarization: "unpolarized",
  total_optical_power_w: 18.0,
  ambient_w_m2: 2.0,
  wavelength_nm: 525.0,
  exposure_ms: 2.0,
  f_number: 4.0,
  focus_distance_m: 0.35,
  enable_dof: true,
  enable_emva1288_noise: true,
  enable_arm_occlusion: true,
};

export function RenderSection({ draft, update }: SectionProps) {
  const { laser: isLaser, objectFollow: isObject } = familyFlags(configFamily(draft));
  const reads = runnerReads(draft);
  if (!reads.image) return null;

  return (
    <Section title="Render Appearance & Contrast">
      <div className="flex flex-col gap-3">
        {!isLaser && (
          <ChoiceGroup<"lit" | "flat" | "photometric">
            ariaLabel="Shading model"
            value={draft.render.shading}
            options={[
              { value: "lit", label: "Lit cell (ADR 0012)" },
              // The renderer of 3D parts has no flat shading.
              ...(isObject && draft.render.shading !== "flat" ? [] : [{ value: "flat" as const, label: "Flat 2-level" }]),
              { value: "photometric", label: "Photometric (SI)" },
            ]}
            onValueChange={(v) =>
              update((c) => ({
                ...c,
                render: {
                  ...c.render,
                  shading: v,
                  photometric:
                    v === "photometric"
                      ? (c.render.photometric ?? { ...DEFAULT_PHOTOMETRIC_CONFIG })
                      : c.render.photometric,
                },
              }))
            }
            columns={3}
          />
        )}
        {!isLaser && draft.render.shading === "photometric" && (() => {
          const pm = draft.render.photometric ?? DEFAULT_PHOTOMETRIC_CONFIG;
          const updatePm = (patch: Partial<PhotometricConfig>) =>
            update((c) => ({
              ...c,
              render: {
                ...c.render,
                photometric: { ...(c.render.photometric ?? DEFAULT_PHOTOMETRIC_CONFIG), ...patch },
              },
            }));
          return (
            <div className="rounded-lg border border-border/70 bg-muted/20 p-3 flex flex-col gap-3">
              <div className="flex items-center justify-between">
                <span className="text-xs font-semibold uppercase tracking-wide text-muted-foreground">
                  Photometric Physics (calib-light-physics)
                </span>
                <Badge tone="info">SI Radiometry</Badge>
              </div>
              <Field as="group" label="Part Material">
                <ChoiceGroup<PhotometricMaterialPreset>
                  ariaLabel="Part material preset"
                  value={pm.part_material}
                  options={[
                    { value: "brushed_steel", label: "Brushed Steel" },
                    { value: "machined_aluminum", label: "Aluminum" },
                    { value: "ceramic_matte", label: "Ceramic" },
                    { value: "glossy_glass", label: "Glossy" },
                  ]}
                  onValueChange={(v) => updatePm({ part_material: v })}
                  columns={2}
                />
              </Field>
              <Field as="group" label="Light Rig">
                <ChoiceGroup<PhotometricLightRig>
                  ariaLabel="Photometric light rig"
                  value={pm.light_rig}
                  options={[
                    { value: "overhead_panel", label: "Overhead Panel" },
                    { value: "coaxial_ring", label: "Coaxial Ring" },
                    { value: "low_angle_darkfield", label: "Darkfield" },
                  ]}
                  onValueChange={(v) => updatePm({ light_rig: v })}
                  columns={3}
                />
              </Field>
              <Field as="group" label="Polarization">
                <ChoiceGroup<PhotometricPolarization>
                  ariaLabel="Polarization state"
                  value={pm.polarization}
                  options={[
                    { value: "unpolarized", label: "Unpolarized" },
                    { value: "cross_polarized", label: "Cross-Pol" },
                    { value: "parallel_polarized", label: "Parallel" },
                  ]}
                  onValueChange={(v) => updatePm({ polarization: v })}
                  columns={3}
                />
              </Field>
              <div className="grid grid-cols-3 gap-2">
                <RangeField
                  label="Power"
                  value={pm.total_optical_power_w}
                  min={2}
                  max={60}
                  step={1}
                  unit="W"
                  onChange={(v) => updatePm({ total_optical_power_w: v })}
                />
                <RangeField
                  label="Exposure"
                  value={pm.exposure_ms}
                  min={0.5}
                  max={15}
                  step={0.5}
                  unit="ms"
                  onChange={(v) => updatePm({ exposure_ms: v })}
                />
                <RangeField
                  label="f-number"
                  value={pm.f_number}
                  min={1.4}
                  max={11}
                  step={0.2}
                  unit=""
                  onChange={(v) => updatePm({ f_number: v })}
                />
              </div>
              <div className="flex flex-wrap gap-3 pt-1">
                <Switch
                  checked={pm.enable_dof}
                  onCheckedChange={(v) => updatePm({ enable_dof: v })}
                  label="Thin-lens DoF"
                />
                <Switch
                  checked={pm.enable_emva1288_noise}
                  onCheckedChange={(v) => updatePm({ enable_emva1288_noise: v })}
                  label="EMVA 1288 noise"
                />
                <Switch
                  checked={pm.enable_arm_occlusion}
                  onCheckedChange={(v) => updatePm({ enable_arm_occlusion: v })}
                  label="Robot arm shadows"
                />
              </div>
            </div>
          );
        })()}
        <div className="grid grid-cols-2 gap-2">
          {reads.readoutNoise && (
            <RangeField
              label="Readout noise"
              value={draft.render.noise_std_dn}
              min={0}
              max={12}
              step={0.5}
              unit="DN"
              onChange={(v) =>
                update((c) => ({ ...c, render: { ...c.render, noise_std_dn: v } }))
              }
            />
          )}
          {reads.partAlbedo && (
            <RangeField
              label="Part albedo (fg)"
              value={draft.render.fg_dn}
              min={70}
              max={240}
              step={4}
              unit="DN"
              onChange={(v) =>
                update((c) => ({ ...c, render: { ...c.render, fg_dn: v } }))
              }
            />
          )}
          {reads.textures && (
            <>
              <RangeField
                label="Fg texture"
                value={draft.render.fg_texture_amp_dn}
                min={0}
                max={60}
                step={2}
                unit="DN"
                onChange={(v) =>
                  update((c) => ({ ...c, render: { ...c.render, fg_texture_amp_dn: v } }))
                }
              />
              <RangeField
                label="Bg clutter"
                value={draft.render.bg_texture_amp_dn}
                min={0}
                max={60}
                step={2}
                unit="DN"
                onChange={(v) =>
                  update((c) => ({ ...c, render: { ...c.render, bg_texture_amp_dn: v } }))
                }
              />
            </>
          )}
        </div>
      </div>
    </Section>
  );
}
