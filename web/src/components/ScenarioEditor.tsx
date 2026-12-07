import { useEffect, useRef, useState } from "react";
import { Badge, Button, Field, NumberInput, Section, Slider, Switch, Tooltip, toast } from "@vitavision/ui";
import {
  AlertTriangle,
  CheckCircle2,
  Copy,
  Download,
  FolderOpen,
  Info,
  Play,
  RefreshCw,
  Save,
  Trash2,
  Upload,
} from "lucide-react";
import {
  useEditorStore,
  type EditorSection,
  buildCliCommand,
  slugifyTitle,
  validateDraftLocal,
} from "../store/useEditorStore";
import { useGuidanceStore } from "../store/useGuidanceStore";
import type {
  ControllerMode,
  ExternalPriorMode,
  FidelityTier,
  LaserRunConfig,
  LaserSensorMode,
  ObjectMotion,
  PhotometricConfig,
  PhotometricLightRig,
  PhotometricMaterialPreset,
  PhotometricPolarization,
  ScenarioConfig,
  ShapePreset,
  StereoCalibrationMismatch,
  StereoRigMode,
  Surface3D,
} from "../types/api";
import { ChoiceGroup } from "./ChoiceGroup";
import { EditorPreview3D } from "./EditorPreview3D";
import { ShapeThumbnail } from "./WorkpieceGlyph";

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

const SECTIONS: { id: EditorSection; label: string }[] = [
  { id: "task", label: "Task" },
  { id: "scene", label: "Scene" },
  { id: "sensors", label: "Sensors" },
  { id: "control", label: "Control" },
  { id: "json", label: "JSON" },
];

const SHAPE_CHOICES: { value: ShapePreset; label: string }[] = [
  { value: "kidney", label: "Kidney" },
  { value: "bracket_l", label: "Bracket L" },
  { value: "plate_with_hole", label: "Plate+Hole" },
  { value: "plate", label: "Plate" },
  { value: "plate_variant", label: "Variant" },
  { value: "straight_edge", label: "Bar" },
];

const CONTROLLER_CHOICES: { value: ControllerMode; label: string }[] = [
  { value: "contour_closed_loop", label: "Contour feedback" },
  { value: "open_loop_baseline", label: "Open loop" },
  { value: "pbvs", label: "PBVS" },
  { value: "ibvs", label: "IBVS" },
];

const STEREO_RIG_CHOICES: { value: StereoRigMode; label: string }[] = [
  { value: "mono", label: "Mono" },
  { value: "wrist_stereo", label: "Wrist L|R" },
  { value: "ceiling_stereo", label: "Ceiling L|R" },
  { value: "dual_stereo", label: "Dual" },
];

function defaultStereoMismatch(cfg: ScenarioConfig): StereoCalibrationMismatch {
  return (
    cfg.stereo_mismatch ?? {
      eih_baseline_mm: 0,
      eih_vergence_deg: 0,
      eih_pitch_deg: 0,
      eih_roll_deg: 0,
      ext_baseline_mm: 0,
      ext_vergence_deg: 0,
      ext_pitch_deg: 0,
      ext_roll_deg: 0,
    }
  );
}

function TipLabel({ label, tip }: { label: string; tip: string }) {
  return (
    <span className="inline-flex items-center gap-1">
      <span>{label}</span>
      <Tooltip content={tip}>
        <span className="inline-flex cursor-help text-fg-muted hover:text-fg">
          <Info className="size-3" />
        </span>
      </Tooltip>
    </span>
  );
}

function OptionalNumberField({
  label,
  value,
  step = 0.1,
  min = 0.05,
  max = 50,
  onChange,
  tip,
}: {
  label: string;
  value: number | null | undefined;
  step?: number;
  min?: number;
  max?: number;
  onChange: (v: number | null) => void;
  tip?: string;
}) {
  const enabled = value != null;
  return (
    <div className="flex items-center justify-between gap-2 rounded-control border border-line bg-ground/40 px-2 py-1.5">
      <div className="flex items-center gap-1.5 text-xs text-fg">
        <Switch
          checked={enabled}
          onCheckedChange={(on) => onChange(on ? Math.max(min, min + step) : null)}
          label={tip ? <TipLabel label={label} tip={tip} /> : label}
        />
      </div>
      {enabled ? (
        <div className="w-24">
          <NumberInput value={value!} min={min} max={max} step={step} onValueChange={onChange} />
        </div>
      ) : (
        <span className="font-mono text-[11px] text-fg-muted">off</span>
      )}
    </div>
  );
}

function TaskSection({
  draft,
  update,
}: {
  draft: ScenarioConfig;
  update: (fn: (prev: ScenarioConfig) => ScenarioConfig) => void;
}) {
  const isLaser = draft.id.startsWith("e5_");
  return (
    <div className="flex flex-col gap-4">
      <Section title="Execution & Fidelity">
        <div className="flex flex-col gap-3">
          <Field label="Fidelity tier">
            <ChoiceGroup<FidelityTier>
              ariaLabel="Fidelity tier"
              value={draft.fidelity}
              options={[
                { value: "analytical", label: "Tier A · Analytical", disabled: isLaser },
                { value: "synthetic_image", label: "Tier B · Synthetic" },
              ]}
              onValueChange={(v) => update((c) => ({ ...c, fidelity: v }))}
              columns={2}
            />
          </Field>
          <div className="grid grid-cols-3 gap-2">
            <Field label="Duration (s)">
              <NumberInput
                value={draft.duration_s}
                min={0.2}
                max={30}
                step={0.2}
                onValueChange={(v) => update((c) => ({ ...c, duration_s: v }))}
              />
            </Field>
            <Field label="dt (s)">
              <NumberInput
                value={draft.dt_s}
                min={0.002}
                max={0.05}
                step={0.002}
                onValueChange={(v) => update((c) => ({ ...c, dt_s: v }))}
              />
            </Field>
            <Field label="Seed">
              <NumberInput
                value={draft.seed}
                min={0}
                max={999999}
                step={1}
                onValueChange={(v) => update((c) => ({ ...c, seed: Math.max(0, Math.round(v)) }))}
              />
            </Field>
          </div>
        </div>
      </Section>

      <Section title="Acceptance Gates">
        <div className="flex flex-col gap-2">
          <OptionalNumberField
            label="Max cross-track RMS (mm)"
            value={draft.gate.max_cross_track_rms_mm}
            min={0.1}
            max={25}
            step={0.1}
            onChange={(v) =>
              update((c) => ({ ...c, gate: { ...c.gate, max_cross_track_rms_mm: v } }))
            }
          />
          <OptionalNumberField
            label={isLaser ? "Max normal error RMS (°)" : "Max yaw RMS (°)"}
            value={draft.gate.max_yaw_rms_deg}
            min={0.1}
            max={30}
            step={0.2}
            onChange={(v) => update((c) => ({ ...c, gate: { ...c.gate, max_yaw_rms_deg: v } }))}
          />
          <OptionalNumberField
            label="Max standoff RMS (mm)"
            value={draft.gate.max_standoff_rms_mm ?? null}
            min={0.1}
            max={25}
            step={0.1}
            onChange={(v) =>
              update((c) => ({ ...c, gate: { ...c.gate, max_standoff_rms_mm: v } }))
            }
            tip="Required for 3D laser triangulation runs (E5) to bound depth calibration drift."
          />
          <OptionalNumberField
            label="Max final pos error (mm)"
            value={draft.gate.max_final_pos_mm}
            min={0.1}
            max={25}
            step={0.1}
            onChange={(v) => update((c) => ({ ...c, gate: { ...c.gate, max_final_pos_mm: v } }))}
          />
          <Switch
            checked={draft.gate.expect_stopped}
            onCheckedChange={(v) =>
              update((c) => ({ ...c, gate: { ...c.gate, expect_stopped: v } }))
            }
            label="Require latched safe stop before end"
          />
        </div>
      </Section>
    </div>
  );
}

function defaultLaserConfig(cfg: ScenarioConfig): LaserRunConfig {
  return (
    cfg.laser ?? {
      sensor_mode: "wrist_only",
      control: {
        desired_standoff_m: 0.35,
        nominal_speed_m_s: 0.032,
        gain_pos: 5.0,
        gain_ori: 4.0,
        max_linear_m_s: 0.14,
        max_angular_rad_s: 0.75,
        tool_lookahead_m: 0,
        adaptive_speed_enabled: false,
        nominal_groove_area_mm2: 19.25,
        min_speed_m_s: 0.012,
        max_speed_m_s: 0.055,
        search_enabled: false,
        search_sweep_amp_m: 0.042,
        search_sweep_speed_m_s: 0.055,
        search_timeout_s: 4.0,
        lock_frames_required: 3,
        watchdog_max_residual_px: 3.0,
        watchdog_fault_frames: 3,
      },
      hazards: {
        ghost_reflection_strength: 0,
        ghost_offset_px: 18,
        spatter_blob_count: 0,
        spatter_peak_dn: 230,
      },
      initial_search_offset_mm_deg: [0, 0, 0, 0],
      panel_pose_offset_mm_deg: [0, 0, 0],
    }
  );
}

function SceneSection({
  draft,
  update,
}: {
  draft: ScenarioConfig;
  update: (fn: (prev: ScenarioConfig) => ScenarioConfig) => void;
}) {
  const surf = draft.surface_3d;
  const setSurface = (next: Surface3D) => update((c) => ({ ...c, surface_3d: next }));
  const laserCfg = defaultLaserConfig(draft);
  const updateLaser = (fn: (prev: LaserRunConfig) => LaserRunConfig) =>
    update((c) => ({ ...c, laser: fn(defaultLaserConfig(c)) }));

  return (
    <div className="flex flex-col gap-4">
      {surf ? (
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
      ) : (
        <Section title="Planar Workpiece & Start Pose">
          <div className="flex flex-col gap-3">
            <div role="radiogroup" aria-label="Workpiece shape" className="grid grid-cols-3 gap-1.5">
              {SHAPE_CHOICES.map((opt) => {
                const active = opt.value === draft.shape_preset;
                return (
                  <button
                    key={opt.value}
                    type="button"
                    role="radio"
                    aria-checked={active}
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
                  min={-20}
                  max={150}
                  step={5}
                  onValueChange={(v) => update((c) => ({ ...c, part_elevation_mm: v }))}
                />
              </Field>
              <Field label="Plane roll (°)">
                <NumberInput
                  value={draft.part_tilt_deg?.[0] ?? 0}
                  min={-25}
                  max={25}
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
                  min={-25}
                  max={25}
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
      )}

      <Section title="Workpiece Motion / Disturbance">
        <div className="flex flex-col gap-3">
          <ChoiceGroup<ObjectMotion["type"]>
            ariaLabel="Workpiece motion"
            value={draft.object_motion.type}
            options={[
              { value: "static", label: "Static" },
              { value: "step_shift", label: "Step shift" },
              { value: "constant_velocity", label: "Const vel" },
              { value: "sinusoidal", label: "Sinusoid" },
            ]}
            onValueChange={(kind) => {
              if (kind === draft.object_motion.type) return;
              const next: ObjectMotion =
                kind === "static"
                  ? { type: "static" }
                  : kind === "step_shift"
                    ? { type: "step_shift", at_s: 1.5, delta_x_mm: 0, delta_y_mm: 4.5, delta_yaw_deg: 2 }
                    : kind === "constant_velocity"
                      ? { type: "constant_velocity", vx_mm_s: 0, vy_mm_s: 6, omega_deg_s: 1.5 }
                      : { type: "sinusoidal", amp_y_mm: 4, freq_hz: 0.6, start_s: 0.5 };
              update((c) => ({ ...c, object_motion: next }));
            }}
            columns={2}
          />
          {draft.object_motion.type === "step_shift" && (
            <div className="grid grid-cols-3 gap-2">
              <Field label="At (s)">
                <NumberInput
                  value={draft.object_motion.at_s}
                  min={0}
                  max={draft.duration_s}
                  step={0.1}
                  onValueChange={(v) =>
                    update((c) =>
                      c.object_motion.type === "step_shift"
                        ? { ...c, object_motion: { ...c.object_motion, at_s: v } }
                        : c,
                    )
                  }
                />
              </Field>
              <Field label="ΔY (mm)">
                <NumberInput
                  value={draft.object_motion.delta_y_mm}
                  min={-25}
                  max={25}
                  step={0.5}
                  onValueChange={(v) =>
                    update((c) =>
                      c.object_motion.type === "step_shift"
                        ? { ...c, object_motion: { ...c.object_motion, delta_y_mm: v } }
                        : c,
                    )
                  }
                />
              </Field>
              <Field label="ΔYaw (°)">
                <NumberInput
                  value={draft.object_motion.delta_yaw_deg}
                  min={-25}
                  max={25}
                  step={0.5}
                  onValueChange={(v) =>
                    update((c) =>
                      c.object_motion.type === "step_shift"
                        ? { ...c, object_motion: { ...c.object_motion, delta_yaw_deg: v } }
                        : c,
                    )
                  }
                />
              </Field>
            </div>
          )}
          {draft.object_motion.type === "constant_velocity" && (
            <div className="grid grid-cols-3 gap-2">
              <Field label="Vx (mm/s)">
                <NumberInput
                  value={draft.object_motion.vx_mm_s}
                  min={-40}
                  max={40}
                  step={1}
                  onValueChange={(v) =>
                    update((c) =>
                      c.object_motion.type === "constant_velocity"
                        ? { ...c, object_motion: { ...c.object_motion, vx_mm_s: v } }
                        : c,
                    )
                  }
                />
              </Field>
              <Field label="Vy (mm/s)">
                <NumberInput
                  value={draft.object_motion.vy_mm_s}
                  min={-40}
                  max={40}
                  step={1}
                  onValueChange={(v) =>
                    update((c) =>
                      c.object_motion.type === "constant_velocity"
                        ? { ...c, object_motion: { ...c.object_motion, vy_mm_s: v } }
                        : c,
                    )
                  }
                />
              </Field>
              <Field label="ω (°/s)">
                <NumberInput
                  value={draft.object_motion.omega_deg_s}
                  min={-30}
                  max={30}
                  step={0.5}
                  onValueChange={(v) =>
                    update((c) =>
                      c.object_motion.type === "constant_velocity"
                        ? { ...c, object_motion: { ...c.object_motion, omega_deg_s: v } }
                        : c,
                    )
                  }
                />
              </Field>
            </div>
          )}
          {draft.object_motion.type === "sinusoidal" && (
            <div className="grid grid-cols-3 gap-2">
              <Field label="Amp Y (mm)">
                <NumberInput
                  value={draft.object_motion.amp_y_mm}
                  min={0}
                  max={25}
                  step={0.5}
                  onValueChange={(v) =>
                    update((c) =>
                      c.object_motion.type === "sinusoidal"
                        ? { ...c, object_motion: { ...c.object_motion, amp_y_mm: v } }
                        : c,
                    )
                  }
                />
              </Field>
              <Field label="Freq (Hz)">
                <NumberInput
                  value={draft.object_motion.freq_hz}
                  min={0.05}
                  max={5}
                  step={0.05}
                  onValueChange={(v) =>
                    update((c) =>
                      c.object_motion.type === "sinusoidal"
                        ? { ...c, object_motion: { ...c.object_motion, freq_hz: v } }
                        : c,
                    )
                  }
                />
              </Field>
              <Field label="Start (s)">
                <NumberInput
                  value={draft.object_motion.start_s}
                  min={0}
                  max={draft.duration_s}
                  step={0.1}
                  onValueChange={(v) =>
                    update((c) =>
                      c.object_motion.type === "sinusoidal"
                        ? { ...c, object_motion: { ...c.object_motion, start_s: v } }
                        : c,
                    )
                  }
                />
              </Field>
            </div>
          )}
        </div>
      </Section>
    </div>
  );
}

function SensorsSection({
  draft,
  update,
}: {
  draft: ScenarioConfig;
  update: (fn: (prev: ScenarioConfig) => ScenarioConfig) => void;
}) {
  const isLaser = draft.id.startsWith("e5_");
  const occ = draft.render_occlusion_window;
  const drop = draft.timing.dropout_windows[0] ?? null;
  const stereoMode: StereoRigMode = draft.stereo_rig ?? "mono";
  const stMismatch = defaultStereoMismatch(draft);

  return (
    <div className="flex flex-col gap-4">
      <Section title="Calibrated Stereo Rig">
        <div className="flex flex-col gap-3">
          <ChoiceGroup<StereoRigMode>
            ariaLabel="Stereo rig architecture"
            value={stereoMode}
            options={STEREO_RIG_CHOICES}
            onValueChange={(v) => update((c) => ({ ...c, stereo_rig: v }))}
            columns={4}
          />
          {stereoMode !== "mono" && (
            <div className="grid grid-cols-2 gap-2">
              <Field label="Wrist baseline err (mm)">
                <NumberInput
                  value={stMismatch.eih_baseline_mm}
                  min={-10}
                  max={10}
                  step={0.1}
                  onValueChange={(v) =>
                    update((c) => ({
                      ...c,
                      stereo_mismatch: { ...defaultStereoMismatch(c), eih_baseline_mm: v },
                    }))
                  }
                />
              </Field>
              <Field label="Wrist pitch drift (°)">
                <NumberInput
                  value={stMismatch.eih_pitch_deg}
                  min={-5}
                  max={5}
                  step={0.1}
                  onValueChange={(v) =>
                    update((c) => ({
                      ...c,
                      stereo_mismatch: { ...defaultStereoMismatch(c), eih_pitch_deg: v },
                    }))
                  }
                />
              </Field>
              <Field label="Wrist vergence err (°)">
                <NumberInput
                  value={stMismatch.eih_vergence_deg}
                  min={-5}
                  max={5}
                  step={0.1}
                  onValueChange={(v) =>
                    update((c) => ({
                      ...c,
                      stereo_mismatch: { ...defaultStereoMismatch(c), eih_vergence_deg: v },
                    }))
                  }
                />
              </Field>
              <Field label="Ceiling pitch drift (°)">
                <NumberInput
                  value={stMismatch.ext_pitch_deg}
                  min={-5}
                  max={5}
                  step={0.1}
                  onValueChange={(v) =>
                    update((c) => ({
                      ...c,
                      stereo_mismatch: { ...defaultStereoMismatch(c), ext_pitch_deg: v },
                    }))
                  }
                />
              </Field>
            </div>
          )}
        </div>
      </Section>

      <Section title="Camera Timing & Occlusion">
        <div className="flex flex-col gap-3">
          <div className="grid grid-cols-2 gap-2">
            <Field label="Camera FPS">
              <Slider
                value={draft.timing.camera_fps}
                min={5}
                max={60}
                step={1}
                readout={`${draft.timing.camera_fps.toFixed(0)} Hz`}
                onValueChange={(v) =>
                  update((c) => ({ ...c, timing: { ...c.timing, camera_fps: v } }))
                }
              />
            </Field>
            <Field label="Delay">
              <Slider
                value={Math.round(draft.timing.delay_s * 1000)}
                min={0}
                max={200}
                step={5}
                readout={`${Math.round(draft.timing.delay_s * 1000)} ms`}
                onValueChange={(v) =>
                  update((c) => ({ ...c, timing: { ...c.timing, delay_s: v / 1000 } }))
                }
              />
            </Field>
            <Field label="Timing jitter">
              <Slider
                value={Math.round(draft.timing.jitter_s * 1000)}
                min={0}
                max={50}
                step={1}
                readout={`${Math.round(draft.timing.jitter_s * 1000)} ms`}
                onValueChange={(v) =>
                  update((c) => ({ ...c, timing: { ...c.timing, jitter_s: v / 1000 } }))
                }
              />
            </Field>
            <Field label="Pixel noise">
              <Slider
                value={draft.timing.pixel_noise_std_px}
                min={0}
                max={2}
                step={0.05}
                readout={`${draft.timing.pixel_noise_std_px.toFixed(2)} px`}
                onValueChange={(v) =>
                  update((c) => ({ ...c, timing: { ...c.timing, pixel_noise_std_px: v } }))
                }
              />
            </Field>
          </div>
          <Switch
            checked={occ != null}
            onCheckedChange={(on) =>
              update((c) => ({ ...c, render_occlusion_window: on ? [0.8, 1.45] : null }))
            }
            label="Occlusion window (dark EIH frames)"
          />
          {occ && (
            <div className="grid grid-cols-2 gap-2">
              <Field label="Start (s)">
                <NumberInput
                  value={occ[0]}
                  min={0}
                  max={draft.duration_s}
                  step={0.05}
                  onValueChange={(v) =>
                    update((c) => ({ ...c, render_occlusion_window: [v, occ[1]] }))
                  }
                />
              </Field>
              <Field label="End (s)">
                <NumberInput
                  value={occ[1]}
                  min={0.05}
                  max={draft.duration_s}
                  step={0.05}
                  onValueChange={(v) =>
                    update((c) => ({ ...c, render_occlusion_window: [occ[0], v] }))
                  }
                />
              </Field>
            </div>
          )}
          <Switch
            checked={drop != null}
            onCheckedChange={(on) =>
              update((c) => ({
                ...c,
                timing: { ...c.timing, dropout_windows: on ? [[0.8, 1.45]] : [] },
              }))
            }
            label="Transport dropout window (0.8–1.45 s)"
          />
        </div>
      </Section>

      <Section title="Render Appearance & Contrast">
        <div className="flex flex-col gap-3">
          {!isLaser && (
            <ChoiceGroup<"lit" | "flat" | "photometric">
              ariaLabel="Shading model"
              value={draft.render.shading}
              options={[
                { value: "lit", label: "Lit cell (ADR 0012)" },
                { value: "flat", label: "Flat 2-level" },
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
                <Field label="Part Material">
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
                <Field label="Light Rig">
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
                <Field label="Polarization">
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
                  <Field label="Power">
                    <Slider
                      value={pm.total_optical_power_w}
                      min={2}
                      max={60}
                      step={1}
                      readout={`${pm.total_optical_power_w.toFixed(0)} W`}
                      onValueChange={(v) => updatePm({ total_optical_power_w: v })}
                    />
                  </Field>
                  <Field label="Exposure">
                    <Slider
                      value={pm.exposure_ms}
                      min={0.5}
                      max={15}
                      step={0.5}
                      readout={`${pm.exposure_ms.toFixed(1)} ms`}
                      onValueChange={(v) => updatePm({ exposure_ms: v })}
                    />
                  </Field>
                  <Field label="f-number">
                    <Slider
                      value={pm.f_number}
                      min={1.4}
                      max={11}
                      step={0.2}
                      readout={`f/${pm.f_number.toFixed(1)}`}
                      onValueChange={(v) => updatePm({ f_number: v })}
                    />
                  </Field>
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
                    label="UR5e arm shadows"
                  />
                </div>
              </div>
            );
          })()}
          <div className="grid grid-cols-2 gap-2">
            <Field label="Readout noise">
              <Slider
                value={draft.render.noise_std_dn}
                min={0}
                max={12}
                step={0.5}
                readout={`${draft.render.noise_std_dn.toFixed(1)} DN`}
                onValueChange={(v) =>
                  update((c) => ({ ...c, render: { ...c.render, noise_std_dn: v } }))
                }
              />
            </Field>
            <Field label="Part albedo (fg)">
              <Slider
                value={draft.render.fg_dn}
                min={70}
                max={240}
                step={4}
                readout={`${Math.round(draft.render.fg_dn)} DN`}
                onValueChange={(v) =>
                  update((c) => ({ ...c, render: { ...c.render, fg_dn: v } }))
                }
              />
            </Field>
            {!isLaser && (
              <>
                <Field label="Fg texture">
                  <Slider
                    value={draft.render.fg_texture_amp_dn}
                    min={0}
                    max={60}
                    step={2}
                    readout={`${Math.round(draft.render.fg_texture_amp_dn)} DN`}
                    onValueChange={(v) =>
                      update((c) => ({ ...c, render: { ...c.render, fg_texture_amp_dn: v } }))
                    }
                  />
                </Field>
                <Field label="Bg clutter">
                  <Slider
                    value={draft.render.bg_texture_amp_dn}
                    min={0}
                    max={60}
                    step={2}
                    readout={`${Math.round(draft.render.bg_texture_amp_dn)} DN`}
                    onValueChange={(v) =>
                      update((c) => ({ ...c, render: { ...c.render, bg_texture_amp_dn: v } }))
                    }
                  />
                </Field>
              </>
            )}
          </div>
        </div>
      </Section>

      <Section title="Unmodeled Calibration Mismatch">
        <div className="flex flex-col gap-2">
          <div className="grid grid-cols-2 gap-2">
            <Field label="EIH ΔX">
              <Slider
                value={draft.calibration_mismatch.eih_dx_mm}
                min={-10}
                max={10}
                step={0.5}
                readout={`${draft.calibration_mismatch.eih_dx_mm.toFixed(1)} mm`}
                onValueChange={(v) =>
                  update((c) => ({
                    ...c,
                    calibration_mismatch: { ...c.calibration_mismatch, eih_dx_mm: v },
                  }))
                }
              />
            </Field>
            <Field label="EIH ΔY">
              <Slider
                value={draft.calibration_mismatch.eih_dy_mm}
                min={-10}
                max={10}
                step={0.5}
                readout={`${draft.calibration_mismatch.eih_dy_mm.toFixed(1)} mm`}
                onValueChange={(v) =>
                  update((c) => ({
                    ...c,
                    calibration_mismatch: { ...c.calibration_mismatch, eih_dy_mm: v },
                  }))
                }
              />
            </Field>
            <Field label="EIH ΔZ">
              <Slider
                value={draft.calibration_mismatch.eih_dz_mm}
                min={-15}
                max={15}
                step={0.5}
                readout={`${draft.calibration_mismatch.eih_dz_mm.toFixed(1)} mm`}
                onValueChange={(v) =>
                  update((c) => ({
                    ...c,
                    calibration_mismatch: { ...c.calibration_mismatch, eih_dz_mm: v },
                  }))
                }
              />
            </Field>
            <Field label="EIH ΔYaw">
              <Slider
                value={draft.calibration_mismatch.eih_dyaw_deg}
                min={-5}
                max={5}
                step={0.25}
                readout={`${draft.calibration_mismatch.eih_dyaw_deg.toFixed(2)}°`}
                onValueChange={(v) =>
                  update((c) => ({
                    ...c,
                    calibration_mismatch: { ...c.calibration_mismatch, eih_dyaw_deg: v },
                  }))
                }
              />
            </Field>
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
    </div>
  );
}

function ControlSection({
  draft,
  update,
}: {
  draft: ScenarioConfig;
  update: (fn: (prev: ScenarioConfig) => ScenarioConfig) => void;
}) {
  const isPoseReach = draft.pose_reach != null;
  const isLaser = draft.id.startsWith("e5_");

  return (
    <div className="flex flex-col gap-4">
      <Section title={isPoseReach ? "Pose-Reach Guidance Law" : "Controller & Acquisition"}>
        <div className="flex flex-col gap-3">
          {isPoseReach && draft.pose_reach ? (
            <>
              <ChoiceGroup<string>
                ariaLabel="Guidance law"
                value={draft.pose_reach.law}
                options={[
                  { value: "look_then_move", label: "Look-then-move" },
                  { value: "pbvs", label: "PBVS" },
                  { value: "ibvs", label: "IBVS" },
                  { value: "hybrid_2_5d", label: "2.5D Hybrid" },
                ]}
                onValueChange={(law) =>
                  update((c) =>
                    c.pose_reach ? { ...c, pose_reach: { ...c.pose_reach, law } } : c,
                  )
                }
                columns={2}
              />
              <Switch
                checked={draft.pose_reach.use_estimator}
                onCheckedChange={(v) =>
                  update((c) =>
                    c.pose_reach
                      ? { ...c, pose_reach: { ...c.pose_reach, use_estimator: v } }
                      : c,
                  )
                }
                label="Target pose filter / delay comp"
              />
            </>
          ) : (
            <>
              {!isLaser && (
                <ChoiceGroup<ControllerMode>
                  ariaLabel="Controller mode"
                  value={draft.controller}
                  options={CONTROLLER_CHOICES}
                  onValueChange={(v) => update((c) => ({ ...c, controller: v }))}
                  columns={2}
                />
              )}
              <div className="grid grid-cols-2 gap-2">
                <Field label="Speed">
                  <Slider
                    value={Math.round(draft.contour.nominal_speed_m_s * 1000)}
                    min={15}
                    max={100}
                    step={5}
                    readout={`${Math.round(draft.contour.nominal_speed_m_s * 1000)} mm/s`}
                    onValueChange={(v) =>
                      update((c) => ({
                        ...c,
                        contour: { ...c.contour, nominal_speed_m_s: v / 1000 },
                      }))
                    }
                  />
                </Field>
                <Field label="Stand-off">
                  <Slider
                    value={Math.round(draft.contour.desired_standoff_m * 1000)}
                    min={180}
                    max={550}
                    step={10}
                    readout={`${Math.round(draft.contour.desired_standoff_m * 1000)} mm`}
                    onValueChange={(v) =>
                      update((c) => ({
                        ...c,
                        contour: { ...c.contour, desired_standoff_m: v / 1000 },
                      }))
                    }
                  />
                </Field>
                <Field label="Lateral gain">
                  <Slider
                    value={draft.contour.gain_lateral}
                    min={0.5}
                    max={10}
                    step={0.5}
                    readout={`${draft.contour.gain_lateral.toFixed(1)} /s`}
                    onValueChange={(v) =>
                      update((c) => ({ ...c, contour: { ...c.contour, gain_lateral: v } }))
                    }
                  />
                </Field>
                <Field label="Yaw gain">
                  <Slider
                    value={draft.contour.gain_yaw}
                    min={0.5}
                    max={10}
                    step={0.5}
                    readout={`${draft.contour.gain_yaw.toFixed(1)} /s`}
                    onValueChange={(v) =>
                      update((c) => ({ ...c, contour: { ...c.contour, gain_yaw: v } }))
                    }
                  />
                </Field>
              </div>
              {isLaser && (
                <div className="flex flex-col gap-3 border-t border-line pt-2">
                  <div className="grid grid-cols-2 gap-2">
                    <Field label="Tool look-ahead">
                      <Slider
                        value={Math.round((draft.laser ?? defaultLaserConfig(draft)).control.tool_lookahead_m * 1000)}
                        min={0}
                        max={40}
                        step={2}
                        readout={`${Math.round((draft.laser ?? defaultLaserConfig(draft)).control.tool_lookahead_m * 1000)} mm`}
                        onValueChange={(v) =>
                          update((c) => {
                            const l = defaultLaserConfig(c);
                            return { ...c, laser: { ...l, control: { ...l.control, tool_lookahead_m: v / 1000 } } };
                          })
                        }
                      />
                    </Field>
                    <Field label="Watchdog px limit">
                      <Slider
                        value={(draft.laser ?? defaultLaserConfig(draft)).control.watchdog_max_residual_px}
                        min={1}
                        max={10}
                        step={0.5}
                        readout={`${(draft.laser ?? defaultLaserConfig(draft)).control.watchdog_max_residual_px.toFixed(1)} px`}
                        onValueChange={(v) =>
                          update((c) => {
                            const l = defaultLaserConfig(c);
                            return { ...c, laser: { ...l, control: { ...l.control, watchdog_max_residual_px: v } } };
                          })
                        }
                      />
                    </Field>
                  </div>
                  <Switch
                    checked={(draft.laser ?? defaultLaserConfig(draft)).control.adaptive_speed_enabled}
                    onCheckedChange={(v) =>
                      update((c) => {
                        const l = defaultLaserConfig(c);
                        return { ...c, laser: { ...l, control: { ...l.control, adaptive_speed_enabled: v } } };
                      })
                    }
                    label="Adaptive speed from groove area"
                  />
                  <Switch
                    checked={(draft.laser ?? defaultLaserConfig(draft)).control.search_enabled}
                    onCheckedChange={(v) =>
                      update((c) => {
                        const l = defaultLaserConfig(c);
                        return { ...c, laser: { ...l, control: { ...l.control, search_enabled: v } } };
                      })
                    }
                    label="Enable blind / approach acquisition phase"
                  />
                </div>
              )}
              {!isLaser && (
                <>
                  <Switch
                    checked={draft.contour.use_delay_filter}
                    onCheckedChange={(v) =>
                      update((c) => ({
                        ...c,
                        contour: { ...c.contour, use_delay_filter: v },
                      }))
                    }
                    label="Delay-compensating edge filter"
                  />
                  <Field label="External prior mode">
                    <ChoiceGroup<ExternalPriorMode["mode"]>
                      ariaLabel="External prior mode"
                      value={draft.external_prior_mode.mode}
                      options={[
                        { value: "otsu", label: "Classical Otsu" },
                        { value: "coarse_mask_only", label: "Coarse prior" },
                        { value: "hybrid_subpixel_from_prior", label: "Hybrid subpixel" },
                      ]}
                      onValueChange={(m) => {
                        const modeObj: ExternalPriorMode =
                          m === "coarse_mask_only"
                            ? { mode: "coarse_mask_only" }
                            : m === "hybrid_subpixel_from_prior"
                              ? { mode: "hybrid_subpixel_from_prior" }
                              : { mode: "otsu" };
                        update((c) => ({ ...c, external_prior_mode: modeObj }));
                      }}
                      columns={3}
                    />
                  </Field>
                </>
              )}
            </>
          )}
        </div>
      </Section>

      <Section title="Actuator Limits & Lag">
        <div className="grid grid-cols-2 gap-2">
          <Field label="Velocity scale">
            <Slider
              value={Math.round(draft.actuator.velocity_scale * 100)}
              min={10}
              max={100}
              step={5}
              readout={`${Math.round(draft.actuator.velocity_scale * 100)}%`}
              onValueChange={(v) =>
                update((c) => ({ ...c, actuator: { ...c.actuator, velocity_scale: v / 100 } }))
              }
            />
          </Field>
          <Field label="Accel scale">
            <Slider
              value={Math.round(draft.actuator.accel_scale * 100)}
              min={10}
              max={100}
              step={5}
              readout={`${Math.round(draft.actuator.accel_scale * 100)}%`}
              onValueChange={(v) =>
                update((c) => ({ ...c, actuator: { ...c.actuator, accel_scale: v / 100 } }))
              }
            />
          </Field>
          <Field label="Servo lag τ">
            <Slider
              value={Math.round(draft.actuator.tau_servo_s * 1000)}
              min={0}
              max={120}
              step={5}
              readout={`${Math.round(draft.actuator.tau_servo_s * 1000)} ms`}
              onValueChange={(v) =>
                update((c) => ({ ...c, actuator: { ...c.actuator, tau_servo_s: v / 1000 } }))
              }
            />
          </Field>
          <Field label="Cmd delay (steps)">
            <NumberInput
              value={draft.actuator.command_delay_steps}
              min={0}
              max={10}
              step={1}
              onValueChange={(v) =>
                update((c) => ({
                  ...c,
                  actuator: { ...c.actuator, command_delay_steps: Math.max(0, Math.round(v)) },
                }))
              }
            />
          </Field>
        </div>
      </Section>
    </div>
  );
}

export function ScenarioEditor() {
  const scenarios = useGuidanceStore((s) => s.scenarios);
  const activeScenario = useGuidanceStore((s) => s.activeScenario);
  const running = useGuidanceStore((s) => s.running);
  const runCustomConfig = useGuidanceStore((s) => s.runCustomConfig);

  const draft = useEditorStore((s) => s.draft);
  const rawJson = useEditorStore((s) => s.rawJson);
  const jsonError = useEditorStore((s) => s.jsonError);
  const loadingConfig = useEditorStore((s) => s.loadingConfig);
  const activeSection = useEditorStore((s) => s.activeSection);
  const savedScenarios = useEditorStore((s) => s.savedScenarios);
  const preview = useEditorStore((s) => s.preview);
  const previewLoading = useEditorStore((s) => s.previewLoading);
  const previewError = useEditorStore((s) => s.previewError);

  const setActiveSection = useEditorStore((s) => s.setActiveSection);
  const loadPreset = useEditorStore((s) => s.loadPreset);
  const loadConfig = useEditorStore((s) => s.loadConfig);
  const updateDraft = useEditorStore((s) => s.updateDraft);
  const setRawJson = useEditorStore((s) => s.setRawJson);
  const formatRawJson = useEditorStore((s) => s.formatRawJson);
  const saveCurrent = useEditorStore((s) => s.saveCurrent);
  const deleteSaved = useEditorStore((s) => s.deleteSaved);
  const requestPreview = useEditorStore((s) => s.requestPreview);

  const fileInputRef = useRef<HTMLInputElement | null>(null);
  const [selectedSavedId, setSelectedSavedId] = useState("");

  useEffect(() => {
    if (!draft && !loadingConfig) {
      void loadPreset(activeScenario);
    }
  }, [draft, loadingConfig, activeScenario, loadPreset]);

  const localErrors = draft ? validateDraftLocal(draft) : [];
  const allErrors = [...(jsonError ? [jsonError] : []), ...localErrors];
  const valid = draft != null && allErrors.length === 0;

  const handleExport = () => {
    if (!draft) return;
    const blob = new Blob([`${JSON.stringify(draft, null, 2)}\n`], {
      type: "application/json",
    });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = `${slugifyTitle(draft.custom_title?.trim() || draft.id)}.json`;
    a.click();
    URL.revokeObjectURL(url);
  };

  const handleImportFile = async (e: React.ChangeEvent<HTMLInputElement>) => {
    const file = e.target.files?.[0];
    if (!file) return;
    try {
      const text = await file.text();
      const parsed = JSON.parse(text) as ScenarioConfig;
      if (!parsed || typeof parsed.id !== "string") {
        throw new Error("File is not a valid ScenarioConfig JSON");
      }
      loadConfig(parsed);
      toast({ title: `Loaded ${file.name}`, tone: "success" });
    } catch (err) {
      toast({ title: err instanceof Error ? err.message : String(err), tone: "error" });
    } finally {
      e.target.value = "";
    }
  };

  const handleCopyCli = async () => {
    if (!draft) return;
    const cmd = buildCliCommand(draft);
    await navigator.clipboard.writeText(cmd);
    toast({ title: "CLI command copied", description: cmd, tone: "info" });
  };

  return (
    <div className="flex h-full min-h-0 flex-col bg-ground">
      {/* Header bar */}
      <div className="flex flex-wrap items-center justify-between gap-2 border-b border-line bg-surface px-3 py-2">
        <div className="flex flex-wrap items-center gap-2">
          <label className="sr-only" htmlFor="editor-preset-select">
            Base preset
          </label>
          <select
            id="editor-preset-select"
            aria-label="Load preset template"
            value={draft?.id ?? activeScenario}
            onChange={(e) => void loadPreset(e.target.value)}
            className="h-7 rounded-control border border-line bg-ground px-2 text-xs text-fg focus:border-signal focus:outline-none"
          >
            {scenarios.map((s) => (
              <option key={s.slug} value={s.slug}>
                {s.title}
              </option>
            ))}
          </select>

          <input
            type="text"
            aria-label="Custom scenario title"
            placeholder="Custom scenario title…"
            value={draft?.custom_title ?? ""}
            onChange={(e) => {
              const val = e.target.value;
              updateDraft((c) => ({ ...c, custom_title: val || null }));
            }}
            className="h-7 w-44 rounded-control border border-line bg-ground px-2 text-xs text-fg placeholder:text-fg-muted focus:border-signal focus:outline-none"
          />

          <Button
            size="sm"
            variant="secondary"
            disabled={!draft}
            onClick={() => {
              const saved = saveCurrent();
              if (saved) {
                setSelectedSavedId(saved.id);
                toast({ title: `Saved "${saved.name}" locally`, tone: "success" });
              }
            }}
            title="Save custom scenario in browser localStorage"
          >
            <Save className="size-3.5" />
            Save
          </Button>

          {savedScenarios.length > 0 && (
            <div className="flex items-center gap-1">
              <select
                aria-label="Load saved custom scenario"
                value={selectedSavedId}
                onChange={(e) => {
                  const id = e.target.value;
                  setSelectedSavedId(id);
                  const found = savedScenarios.find((s) => s.id === id);
                  if (found) loadConfig(found.config);
                }}
                className="h-7 rounded-control border border-line bg-ground px-2 text-xs text-fg focus:border-signal focus:outline-none"
              >
                <option value="">Saved ({savedScenarios.length})…</option>
                {savedScenarios.map((s) => (
                  <option key={s.id} value={s.id}>
                    {s.name}
                  </option>
                ))}
              </select>
              {selectedSavedId && (
                <Button
                  size="sm"
                  variant="ghost"
                  onClick={() => {
                    deleteSaved(selectedSavedId);
                    setSelectedSavedId("");
                  }}
                  title="Delete selected saved scenario"
                >
                  <Trash2 className="size-3.5" />
                </Button>
              )}
            </div>
          )}
        </div>

        <div className="flex flex-wrap items-center gap-1.5">
          <input
            ref={fileInputRef}
            type="file"
            accept=".json,application/json"
            onChange={(e) => void handleImportFile(e)}
            className="hidden"
          />
          <Button size="sm" variant="secondary" onClick={() => fileInputRef.current?.click()}>
            <Upload className="size-3.5" />
            Import
          </Button>
          <Button size="sm" variant="secondary" disabled={!draft} onClick={handleExport}>
            <Download className="size-3.5" />
            Export
          </Button>
          <Button size="sm" variant="secondary" disabled={!draft} onClick={() => void handleCopyCli()}>
            <Copy className="size-3.5" />
            CLI
          </Button>

          <Tooltip
            content={
              valid
                ? "All parameters satisfy backend validation bounds."
                : allErrors.join(" · ")
            }
          >
            <span className="inline-flex">
              <Badge tone={valid ? "normal" : "defect"}>
                {valid ? (
                  <span className="inline-flex items-center gap-1">
                    <CheckCircle2 className="size-3" /> Valid
                  </span>
                ) : (
                  <span className="inline-flex items-center gap-1">
                    <AlertTriangle className="size-3" /> {allErrors.length} invalid
                  </span>
                )}
              </Badge>
            </span>
          </Tooltip>

          <Button
            size="sm"
            disabled={!valid || running || !draft}
            onClick={() => draft && void runCustomConfig(draft)}
          >
            {running ? <RefreshCw className="size-3.5 animate-spin" /> : <Play className="size-3.5" />}
            Run in Studio
          </Button>
        </div>
      </div>

      {/* Main split workspace */}
      <div className="grid min-h-0 flex-1 grid-cols-1 gap-px bg-line lg:grid-cols-[480px_1fr]">
        {/* Left: Structured sections + Raw JSON */}
        <div className="flex min-h-0 flex-col bg-surface">
          <div className="flex shrink-0 items-center gap-1 border-b border-line px-3 py-2">
            {SECTIONS.map((sec) => {
              const active = sec.id === activeSection;
              return (
                <button
                  key={sec.id}
                  type="button"
                  onClick={() => setActiveSection(sec.id)}
                  className={`rounded-control px-2.5 py-1 text-xs font-medium transition-colors ${
                    active
                      ? "bg-signal text-white"
                      : "text-fg-muted hover:bg-ground/60 hover:text-fg"
                  }`}
                >
                  {sec.label}
                </button>
              );
            })}
          </div>

          <div className="min-h-0 flex-1 overflow-y-auto p-3">
            {!draft ? (
              <div className="flex items-center gap-2 text-xs text-fg-muted">
                <FolderOpen className="size-4" /> Loading configuration…
              </div>
            ) : activeSection === "task" ? (
              <TaskSection draft={draft} update={updateDraft} />
            ) : activeSection === "scene" ? (
              <SceneSection draft={draft} update={updateDraft} />
            ) : activeSection === "sensors" ? (
              <SensorsSection draft={draft} update={updateDraft} />
            ) : activeSection === "control" ? (
              <ControlSection draft={draft} update={updateDraft} />
            ) : (
              <div className="flex h-full min-h-[380px] flex-col gap-2">
                <div className="flex items-center justify-between">
                  <span className="text-[11px] font-medium text-fg-muted">
                    Full ScenarioConfig JSON (synced live; portable to `vg-cli run --config`)
                  </span>
                  <Button size="sm" variant="secondary" onClick={formatRawJson}>
                    Format
                  </Button>
                </div>
                {jsonError && (
                  <div className="rounded-control border border-defect/40 bg-defect/10 px-2.5 py-1.5 font-mono text-[11px] text-defect">
                    {jsonError}
                  </div>
                )}
                <textarea
                  aria-label="ScenarioConfig raw JSON"
                  value={rawJson}
                  onChange={(e) => setRawJson(e.target.value)}
                  spellCheck={false}
                  className="min-h-0 flex-1 resize-none rounded-control border border-line bg-ground p-2.5 font-mono text-[11px] leading-relaxed text-fg focus:border-signal focus:outline-none"
                />
              </div>
            )}
          </div>
        </div>

        {/* Right: Live 3D + t=0 Camera Preview */}
        <div className="flex min-h-0 flex-col bg-ground">
          <div className="flex h-9 shrink-0 items-center justify-between border-b border-line bg-surface px-3 text-xs">
            <span className="font-semibold text-fg">Live t = 0 scene preview</span>
            <div className="flex items-center gap-2">
              {preview?.ik_warning && <Badge tone="warning">{preview.ik_warning}</Badge>}
              {previewError && <Badge tone="defect">{previewError}</Badge>}
              <Button
                size="sm"
                variant="ghost"
                disabled={!valid || previewLoading}
                onClick={() => void requestPreview()}
              >
                <RefreshCw className={`size-3.5 ${previewLoading ? "animate-spin" : ""}`} />
                Refresh
              </Button>
            </div>
          </div>

          <div className="relative min-h-0 flex-1 bg-ground">
            {preview ? (
              <EditorPreview3D preview={preview} />
            ) : (
              <div className="grid h-full place-items-center text-xs text-fg-muted">
                {previewLoading ? "Rendering scene preview…" : "Waiting for scene preview…"}
              </div>
            )}
          </div>

          <div className="grid h-56 shrink-0 grid-cols-2 gap-px border-t border-line bg-line">
            <div className="flex min-h-0 flex-col bg-surface p-2">
              <span className="mb-1 font-mono text-[11px] text-fg-muted">
                Eye-in-Hand (t = 0{preview ? `, ${preview.image_width}×${preview.image_height}` : ""})
              </span>
              <div className="grid min-h-0 flex-1 place-items-center overflow-hidden rounded-control bg-black">
                {preview?.eih_png_base64 ? (
                  <img
                    src={`data:image/png;base64,${preview.eih_png_base64}`}
                    alt="Initial eye-in-hand camera preview"
                    className="max-h-full max-w-full object-contain"
                  />
                ) : (
                  <span className="text-[11px] text-fg-muted">
                    {draft?.fidelity === "analytical" ? "Tier A (no image rendered)" : "No preview image"}
                  </span>
                )}
              </div>
            </div>

            <div className="flex min-h-0 flex-col bg-surface p-2">
              <span className="mb-1 font-mono text-[11px] text-fg-muted">
                External Camera (t = 0)
              </span>
              <div className="grid min-h-0 flex-1 place-items-center overflow-hidden rounded-control bg-black">
                {preview?.ext_png_base64 ? (
                  <img
                    src={`data:image/png;base64,${preview.ext_png_base64}`}
                    alt="Initial external camera preview"
                    className="max-h-full max-w-full object-contain"
                  />
                ) : (
                  <span className="text-[11px] text-fg-muted">
                    {draft?.fidelity === "analytical" ? "Tier A (no image rendered)" : "No preview image"}
                  </span>
                )}
              </div>
            </div>
          </div>
        </div>
      </div>
    </div>
  );
}
