import { NumberInput, Switch, Tooltip } from "@vitavision/ui";
import { Info } from "lucide-react";
import type { LaserRunConfig, ScenarioConfig, StereoCalibrationMismatch } from "../../types/api";

type UpdateDraft = (fn: (prev: ScenarioConfig) => ScenarioConfig) => void;

/** Props every editor section takes: the draft config and a functional updater for it. */
export interface SectionProps {
  draft: ScenarioConfig;
  update: UpdateDraft;
}

export function defaultStereoMismatch(cfg: ScenarioConfig): StereoCalibrationMismatch {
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

export function TipLabel({ label, tip }: { label: string; tip: string }) {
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

export function OptionalNumberField({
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

export function defaultLaserConfig(cfg: ScenarioConfig): LaserRunConfig {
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
        max_pos_sigma_mm: 5.0,
        // Required by the server (`vg_control::Surface3dControlConfig` has no defaults for these).
        safety: { max_stale_s: 0.25, max_dropout_s: 0.5, stale_clear_margin_s: 0.02, min_hold_s: 0.03 },
        dls: {
          lambda_min: 0.001,
          lambda_max: 0.08,
          manipulability_threshold: 0.015,
          velocity_scale: 0.5,
          max_linear_speed_m_s: 0.25,
          max_angular_speed_rad_s: 1.6,
        },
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
