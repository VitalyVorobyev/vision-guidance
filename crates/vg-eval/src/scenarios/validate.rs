//! Bounds and interval checks of a [`ScenarioConfig`]: the one place a configuration is
//! validated before it runs (presets, editor configs, CLI files and request overrides).

use vg_core::FidelityTier;
use vg_sim::Surface3D;

use super::config::{AcceptanceGate, ScenarioConfig};
use crate::runner::{RunnerKind, runner_kind};

/// The most control steps that a valid configuration can have: the longest duration at the
/// smallest `dt_s`.
pub const MAX_RUN_STEPS: usize = 30_000;

impl ScenarioConfig {
    /// What a reader of a valid configuration may take for something else, one sentence each.
    #[must_use]
    pub fn notes(&self) -> Vec<String> {
        let mut notes = Vec::new();
        if runner_kind(self) == RunnerKind::Laser
            && self.gate.max_yaw_rms_deg.is_some()
            && self.gate.max_normal_rms_deg.is_none()
        {
            notes.push(
                "gate.max_yaw_rms_deg limits the rotation about the surface normal. The normal \
                 error has no limit; gate.max_normal_rms_deg sets one."
                    .to_owned(),
            );
        }
        notes
    }

    /// Validate configuration bounds and interval consistency before running or previewing.
    pub fn validate(&self) -> Result<(), Vec<String>> {
        let mut errors = Vec::new();
        // The log copies the tier, so it must be the one the runner produces.
        match self.fidelity {
            FidelityTier::Analytical if self.id.is_e5_laser() => errors
                .push("fidelity: laser scenarios run on tier B (synthetic_image) only".to_owned()),
            FidelityTier::Analytical | FidelityTier::SyntheticImage => {}
            _ => errors.push(
                "fidelity: a simulated run is tier A (analytical) or B (synthetic_image)"
                    .to_owned(),
            ),
        }
        if !self.dt_s.is_finite() || !(0.001..=0.1).contains(&self.dt_s) {
            errors.push("dt_s must be finite and within [0.001, 0.1] s".to_owned());
        }
        if !self.duration_s.is_finite() || !(0.2..=30.0).contains(&self.duration_s) {
            errors.push("duration_s must be finite and within [0.2, 30.0] s".to_owned());
        }
        if !self.initial_offset_mm_deg.iter().all(|v| v.is_finite()) {
            errors.push("initial_offset_mm_deg entries must be finite".to_owned());
        }
        if !self.timing.camera_fps.is_finite() || !(0.5..=200.0).contains(&self.timing.camera_fps) {
            errors.push("timing.camera_fps must be finite and within [0.5, 200.0] Hz".to_owned());
        }
        if !self.timing.delay_s.is_finite() || self.timing.delay_s < 0.0 {
            errors.push("timing.delay_s must be finite and >= 0".to_owned());
        }
        if !self.timing.jitter_s.is_finite() || self.timing.jitter_s < 0.0 {
            errors.push("timing.jitter_s must be finite and >= 0".to_owned());
        }
        if !self.timing.pixel_noise_std_px.is_finite() || self.timing.pixel_noise_std_px < 0.0 {
            errors.push("timing.pixel_noise_std_px must be finite and >= 0".to_owned());
        }
        if !self.timing.random_dropout_prob.is_finite()
            || !(0.0..=1.0).contains(&self.timing.random_dropout_prob)
        {
            errors.push("timing.random_dropout_prob must be within [0.0, 1.0]".to_owned());
        }
        if !self.render.noise_std_dn.is_finite() || self.render.noise_std_dn < 0.0 {
            errors.push("render.noise_std_dn must be finite and >= 0".to_owned());
        }
        if let Some((start_s, end_s)) = self.render_occlusion_window
            && (!start_s.is_finite() || !end_s.is_finite() || start_s < 0.0 || end_s <= start_s)
        {
            errors.push("render_occlusion_window must satisfy 0 <= start_s < end_s".to_owned());
        }
        for (i, (start_s, end_s)) in self.timing.dropout_windows.iter().enumerate() {
            if !start_s.is_finite() || !end_s.is_finite() || *start_s < 0.0 || *end_s <= *start_s {
                errors.push(format!(
                    "timing.dropout_windows[{i}] must satisfy 0 <= start_s < end_s"
                ));
            }
        }
        if !self.actuator.velocity_scale.is_finite()
            || !(0.01..=2.0).contains(&self.actuator.velocity_scale)
        {
            errors.push("actuator.velocity_scale must be within [0.01, 2.0]".to_owned());
        }
        if !self.actuator.accel_scale.is_finite()
            || !(0.01..=2.0).contains(&self.actuator.accel_scale)
        {
            errors.push("actuator.accel_scale must be within [0.01, 2.0]".to_owned());
        }
        let standoff = self.contour.desired_standoff_m;
        if standoff.is_some_and(|m| !(0.10..=1.0).contains(&m)) {
            errors.push("contour.desired_standoff_m must be within [0.10, 1.0] m".to_owned());
        }
        if self
            .set_point_height_m
            .is_some_and(|m| !(0.10..=1.0).contains(&m))
        {
            errors.push("set_point_height_m must be within [0.10, 1.0] m".to_owned());
        }
        let set_point =
            runner_kind(self) == RunnerKind::Analytical && self.controller.guidance_law().is_some();
        if self.set_point_height_m.is_some() && !set_point {
            errors.push(
                "set_point_height_m is only for an analytical run with controller pbvs or ibvs"
                    .to_owned(),
            );
        }
        if self
            .tool_gap_mm
            .is_some_and(|mm| !(0.0..=100.0).contains(&mm) || mm == 0.0)
        {
            errors.push("tool_gap_mm must be above 0 and at most 100 mm".to_owned());
        }
        if let Some([x, y, z, roll, pitch, yaw]) = self.tool_error_mm_deg {
            let within = |values: [f64; 3], max: f64| values.iter().all(|v| v.abs() <= max);
            if !within([x, y, z], 50.0) || !within([roll, pitch, yaw], 20.0) {
                errors.push(
                    "tool_error_mm_deg must be within [-50, 50] mm and [-20, 20] deg".to_owned(),
                );
            }
        }
        if !self.part_elevation_mm.is_finite()
            || !(-150.0..=150.0).contains(&self.part_elevation_mm)
        {
            errors.push("part_elevation_mm must be finite and within [-150, 150] mm".to_owned());
        }
        if !self
            .part_tilt_deg
            .iter()
            .all(|v| v.is_finite() && v.abs() <= 35.0)
        {
            errors.push("part_tilt_deg angles must be finite and within [-35, 35] deg".to_owned());
        }
        if self.part_lies_flat()
            && (self.part_elevation_mm != 0.0 || self.part_tilt_deg != [0.0; 2])
        {
            errors.push(
                "part_elevation_mm and part_tilt_deg have no effect in an analytical run, whose \
                 part lies flat on the table: contour runs with fidelity synthetic_image and pose \
                 reach use them"
                    .to_owned(),
            );
        }
        let m = &self.calibration_mismatch;
        if ![m.eih_dx_mm, m.eih_dy_mm, m.eih_dz_mm, m.eih_dyaw_deg]
            .iter()
            .chain(&m.eih_dtilt_deg)
            .all(|v| v.is_finite())
        {
            errors.push("calibration_mismatch entries must be finite".to_owned());
        }
        if let Some(pr) = &self.pose_reach {
            let b = &pr.start_box;
            if ![b.xy_mm, b.z_mm[0], b.z_mm[1], b.yaw_deg, b.tilt_deg]
                .iter()
                .all(|v| v.is_finite())
            {
                errors.push("pose_reach.start_box entries must be finite".to_owned());
            } else if b.z_mm[0] > b.z_mm[1] {
                errors.push("pose_reach.start_box.z_mm must be [min, max]".to_owned());
            }
        }
        if let Some(of) = &self.object_follow {
            if self.fidelity != FidelityTier::SyntheticImage {
                errors.push("object_follow runs on tier B (synthetic_image) only".to_owned());
            }
            if self.render.shading == vg_sim::Shading::Flat {
                errors.push(
                    "object_follow renders with lit or photometric shading, not flat".to_owned(),
                );
            }
            if self.pose_reach.is_some() {
                errors.push("object_follow and pose_reach are exclusive".to_owned());
            }
            match self.object_motion {
                vg_sim::ObjectMotion::Rigid6Dof(m) => {
                    if let Err(e) = m.validate(&of.platform) {
                        errors.push(format!("object_motion: {e}"));
                    }
                }
                _ => errors.push("object_follow needs a rigid6_dof object_motion".to_owned()),
            }
            if of.look_again {
                let what = if of.scene.is_some() {
                    Some("a cluttered scene")
                } else if of.static_camera.is_some() {
                    Some("a static camera")
                } else if !matches!(self.object_motion, vg_sim::ObjectMotion::Rigid6Dof(m) if m.is_still())
                {
                    Some("a moving part")
                } else {
                    None
                };
                if let Some(what) = what {
                    errors.push(format!(
                        "object_follow.look_again needs one part at rest under the wrist camera, but {} has {what}",
                        self.id.slug()
                    ));
                }
            }
            if !of.eih_scale.is_finite() || !(0.5..=4.0).contains(&of.eih_scale) {
                errors.push("object_follow.eih_scale must be within [0.5, 4]".to_owned());
            }
            let g = &of.goal;
            if !(0.15..=0.6).contains(&g.standoff_m)
                || !(30.0..=90.0).contains(&g.elevation_deg)
                || !g.azimuth_deg.is_finite()
            {
                errors.push(
                    "object_follow.goal: standoff_m within [0.15, 0.6], elevation_deg within [30, 90]"
                        .to_owned(),
                );
            }
            if let Some(st) = of.station {
                if ![st.x_m, st.y_m, st.yaw_rad].iter().all(|v| v.is_finite())
                    || st.x_m.abs() > 0.5
                    || st.y_m.abs() > 0.5
                {
                    errors.push("object_follow.station must be finite and on the table".to_owned());
                }
                if of.scene.is_some() || of.static_camera.is_some() {
                    errors.push(
                        "object_follow.station applies to a single part under the wrist camera; scene and static_camera have their own"
                            .to_owned(),
                    );
                }
            }
            if let Some(o) = of.occluder
                && !(o.start_s.is_finite() && o.end_s.is_finite() && o.start_s <= o.end_s)
            {
                errors.push("object_follow.occluder: start_s <= end_s".to_owned());
            }
            if let Some(sc) = &of.static_camera {
                errors.extend(sc.validation_errors());
                // The static camera's error is `static_camera.ext_mismatch_*`; the config-level
                // one would be overwritten silently, so it is refused instead.
                if self.calibration_mismatch.has_external() {
                    errors.push(
                        "calibration_mismatch.ext_d_mm / ext_drot_deg must be zero with object_follow.static_camera (set static_camera.ext_mismatch_mm / ext_mismatch_deg instead)"
                            .to_owned(),
                    );
                }
                if of.scene.is_some() {
                    errors.push(
                        "object_follow.static_camera and object_follow.scene are exclusive"
                            .to_owned(),
                    );
                }
                if of.occluder.is_some() {
                    errors.push(
                        "object_follow.static_camera has no pixel occluder (the robot occludes)"
                            .to_owned(),
                    );
                }
            }
        }
        if let Some(surf) = &self.surface_3d {
            if !surf.yaw_deg().is_finite() || surf.yaw_deg().abs() > 180.0 {
                errors.push("surface_3d.yaw_deg must be within [-180, 180]".to_owned());
            }
            match surf {
                Surface3D::TiltedPlaneSeam {
                    origin_world_m,
                    yaw_deg: _,
                    tilt_x_deg,
                    tilt_y_deg,
                    seam_half_length_m,
                    groove_depth_m,
                    groove_half_width_m,
                } => {
                    if !origin_world_m.iter().all(|v| v.is_finite()) {
                        errors.push("surface_3d.origin_world_m must be finite".to_owned());
                    }
                    if !tilt_x_deg.is_finite() || tilt_x_deg.abs() > 45.0 {
                        errors.push("surface_3d.tilt_x_deg must be within [-45, 45]".to_owned());
                    }
                    if !tilt_y_deg.is_finite() || tilt_y_deg.abs() > 45.0 {
                        errors.push("surface_3d.tilt_y_deg must be within [-45, 45]".to_owned());
                    }
                    if !seam_half_length_m.is_finite() || *seam_half_length_m <= 0.01 {
                        errors.push("surface_3d.seam_half_length_m must be > 0.01 m".to_owned());
                    }
                    if !groove_depth_m.is_finite() || !(0.0..=0.03).contains(groove_depth_m) {
                        errors.push("surface_3d.groove_depth_m must be in [0, 0.03] m".to_owned());
                    }
                    if !groove_half_width_m.is_finite()
                        || !(0.0005..=0.05).contains(groove_half_width_m)
                    {
                        errors.push(
                            "surface_3d.groove_half_width_m must be in [0.0005, 0.05] m".to_owned(),
                        );
                    }
                }
                Surface3D::CylindricalFilletSeam {
                    origin_world_m,
                    yaw_deg: _,
                    radius_m,
                    roll_deg,
                    seam_half_length_m,
                    groove_depth_m,
                    groove_half_width_m,
                } => {
                    if !origin_world_m.iter().all(|v| v.is_finite()) {
                        errors.push("surface_3d.origin_world_m must be finite".to_owned());
                    }
                    if !radius_m.is_finite() || !(0.05..=5.0).contains(radius_m) {
                        errors.push("surface_3d.radius_m must be in [0.05, 5.0] m".to_owned());
                    }
                    if !roll_deg.is_finite() || roll_deg.abs() > 45.0 {
                        errors.push("surface_3d.roll_deg must be within [-45, 45]".to_owned());
                    }
                    if !seam_half_length_m.is_finite() || *seam_half_length_m <= 0.01 {
                        errors.push("surface_3d.seam_half_length_m must be > 0.01 m".to_owned());
                    }
                    if !groove_depth_m.is_finite() || !(0.0..=0.03).contains(groove_depth_m) {
                        errors.push("surface_3d.groove_depth_m must be in [0, 0.03] m".to_owned());
                    }
                    if !groove_half_width_m.is_finite()
                        || !(0.0005..=0.05).contains(groove_half_width_m)
                    {
                        errors.push(
                            "surface_3d.groove_half_width_m must be in [0.0005, 0.05] m".to_owned(),
                        );
                    }
                }
                Surface3D::LapJointSeam {
                    origin_world_m,
                    yaw_deg: _,
                    tilt_x_deg,
                    tilt_y_deg,
                    seam_half_length_m,
                    step_height_m,
                } => {
                    if !origin_world_m.iter().all(|v| v.is_finite()) {
                        errors.push("surface_3d.origin_world_m must be finite".to_owned());
                    }
                    if !tilt_x_deg.is_finite() || tilt_x_deg.abs() > 45.0 {
                        errors.push("surface_3d.tilt_x_deg must be within [-45, 45]".to_owned());
                    }
                    if !tilt_y_deg.is_finite() || tilt_y_deg.abs() > 45.0 {
                        errors.push("surface_3d.tilt_y_deg must be within [-45, 45]".to_owned());
                    }
                    if !seam_half_length_m.is_finite() || *seam_half_length_m <= 0.01 {
                        errors.push("surface_3d.seam_half_length_m must be > 0.01 m".to_owned());
                    }
                    if !step_height_m.is_finite() || !(0.001..=0.025).contains(step_height_m) {
                        errors.push(
                            "surface_3d.step_height_m must be in [0.001, 0.025] m".to_owned(),
                        );
                    }
                }
                Surface3D::FilletCornerSeam {
                    origin_world_m,
                    yaw_deg: _,
                    tilt_x_deg,
                    tilt_y_deg,
                    seam_half_length_m,
                    dihedral_deg,
                } => {
                    if !origin_world_m.iter().all(|v| v.is_finite()) {
                        errors.push("surface_3d.origin_world_m must be finite".to_owned());
                    }
                    if !tilt_x_deg.is_finite() || tilt_x_deg.abs() > 45.0 {
                        errors.push("surface_3d.tilt_x_deg must be within [-45, 45]".to_owned());
                    }
                    if !tilt_y_deg.is_finite() || tilt_y_deg.abs() > 45.0 {
                        errors.push("surface_3d.tilt_y_deg must be within [-45, 45]".to_owned());
                    }
                    if !seam_half_length_m.is_finite() || *seam_half_length_m <= 0.01 {
                        errors.push("surface_3d.seam_half_length_m must be > 0.01 m".to_owned());
                    }
                    if !dihedral_deg.is_finite() || !(85.0..=155.0).contains(dihedral_deg) {
                        errors.push("surface_3d.dihedral_deg must be in [85, 155]".to_owned());
                    }
                }
                Surface3D::CurvedVariableGapSeam {
                    origin_world_m,
                    yaw_deg: _,
                    tilt_x_deg,
                    tilt_y_deg,
                    seam_half_length_m,
                    lateral_amp_m,
                    lateral_wavelength_m,
                    groove_depth_min_m,
                    groove_depth_max_m,
                    groove_half_width_min_m,
                    groove_half_width_max_m,
                } => {
                    if !origin_world_m.iter().all(|v| v.is_finite()) {
                        errors.push("surface_3d.origin_world_m must be finite".to_owned());
                    }
                    if !tilt_x_deg.is_finite() || tilt_x_deg.abs() > 45.0 {
                        errors.push("surface_3d.tilt_x_deg must be within [-45, 45]".to_owned());
                    }
                    if !tilt_y_deg.is_finite() || tilt_y_deg.abs() > 45.0 {
                        errors.push("surface_3d.tilt_y_deg must be within [-45, 45]".to_owned());
                    }
                    if !seam_half_length_m.is_finite() || *seam_half_length_m <= 0.01 {
                        errors.push("surface_3d.seam_half_length_m must be > 0.01 m".to_owned());
                    }
                    if !lateral_amp_m.is_finite() || lateral_amp_m.abs() > 0.04 {
                        errors
                            .push("surface_3d.lateral_amp_m must be in [-0.04, 0.04] m".to_owned());
                    }
                    if !lateral_wavelength_m.is_finite() || *lateral_wavelength_m < 0.03 {
                        errors.push("surface_3d.lateral_wavelength_m must be >= 0.03 m".to_owned());
                    }
                    if !groove_depth_min_m.is_finite()
                        || !groove_depth_max_m.is_finite()
                        || *groove_depth_min_m < 0.0005
                        || *groove_depth_max_m < *groove_depth_min_m
                    {
                        errors.push("surface_3d.groove_depth_{min,max}_m invalid".to_owned());
                    }
                    if !groove_half_width_min_m.is_finite()
                        || !groove_half_width_max_m.is_finite()
                        || *groove_half_width_min_m < 0.001
                        || *groove_half_width_max_m < *groove_half_width_min_m
                    {
                        errors.push("surface_3d.groove_half_width_{min,max}_m invalid".to_owned());
                    }
                }
            }
        }
        let lookahead = self.laser.control.tool_lookahead_m;
        if lookahead.is_some_and(|m| !(0.0..=0.08).contains(&m)) {
            errors.push("laser.control.tool_lookahead_m must be in [0.0, 0.08] m".to_owned());
        }
        if !self.laser.hazards.ghost_reflection_strength.is_finite()
            || !(0.0..=1.0).contains(&self.laser.hazards.ghost_reflection_strength)
        {
            errors.push("laser.hazards.ghost_reflection_strength must be in [0.0, 1.0]".to_owned());
        }
        errors.extend(gate_errors(&self.gate));
        let follow = self.object_follow.as_ref().map(|of| of.gates);
        for (name, val, max) in [
            (
                "object_follow.gates.max_lost_frame_frac",
                follow.and_then(|g| g.max_lost_frame_frac),
                1.0,
            ),
            (
                "object_follow.gates.min_coverage_95_pct",
                follow.and_then(|g| g.min_coverage_95_pct),
                100.0,
            ),
        ] {
            if val.is_some_and(|v| !(0.0..=max).contains(&v)) {
                errors.push(format!("{name} must be within [0, {max}]"));
            }
        }
        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors)
        }
    }
}

/// Limits of `gate` that are out of range.
pub(crate) fn gate_errors(gate: &AcceptanceGate) -> Vec<String> {
    let mut errors = Vec::new();
    for (name, val) in [
        ("max_cross_track_rms_mm", gate.max_cross_track_rms_mm),
        ("max_final_pos_mm", gate.max_final_pos_mm),
        ("max_yaw_rms_deg", gate.max_yaw_rms_deg),
        ("max_tilt_rms_deg", gate.max_tilt_rms_deg),
        ("max_normal_rms_deg", gate.max_normal_rms_deg),
        ("max_standoff_rms_mm", gate.max_standoff_rms_mm),
        ("max_final_standoff_mm", gate.max_final_standoff_mm),
        (
            "max_cross_track_before_event_mm",
            gate.max_cross_track_before_event_mm,
        ),
        ("max_yaw_before_event_deg", gate.max_yaw_before_event_deg),
    ] {
        if val.is_some_and(|v| !v.is_finite() || v <= 0.0) {
            errors.push(format!("gate.{name} must be finite and > 0"));
        }
    }
    for (name, val, max) in [
        ("min_progress_frac", gate.min_progress_frac, 1.0),
        (
            "max_height_approach_frac",
            gate.max_height_approach_frac,
            1.0,
        ),
        (
            "min_tracking_coverage_pct",
            gate.min_tracking_coverage_pct,
            100.0,
        ),
        (
            "min_watchdog_evaluated_frac",
            gate.min_watchdog_evaluated_frac,
            1.0,
        ),
    ] {
        if val.is_some_and(|v| !(0.0..=max).contains(&v)) {
            errors.push(format!("gate.{name} must be within [0, {max}]"));
        }
    }
    errors
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenarios::ScenarioId;
    use crate::sim_loop::step_count;

    #[test]
    fn no_valid_run_has_more_steps_than_the_maximum() {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E0PbvsConverge);
        cfg.dt_s = 0.001;
        cfg.duration_s = 30.0;
        assert_eq!(cfg.validate(), Ok(()));
        assert_eq!(step_count(&cfg), MAX_RUN_STEPS);
        cfg.duration_s = 30.001;
        assert!(cfg.validate().is_err());
        cfg.duration_s = 30.0;
        cfg.dt_s = 0.000_999;
        assert!(cfg.validate().is_err());
    }
}
