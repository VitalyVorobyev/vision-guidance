//! Bounds and interval checks of a [`ScenarioConfig`]: the one place a configuration is
//! validated before it runs (presets, editor configs, CLI files and request overrides).

use vg_core::FidelityTier;
use vg_sim::{
    GlareSpot, MotionValidationError, PhotometricConfig, RenderConfig, Shading, Surface3D,
    TimingPerturbations,
};

use super::config::{AcceptanceGate, PlanarContourSpec, ScenarioConfig, SeamKind};
use super::search_limits::search_errors;
use super::title::title_error;
use super::unread::unread_notes;
use crate::runner::{RunnerKind, runner_kind};
use serde::{Deserialize, Serialize};

/// The most control steps that a valid configuration can have: the longest duration at the
/// smallest `dt_s`.
pub const MAX_RUN_STEPS: usize = 30_000;

/// Why a [`ScenarioConfig`] cannot be run.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ConfigError {
    /// Dot path of the setting or of the group of settings at fault, with the index of a list
    /// (`timing.dropout_windows.0`). Empty for a rule between settings of different groups.
    pub path: String,
    /// The whole sentence. It names the setting, so it is complete without `path`.
    pub text: String,
}

impl ConfigError {
    /// `text` says it all, `path` says where.
    pub(crate) fn new(path: impl Into<String>, text: impl Into<String>) -> Self {
        Self {
            path: path.into(),
            text: text.into(),
        }
    }

    /// The setting `path` breaks `rule`: "`path` `rule`".
    pub(crate) fn at(path: impl Into<String>, rule: impl AsRef<str>) -> Self {
        let path = path.into();
        let text = format!("{path} {}", rule.as_ref());
        Self { path, text }
    }

    /// An error that no setting of the scenario causes, such as one in a cell file.
    #[must_use]
    pub fn of_no_setting(text: String) -> Self {
        Self::new("", text)
    }

    /// The sentences of `errors` in one line.
    #[must_use]
    pub fn join(errors: &[Self]) -> String {
        let texts: Vec<&str> = errors.iter().map(|e| e.text.as_str()).collect();
        texts.join("; ")
    }
}

impl From<vg_core::MissingRole> for ConfigError {
    fn from(missing: vg_core::MissingRole) -> Self {
        Self::of_no_setting(missing.to_string())
    }
}

impl std::fmt::Display for ConfigError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.text)
    }
}

impl std::error::Error for ConfigError {}

/// The refusal of a height (`raised`) or a tilt of the plane under the part in a run of `cfg`, which
/// has no such plane. `block` is the place of the two settings.
pub(super) fn part_plane_without_effect(
    cfg: &ScenarioConfig,
    block: &str,
    raised: bool,
) -> ConfigError {
    let why = match runner_kind(cfg) {
        RunnerKind::Laser => "a laser run, where task.surface_3d places the panel",
        RunnerKind::ObjectFollow => "a run with a 3D part, where object_motion and task place it",
        _ => "an analytical run, whose part lies flat on the table",
    };
    let text = format!(
        "part_elevation_mm and part_tilt_deg have no effect in {why}: contour runs with fidelity \
         synthetic_image and pose reach use them"
    );
    // At the setting that a form has to show, so that it can be put back.
    let setting = if raised {
        "part_elevation_mm"
    } else {
        "part_tilt_deg"
    };
    ConfigError::new(format!("{block}{setting}"), text)
}

/// The bounds of the settings that only a contour run has.
fn check_planar(run: &PlanarContourSpec, errors: &mut Vec<ConfigError>) {
    // A user interface may send the same number to both, and one of them has single precision.
    let held_mm = run.contour.desired_lateral_offset_mm;
    if !held_mm.is_finite() || run.contour_offset_mm != held_mm as f32 {
        errors.push(ConfigError::new(
            "",
            "task.contour_offset_mm and task.contour.desired_lateral_offset_mm must be finite and \
             equal: the path is planned with the first one and the arm holds the second one, so set \
             both",
        ));
    }
    let standoff = run.contour.desired_standoff_m;
    if standoff.is_some_and(|m| !(0.10..=1.0).contains(&m)) {
        errors.push(ConfigError::at(
            "task.contour.desired_standoff_m",
            "must be within [0.10, 1.0] m",
        ));
    }
    let filter = &run.contour.delay_filter;
    for (setting, limit, unit) in [
        ("max_part_speed_m_s", filter.max_part_speed_m_s, "m/s"),
        (
            "max_part_turn_rate_rad_s",
            filter.max_part_turn_rate_rad_s,
            "rad/s",
        ),
    ] {
        if !limit.is_finite() || limit < 0.0 {
            errors.push(ConfigError::at(
                format!("task.contour.delay_filter.{setting}"),
                format!("must be at least 0 {unit}"),
            ));
        }
    }
    if run
        .tool_gap_mm
        .is_some_and(|mm| !(0.0..=100.0).contains(&mm) || mm == 0.0)
    {
        errors.push(ConfigError::at(
            "task.tool_gap_mm",
            "must be above 0 and at most 100 mm",
        ));
    }
    if let Some([x, y, z, roll, pitch, yaw]) = run.tool_error_mm_deg {
        let within = |values: [f64; 3], max: f64| values.iter().all(|v| v.abs() <= max);
        if !within([x, y, z], 50.0) || !within([roll, pitch, yaw], 20.0) {
            errors.push(ConfigError::at(
                "task.tool_error_mm_deg",
                "must be within [-50, 50] mm and [-20, 20] deg",
            ));
        }
    }
}

impl ScenarioConfig {
    /// What a reader of a valid configuration may take for something else, one sentence each.
    #[must_use]
    pub fn notes(&self) -> Vec<String> {
        let mut notes = unread_notes(self);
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
        // Accepted, because older files have it and their runs must stay what they are.
        let Some(run) = self.planar() else {
            return notes;
        };
        if run.fidelity == FidelityTier::SyntheticImage {
            if run.initial_offset_mm_deg != [0.0; 4] {
                notes.push(
                    "initial_offset_mm_deg has no effect with fidelity synthetic_image: that run \
                     starts above the contour that the overhead camera sees."
                        .to_owned(),
                );
            }
            let holds = "so the arm holds at the start until the controller stops";
            if run.controller.to_set_point().is_some() {
                notes.push(format!(
                    "controller pbvs and ibvs take no picture in a contour run on images, {holds}. \
                     Choose contour_closed_loop or open_loop_baseline."
                ));
            } else if run.traces_a_line() && run.is_closed_loop() {
                notes.push(format!(
                    "external_prior_mode straight_line finds no contour that the wrist camera could \
                     follow, {holds}. Choose controller open_loop_baseline, or another \
                     external_prior_mode."
                ));
            }
        } else {
            // Accepted for the same reason.
            let usual = PlanarContourSpec::straight_line();
            let ignored = [
                ("custom_scene", run.custom_scene.is_some()),
                ("external_prior_mode straight_line", run.traces_a_line()),
                ("shape_preset", run.shape_preset != usual.shape_preset),
                (
                    "global_reloc_fps",
                    run.global_reloc_fps != usual.global_reloc_fps,
                ),
                (
                    "global_reloc_delay_s",
                    run.global_reloc_delay_s != usual.global_reloc_delay_s,
                ),
                ("inject_false_proposals", run.inject_false_proposals),
                (
                    "false_proposal_times_s",
                    run.false_proposal_times_s != usual.false_proposal_times_s,
                ),
                (
                    "reject_glare_stations",
                    run.reject_glare_stations != usual.reject_glare_stations,
                ),
            ];
            for (setting, _) in ignored.into_iter().filter(|(_, is_set)| *is_set) {
                notes.push(format!(
                    "{setting} has no effect with fidelity analytical: that run follows a computed \
                     straight line. Choose synthetic_image to use it."
                ));
            }
        }
        notes
    }

    /// Settings of the task that contradict each other, or that it needs and that are missing.
    fn task_errors(&self) -> Vec<ConfigError> {
        let mut errors = Vec::new();
        match self.seam().map(|seam| (seam.seam_kind, &seam.surface_3d)) {
            Some((None, None)) => errors.push(ConfigError::at(
                "task",
                "seam needs seam_kind or surface_3d, and both are missing",
            )),
            Some((Some(kind), Some(surface))) if kind != SeamKind::of(surface) => {
                errors.push(ConfigError::at(
                    "task.seam_kind",
                    "must be the kind of surface_3d, which states the seam: leave seam_kind out",
                ));
            }
            _ => {}
        }
        if let Some(run) = self.planar()
            && run.controller.to_set_point().is_some()
            && run.fidelity != FidelityTier::SyntheticImage
        {
            errors.push(ConfigError::at(
                "task.controller",
                "must be contour_closed_loop or open_loop_baseline in a planar_contour run without \
                 images; pbvs and ibvs are controllers of the task set_point",
            ));
        }
        errors
    }

    /// Settings with another value than the default that the runner of this scenario never reads.
    /// The run would be the same without them, so nobody should conclude anything from it.
    #[must_use]
    pub fn ignored_settings(&self) -> Vec<ConfigError> {
        let kind = runner_kind(self);
        let renders = self.fidelity() == FidelityTier::SyntheticImage;
        let mut ignored = Vec::new();
        let (elevation_mm, tilt_deg) = self.part_plane();
        let raised = elevation_mm != 0.0;
        if !self.uses_part_plane() && (raised || tilt_deg != [0.0; 2]) {
            ignored.push(part_plane_without_effect(self, "task.", raised));
        }
        let pixel_noise_px = TimingPerturbations::default().pixel_noise_std_px;
        if renders && self.timing.pixel_noise_std_px != pixel_noise_px {
            let rule = format!(
                "has no effect in a run that renders images (leave it at {pixel_noise_px}): \
                 render.noise_std_dn sets the noise of the image"
            );
            ignored.push(ConfigError::at("timing.pixel_noise_std_px", rule));
        }
        let render = RenderConfig::default();
        if kind == RunnerKind::Laser {
            if self.render.shading != render.shading {
                ignored.push(ConfigError::at(
                    "render.shading",
                    "has no effect in a laser run, which has its own renderer: leave it at lit",
                ));
            }
        } else if renders
            && self.render.shading == Shading::Photometric
            && self.render.noise_std_dn != render.noise_std_dn
        {
            let rule = format!(
                "has no effect with photometric shading (leave it at {}): render.photometric sets \
                 the noise of the sensor",
                render.noise_std_dn
            );
            ignored.push(ConfigError::at("render.noise_std_dn", rule));
        }
        ignored
    }

    /// Validate configuration bounds and interval consistency before running or previewing.
    ///
    /// # Errors
    /// Returns one message for each fault, see also [`Self::ignored_settings`].
    pub fn validate(&self) -> Result<(), Vec<ConfigError>> {
        self.check(self.ignored_settings())
    }

    /// [`Self::validate`] for a run that was made already and is only drawn: a setting that the
    /// runner never reads does not change what is shown.
    ///
    /// # Errors
    /// Returns one message for each fault.
    pub fn validate_to_draw(&self) -> Result<(), Vec<ConfigError>> {
        self.check(Vec::new())
    }

    fn check(&self, ignored_settings: Vec<ConfigError>) -> Result<(), Vec<ConfigError>> {
        let mut errors = self.task_errors();
        errors.extend(self.own_cell().err());
        errors.extend(title_error(self));
        // The log copies the tier, so it must be the one the runner produces.
        match self.fidelity() {
            FidelityTier::Analytical | FidelityTier::SyntheticImage => {}
            _ => errors.push(ConfigError::new(
                "task.fidelity",
                "task.fidelity: a simulated run is tier A (analytical) or B (synthetic_image)",
            )),
        }
        if !self.dt_s.is_finite() || !(0.001..=0.1).contains(&self.dt_s) {
            errors.push(ConfigError::at(
                "dt_s",
                "must be finite and within [0.001, 0.1] s",
            ));
        }
        if !self.duration_s.is_finite() || !(0.2..=30.0).contains(&self.duration_s) {
            errors.push(ConfigError::at(
                "duration_s",
                "must be finite and within [0.2, 30.0] s",
            ));
        }
        let planar = self.planar();
        let set_point = self.set_point();
        let offset = planar
            .map(|run| run.initial_offset_mm_deg)
            .or(set_point.map(|run| run.initial_offset_mm_deg));
        if offset.is_some_and(|offset| !offset.iter().all(|v| v.is_finite())) {
            errors.push(ConfigError::at(
                "task.initial_offset_mm_deg",
                "entries must be finite",
            ));
        }
        if !self.timing.camera_fps.is_finite() || !(1.0..=200.0).contains(&self.timing.camera_fps) {
            errors.push(ConfigError::at(
                "timing.camera_fps",
                "must be finite and within [1.0, 200.0] Hz",
            ));
        }
        if !self.timing.delay_s.is_finite() || self.timing.delay_s < 0.0 {
            errors.push(ConfigError::at("timing.delay_s", "must be finite and >= 0"));
        }
        if !self.timing.jitter_s.is_finite() || self.timing.jitter_s < 0.0 {
            errors.push(ConfigError::at(
                "timing.jitter_s",
                "must be finite and >= 0",
            ));
        }
        let pose_reach = self.pose_reach();
        let laws = set_point
            .map(|run| (&run.pbvs, &run.ibvs))
            .or(pose_reach.map(|run| (&run.pbvs, &run.ibvs)));
        for (path, max_dropout_s) in [
            (
                "task.contour.safety.max_dropout_s",
                planar.map(|p| p.contour.safety.max_dropout_s),
            ),
            (
                "task.laser.control.safety.max_dropout_s",
                self.seam().map(|s| s.laser.control.safety.max_dropout_s),
            ),
            (
                "task.pbvs.safety.max_dropout_s",
                laws.map(|(pbvs, _)| pbvs.safety.max_dropout_s),
            ),
            (
                "task.ibvs.safety.max_dropout_s",
                laws.map(|(_, ibvs)| ibvs.safety.max_dropout_s),
            ),
            (
                "task.hybrid.safety.max_dropout_s",
                pose_reach.map(|p| p.hybrid.safety.max_dropout_s),
            ),
            (
                "task.look_then_move.safety.max_dropout_s",
                pose_reach.map(|p| p.look_then_move.safety.max_dropout_s),
            ),
            (
                "task.follow.max_dropout_s",
                self.object_follow().map(|o| o.follow.max_dropout_s),
            ),
        ] {
            // Without a wait the robot stops before the first image, and with NaN it never stops.
            if max_dropout_s.is_some_and(|s| !s.is_finite() || s <= 0.0) {
                errors.push(ConfigError::at(path, "must be finite and > 0 s"));
            }
        }
        if !self.timing.pixel_noise_std_px.is_finite() || self.timing.pixel_noise_std_px < 0.0 {
            errors.push(ConfigError::at(
                "timing.pixel_noise_std_px",
                "must be finite and >= 0",
            ));
        }
        if !self.timing.random_dropout_prob.is_finite()
            || !(0.0..=1.0).contains(&self.timing.random_dropout_prob)
        {
            errors.push(ConfigError::at(
                "timing.random_dropout_prob",
                "must be within [0.0, 1.0]",
            ));
        }
        if !self.render.noise_std_dn.is_finite() || self.render.noise_std_dn < 0.0 {
            errors.push(ConfigError::at(
                "render.noise_std_dn",
                "must be finite and >= 0",
            ));
        }
        let sigma_mm = self.render.edge_sigma_mm;
        if !sigma_mm.is_finite() || sigma_mm < RenderConfig::MIN_EDGE_SIGMA_MM {
            errors.push(ConfigError::at(
                "render.edge_sigma_mm",
                format!(
                    "must be finite and >= {} mm",
                    RenderConfig::MIN_EDGE_SIGMA_MM
                ),
            ));
        }
        let photometric = &self.render.photometric;
        let exposure_ms = photometric.exposure_ms;
        if !exposure_ms.is_finite() || exposure_ms < PhotometricConfig::MIN_EXPOSURE_MS {
            errors.push(ConfigError::at(
                "render.photometric.exposure_ms",
                format!(
                    "must be finite and >= {} ms",
                    PhotometricConfig::MIN_EXPOSURE_MS
                ),
            ));
        }
        for (name, value, range, unit) in [
            (
                "render.photometric.wavelength_nm",
                photometric.wavelength_nm,
                PhotometricConfig::WAVELENGTH_NM,
                " nm",
            ),
            (
                "render.photometric.f_number",
                photometric.f_number,
                PhotometricConfig::F_NUMBER,
                "",
            ),
            (
                "render.photometric.focus_distance_m",
                photometric.focus_distance_m,
                PhotometricConfig::FOCUS_DISTANCE_M,
                " m",
            ),
        ] {
            if !range.contains(&value) {
                let (min, max) = range.into_inner();
                errors.push(ConfigError::at(
                    name,
                    format!("must be within [{min}, {max}]{unit}"),
                ));
            }
        }
        let power = [
            (
                "render.photometric.total_optical_power_w",
                photometric.total_optical_power_w,
                " W",
            ),
            (
                "render.photometric.ambient_w_m2",
                photometric.ambient_w_m2,
                " W/m²",
            ),
        ];
        let stages = self.timing.pipeline_latency.map(|p| {
            [
                ("timing.pipeline_latency.exposure_s", p.exposure_s, " s"),
                (
                    "timing.pipeline_latency.readout_transfer_s",
                    p.readout_transfer_s,
                    " s",
                ),
                (
                    "timing.pipeline_latency.inference_mean_s",
                    p.inference_mean_s,
                    " s",
                ),
                (
                    "timing.pipeline_latency.inference_jitter_s",
                    p.inference_jitter_s,
                    " s",
                ),
                ("timing.pipeline_latency.transport_s", p.transport_s, " s"),
            ]
        });
        for (name, value, unit) in power.into_iter().chain(stages.into_iter().flatten()) {
            if !value.is_finite() || value < 0.0 {
                errors.push(ConfigError::at(
                    name,
                    format!("must be finite and >= 0{unit}"),
                ));
            }
        }
        for (i, spot) in self.render.glare_spots.iter().enumerate() {
            let min_mm = GlareSpot::MIN_RADIUS_MM;
            if !spot.radius_mm.is_finite() || spot.radius_mm < min_mm {
                errors.push(ConfigError::new(
                    format!("render.glare_spots.{i}.radius_mm"),
                    format!("render.glare_spots[{i}].radius_mm must be finite and >= {min_mm} mm"),
                ));
            }
        }
        if let Some((start_s, end_s)) = self.render_occlusion_window
            && (!start_s.is_finite() || !end_s.is_finite() || start_s < 0.0 || end_s <= start_s)
        {
            errors.push(ConfigError::at(
                "render_occlusion_window",
                "must satisfy 0 <= start_s < end_s",
            ));
        }
        for (i, (start_s, end_s)) in self.timing.dropout_windows.iter().enumerate() {
            if !start_s.is_finite() || !end_s.is_finite() || *start_s < 0.0 || *end_s <= *start_s {
                errors.push(ConfigError::new(
                    format!("timing.dropout_windows.{i}"),
                    format!("timing.dropout_windows[{i}] must satisfy 0 <= start_s < end_s"),
                ));
            }
        }
        if !self.actuator.velocity_scale.is_finite()
            || !(0.01..=2.0).contains(&self.actuator.velocity_scale)
        {
            errors.push(ConfigError::at(
                "actuator.velocity_scale",
                "must be within [0.01, 2.0]",
            ));
        }
        if !self.actuator.accel_scale.is_finite()
            || !(0.01..=2.0).contains(&self.actuator.accel_scale)
        {
            errors.push(ConfigError::at(
                "actuator.accel_scale",
                "must be within [0.01, 2.0]",
            ));
        }
        if let Some(run) = planar {
            check_planar(run, &mut errors);
        }
        if set_point.is_some_and(|run| !(0.10..=1.0).contains(&run.height_m)) {
            errors.push(ConfigError::at(
                "task.height_m",
                "must be within [0.10, 1.0] m",
            ));
        }
        let (elevation_mm, tilt_deg) = self.part_plane();
        if !(-150.0..=150.0).contains(&elevation_mm) {
            errors.push(ConfigError::at(
                "task.part_elevation_mm",
                "must be finite and within [-150, 150] mm",
            ));
        }
        if !tilt_deg.iter().all(|v| v.abs() <= 35.0) {
            errors.push(ConfigError::at(
                "task.part_tilt_deg",
                "angles must be finite and within [-35, 35] deg",
            ));
        }
        errors.extend(ignored_settings);
        let m = &self.calibration_mismatch;
        if ![m.eih_dx_mm, m.eih_dy_mm, m.eih_dz_mm, m.eih_dyaw_deg]
            .iter()
            .chain(&m.eih_dtilt_deg)
            .chain(&m.ext_d_mm)
            .chain(&m.ext_drot_deg)
            .all(|v| v.is_finite())
        {
            errors.push(ConfigError::at(
                "calibration_mismatch",
                "entries must be finite",
            ));
        }
        if let Some(pr) = self.pose_reach() {
            let b = &pr.start_box;
            if ![b.xy_mm, b.z_mm[0], b.z_mm[1], b.yaw_deg, b.tilt_deg]
                .iter()
                .all(|v| v.is_finite())
            {
                errors.push(ConfigError::at("task.start_box", "entries must be finite"));
            } else if b.z_mm[0] > b.z_mm[1] {
                errors.push(ConfigError::at("task.start_box.z_mm", "must be [min, max]"));
            }
        }
        if let Some(of) = self.object_follow() {
            if self.render.shading == vg_sim::Shading::Flat {
                errors.push(ConfigError::new(
                    "render.shading",
                    "a part_following run renders with lit or photometric shading, not flat",
                ));
            }
            match self.object_motion {
                vg_sim::ObjectMotion::Rigid6Dof(m) => {
                    if let Err(e) = m.validate(&of.platform) {
                        errors.push(match e {
                            MotionValidationError::Motion { field, rule } => {
                                ConfigError::at(format!("object_motion.{field}"), rule)
                            }
                            MotionValidationError::Platform { field, rule } => {
                                ConfigError::at(format!("task.platform.{field}"), rule)
                            }
                            MotionValidationError::PlatformPenetration { .. } => {
                                ConfigError::new("object_motion", format!("object_motion: {e}"))
                            }
                        });
                    }
                }
                _ => errors.push(ConfigError::new(
                    "object_motion",
                    "a part_following run needs a rigid6_dof object_motion",
                )),
            }
            if !of.eih_scale.is_finite() || !(0.5..=4.0).contains(&of.eih_scale) {
                errors.push(ConfigError::at("task.eih_scale", "must be within [0.5, 4]"));
            }
            errors.extend(search_errors(of));
            let g = &of.goal;
            if !(0.15..=0.6).contains(&g.standoff_m)
                || !(30.0..=90.0).contains(&g.elevation_deg)
                || !g.azimuth_deg.is_finite()
            {
                errors.push(ConfigError::new(
                    "task.goal",
                    "task.goal: standoff_m within [0.15, 0.6], elevation_deg within \
                     [30, 90]",
                ));
            }
            if let Some(st) = of.station {
                if ![st.x_m, st.y_m, st.yaw_rad].iter().all(|v| v.is_finite())
                    || st.x_m.abs() > 0.5
                    || st.y_m.abs() > 0.5
                {
                    errors.push(ConfigError::at(
                        "task.station",
                        "must be finite and on the table",
                    ));
                }
                if of.scene.is_some() || of.static_camera.is_some() {
                    errors.push(ConfigError::at(
                        "task.station",
                        "applies to a single part under the wrist camera; scene and \
                         static_camera have their own",
                    ));
                }
            }
            if let Some(o) = of.occluder
                && !(o.start_s.is_finite() && o.end_s.is_finite() && o.start_s <= o.end_s)
            {
                errors.push(ConfigError::new(
                    "task.occluder",
                    "task.occluder: start_s <= end_s",
                ));
            }
            if let Some(sc) = &of.static_camera {
                errors.extend(sc.validation_errors());
                for (name, error, most, unit) in [
                    ("ext_d_mm", m.ext_d_mm, 50.0, "mm"),
                    ("ext_drot_deg", m.ext_drot_deg, 5.0, "deg"),
                ] {
                    if error.iter().any(|v| v.abs() > most) {
                        let rule = format!("must be within ±{most} {unit} with task.static_camera");
                        errors.push(ConfigError::at(
                            format!("calibration_mismatch.{name}"),
                            rule,
                        ));
                    }
                }
                if of.scene.is_some() {
                    errors.push(ConfigError::new(
                        "",
                        "task.static_camera and task.scene are exclusive",
                    ));
                }
                if of.occluder.is_some() {
                    errors.push(ConfigError::new(
                        "task.occluder",
                        "task.static_camera has no pixel occluder (the robot occludes)",
                    ));
                }
            }
        }
        if let Some(surf) = self.seam().and_then(|seam| seam.surface_3d.as_ref()) {
            if !surf.yaw_deg().is_finite() || surf.yaw_deg().abs() > 180.0 {
                errors.push(ConfigError::at(
                    "task.surface_3d.yaw_deg",
                    "must be within [-180, 180]",
                ));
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
                        errors.push(ConfigError::at(
                            "task.surface_3d.origin_world_m",
                            "must be finite",
                        ));
                    }
                    if !tilt_x_deg.is_finite() || tilt_x_deg.abs() > 45.0 {
                        errors.push(ConfigError::at(
                            "task.surface_3d.tilt_x_deg",
                            "must be within [-45, 45]",
                        ));
                    }
                    if !tilt_y_deg.is_finite() || tilt_y_deg.abs() > 45.0 {
                        errors.push(ConfigError::at(
                            "task.surface_3d.tilt_y_deg",
                            "must be within [-45, 45]",
                        ));
                    }
                    if !seam_half_length_m.is_finite() || *seam_half_length_m <= 0.01 {
                        errors.push(ConfigError::at(
                            "task.surface_3d.seam_half_length_m",
                            "must be > 0.01 m",
                        ));
                    }
                    if !groove_depth_m.is_finite() || !(0.0..=0.03).contains(groove_depth_m) {
                        errors.push(ConfigError::at(
                            "task.surface_3d.groove_depth_m",
                            "must be in [0, 0.03] m",
                        ));
                    }
                    if !groove_half_width_m.is_finite()
                        || !(0.0005..=0.05).contains(groove_half_width_m)
                    {
                        errors.push(ConfigError::at(
                            "task.surface_3d.groove_half_width_m",
                            "must be in [0.0005, 0.05] m",
                        ));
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
                        errors.push(ConfigError::at(
                            "task.surface_3d.origin_world_m",
                            "must be finite",
                        ));
                    }
                    if !radius_m.is_finite() || !(0.05..=5.0).contains(radius_m) {
                        errors.push(ConfigError::at(
                            "task.surface_3d.radius_m",
                            "must be in [0.05, 5.0] m",
                        ));
                    }
                    if !roll_deg.is_finite() || roll_deg.abs() > 45.0 {
                        errors.push(ConfigError::at(
                            "task.surface_3d.roll_deg",
                            "must be within [-45, 45]",
                        ));
                    }
                    if !seam_half_length_m.is_finite() || *seam_half_length_m <= 0.01 {
                        errors.push(ConfigError::at(
                            "task.surface_3d.seam_half_length_m",
                            "must be > 0.01 m",
                        ));
                    }
                    if !groove_depth_m.is_finite() || !(0.0..=0.03).contains(groove_depth_m) {
                        errors.push(ConfigError::at(
                            "task.surface_3d.groove_depth_m",
                            "must be in [0, 0.03] m",
                        ));
                    }
                    if !groove_half_width_m.is_finite()
                        || !(0.0005..=0.05).contains(groove_half_width_m)
                    {
                        errors.push(ConfigError::at(
                            "task.surface_3d.groove_half_width_m",
                            "must be in [0.0005, 0.05] m",
                        ));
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
                        errors.push(ConfigError::at(
                            "task.surface_3d.origin_world_m",
                            "must be finite",
                        ));
                    }
                    if !tilt_x_deg.is_finite() || tilt_x_deg.abs() > 45.0 {
                        errors.push(ConfigError::at(
                            "task.surface_3d.tilt_x_deg",
                            "must be within [-45, 45]",
                        ));
                    }
                    if !tilt_y_deg.is_finite() || tilt_y_deg.abs() > 45.0 {
                        errors.push(ConfigError::at(
                            "task.surface_3d.tilt_y_deg",
                            "must be within [-45, 45]",
                        ));
                    }
                    if !seam_half_length_m.is_finite() || *seam_half_length_m <= 0.01 {
                        errors.push(ConfigError::at(
                            "task.surface_3d.seam_half_length_m",
                            "must be > 0.01 m",
                        ));
                    }
                    if !step_height_m.is_finite() || !(0.001..=0.025).contains(step_height_m) {
                        errors.push(ConfigError::at(
                            "task.surface_3d.step_height_m",
                            "must be in [0.001, 0.025] m",
                        ));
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
                        errors.push(ConfigError::at(
                            "task.surface_3d.origin_world_m",
                            "must be finite",
                        ));
                    }
                    if !tilt_x_deg.is_finite() || tilt_x_deg.abs() > 45.0 {
                        errors.push(ConfigError::at(
                            "task.surface_3d.tilt_x_deg",
                            "must be within [-45, 45]",
                        ));
                    }
                    if !tilt_y_deg.is_finite() || tilt_y_deg.abs() > 45.0 {
                        errors.push(ConfigError::at(
                            "task.surface_3d.tilt_y_deg",
                            "must be within [-45, 45]",
                        ));
                    }
                    if !seam_half_length_m.is_finite() || *seam_half_length_m <= 0.01 {
                        errors.push(ConfigError::at(
                            "task.surface_3d.seam_half_length_m",
                            "must be > 0.01 m",
                        ));
                    }
                    if !dihedral_deg.is_finite() || !Surface3D::DIHEDRAL_DEG.contains(dihedral_deg)
                    {
                        errors.push(ConfigError::at(
                            "task.surface_3d.dihedral_deg",
                            "must be in [85, 150] deg",
                        ));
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
                        errors.push(ConfigError::at(
                            "task.surface_3d.origin_world_m",
                            "must be finite",
                        ));
                    }
                    if !tilt_x_deg.is_finite() || tilt_x_deg.abs() > 45.0 {
                        errors.push(ConfigError::at(
                            "task.surface_3d.tilt_x_deg",
                            "must be within [-45, 45]",
                        ));
                    }
                    if !tilt_y_deg.is_finite() || tilt_y_deg.abs() > 45.0 {
                        errors.push(ConfigError::at(
                            "task.surface_3d.tilt_y_deg",
                            "must be within [-45, 45]",
                        ));
                    }
                    if !seam_half_length_m.is_finite() || *seam_half_length_m <= 0.01 {
                        errors.push(ConfigError::at(
                            "task.surface_3d.seam_half_length_m",
                            "must be > 0.01 m",
                        ));
                    }
                    if !lateral_amp_m.is_finite() || lateral_amp_m.abs() > 0.04 {
                        errors.push(ConfigError::at(
                            "task.surface_3d.lateral_amp_m",
                            "must be in [-0.04, 0.04] m",
                        ));
                    }
                    if !lateral_wavelength_m.is_finite() || *lateral_wavelength_m < 0.03 {
                        errors.push(ConfigError::at(
                            "task.surface_3d.lateral_wavelength_m",
                            "must be >= 0.03 m",
                        ));
                    }
                    if !groove_depth_min_m.is_finite() || *groove_depth_min_m < 0.0005 {
                        errors.push(ConfigError::at(
                            "task.surface_3d.groove_depth_min_m",
                            "must be >= 0.0005 m",
                        ));
                    }
                    if !groove_depth_max_m.is_finite() || groove_depth_max_m < groove_depth_min_m {
                        errors.push(ConfigError::new(
                            "task.surface_3d",
                            "task.surface_3d.groove_depth_max_m must be >= groove_depth_min_m",
                        ));
                    }
                    if !groove_half_width_min_m.is_finite() || *groove_half_width_min_m < 0.001 {
                        errors.push(ConfigError::at(
                            "task.surface_3d.groove_half_width_min_m",
                            "must be >= 0.001 m",
                        ));
                    }
                    if !groove_half_width_max_m.is_finite()
                        || groove_half_width_max_m < groove_half_width_min_m
                    {
                        errors.push(ConfigError::new(
                            "task.surface_3d",
                            "task.surface_3d.groove_half_width_max_m must be >= groove_half_width_min_m",
                        ));
                    }
                }
            }
        }
        let laser = self.seam().map(|seam| &seam.laser);
        let lookahead = laser.and_then(|laser| laser.control.tool_lookahead_m);
        if lookahead.is_some_and(|m| !(0.0..=0.08).contains(&m)) {
            errors.push(ConfigError::at(
                "task.laser.control.tool_lookahead_m",
                "must be in [0.0, 0.08] m",
            ));
        }
        let control = laser.map(|laser| &laser.control);
        if control.is_some_and(|c| c.adaptive_speed_enabled && c.min_speed_m_s > c.max_speed_m_s) {
            errors.push(ConfigError::at(
                "task.laser.control.max_speed_m_s",
                "must be >= min_speed_m_s with adaptive_speed_enabled",
            ));
        }
        let ghost = laser.map(|laser| laser.hazards.ghost_reflection_strength);
        if ghost.is_some_and(|strength| !(0.0..=1.0).contains(&strength)) {
            errors.push(ConfigError::at(
                "task.laser.hazards.ghost_reflection_strength",
                "must be in [0.0, 1.0]",
            ));
        }
        errors.extend(gate_errors(&self.gate));
        let follow = self.object_follow().map(|of| of.gates);
        for (name, val, max) in [
            (
                "task.gates.max_lost_frame_frac",
                follow.and_then(|g| g.max_lost_frame_frac),
                1.0,
            ),
            (
                "task.gates.min_coverage_95_pct",
                follow.and_then(|g| g.min_coverage_95_pct),
                100.0,
            ),
        ] {
            if val.is_some_and(|v| !(0.0..=max).contains(&v)) {
                errors.push(ConfigError::at(name, format!("must be within [0, {max}]")));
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
pub(crate) fn gate_errors(gate: &AcceptanceGate) -> Vec<ConfigError> {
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
            errors.push(ConfigError::at(
                format!("gate.{name}"),
                "must be finite and > 0",
            ));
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
            errors.push(ConfigError::at(
                format!("gate.{name}"),
                format!("must be within [0, {max}]"),
            ));
        }
    }
    errors
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenarios::ScenarioId;
    use crate::sim_loop::step_count;

    /// The robot stops after this time on hold. With 0 s it stops while it waits for the first image,
    /// and with a value that is not a number it never does.
    #[test]
    fn the_time_to_a_stop_is_positive() {
        type Limit = fn(&mut ScenarioConfig) -> &mut f64;
        let limits: [(&str, ScenarioId, Limit); 8] = [
            (
                "task.contour.safety.max_dropout_s",
                ScenarioId::E4EyeInHandContourFollow,
                |c| &mut c.planar_mut().unwrap().contour.safety.max_dropout_s,
            ),
            (
                "task.pbvs.safety.max_dropout_s",
                ScenarioId::E0PbvsConverge,
                |c| &mut c.set_point_mut().unwrap().pbvs.safety.max_dropout_s,
            ),
            (
                "task.ibvs.safety.max_dropout_s",
                ScenarioId::E0PbvsConverge,
                |c| &mut c.set_point_mut().unwrap().ibvs.safety.max_dropout_s,
            ),
            (
                "task.pbvs.safety.max_dropout_s",
                ScenarioId::G1PoseReachNominal,
                |c| &mut c.pose_reach_mut().unwrap().pbvs.safety.max_dropout_s,
            ),
            (
                "task.ibvs.safety.max_dropout_s",
                ScenarioId::G1PoseReachNominal,
                |c| &mut c.pose_reach_mut().unwrap().ibvs.safety.max_dropout_s,
            ),
            (
                "task.hybrid.safety.max_dropout_s",
                ScenarioId::G1PoseReachNominal,
                |c| &mut c.pose_reach_mut().unwrap().hybrid.safety.max_dropout_s,
            ),
            (
                "task.look_then_move.safety.max_dropout_s",
                ScenarioId::G1PoseReachNominal,
                |c| {
                    &mut c
                        .pose_reach_mut()
                        .unwrap()
                        .look_then_move
                        .safety
                        .max_dropout_s
                },
            ),
            (
                "task.follow.max_dropout_s",
                ScenarioId::G7HousingTurntable,
                |c| &mut c.object_follow_mut().unwrap().follow.max_dropout_s,
            ),
        ];
        for (field, id, limit) in limits {
            for (value_s, valid) in [(0.01, true), (0.0, false), (-0.5, false), (f64::NAN, false)] {
                let mut cfg = ScenarioConfig::preset(id);
                *limit(&mut cfg) = value_s;
                let errors = cfg.validate().err().unwrap_or_default();
                let named = errors
                    .iter()
                    .any(|e| e.path == field && e.text.contains(field));
                assert_eq!(named, !valid, "{field} = {value_s}: {errors:?}");
            }
        }
    }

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
