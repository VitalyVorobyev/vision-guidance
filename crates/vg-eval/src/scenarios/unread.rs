//! Settings that a user has changed and that the run does not read.
//!
//! They are accepted, because older files have them and their runs must stay what they are. The
//! settings that change nothing for another reason are in `tests/settings_effect.rs`.

use serde::Serialize;
use serde_json::Value;
use vg_control::{GuidanceLawKind, SafetyConfig};
use vg_core::{FidelityTier, StereoRigMode};
use vg_sim::{RenderConfig, Shading, StereoCalibrationMismatch};

use super::config::{LaserSensorMode, PlanarContourSpec, ScenarioConfig};
use super::read::{chosen_in, named};
use crate::image_runner::overhead_uses_render;
use crate::pose_reach::PoseReachSpec;
use crate::runner::{RunnerKind, runner_kind};
use crate::workcell::overhead_uses_the_pair;

/// One sentence for each reason.
pub(super) fn unread_notes(cfg: &ScenarioConfig) -> Vec<String> {
    let mut notes = Vec::new();
    images(cfg, &mut notes);
    stereo(cfg, &mut notes);
    overhead(cfg, &mut notes);
    laws(cfg, &mut notes);
    fixed_camera(cfg, &mut notes);
    if cfg.gate.view_lost_from_start && cfg.gate.expect_stopped.is_none() {
        let setting = vec!["gate.view_lost_from_start".to_owned()];
        note(&mut notes, &setting, "it belongs to gate.expect_stopped");
    }
    notes
}

fn note(notes: &mut Vec<String>, settings: &[String], why: &str) {
    if !settings.is_empty() {
        let verb = if settings.len() == 1 { "has" } else { "have" };
        notes.push(format!("{} {verb} no effect: {why}.", named(settings)));
    }
}

/// The settings of `block` at the path `at` that have another value than in `usual`.
fn changed<T: Serialize>(at: &str, block: &T, usual: &T) -> Vec<String> {
    let [block, usual] = [block, usual].map(|b| serde_json::to_value(b).unwrap_or_default());
    // A setting that is not written has its usual value.
    let fields = block.as_object().into_iter().flatten();
    let changed = fields.filter(|(key, value)| usual.get(key).unwrap_or(&Value::Null) != *value);
    changed.map(|(key, _)| format!("{at}.{key}")).collect()
}

/// The look of the images.
fn images(cfg: &ScenarioConfig, notes: &mut Vec<String>) {
    let mut render = changed("render", &cfg.render, &RenderConfig::default());
    if cfg.fidelity() != FidelityTier::SyntheticImage {
        if cfg.render_occlusion_window.is_some() {
            render.push("render_occlusion_window".to_owned());
        }
        if let Some(run) = cfg.pose_reach() {
            let usual = PoseReachSpec::default().perception;
            render.extend(changed("task.perception", &run.perception, &usual));
        }
        note(notes, &render, "this run takes no images");
        return;
    }
    // Along a line, and with the other controllers, the wrist camera takes no image.
    if let Some(run) = cfg.planar()
        && (run.traces_a_line() || !run.is_closed_loop())
    {
        if !overhead_uses_render(run) {
            let window = cfg.render_occlusion_window;
            render.extend(window.map(|_| "render_occlusion_window".to_owned()));
            let why = "the wrist camera takes no image in this run, and external_prior_mode gives \
                       the overhead image a look of its own";
            note(notes, &render, why);
            return;
        }
        if cfg.render_occlusion_window.is_some() {
            let window = ["render_occlusion_window".to_owned()];
            note(
                notes,
                &window,
                "the wrist camera takes no image in this run",
            );
        }
    }
    let mut unread = |keys: &[&str], why: &str| {
        let is = |s: &String| {
            keys.iter()
                .any(|key| s.strip_prefix("render.") == Some(*key))
        };
        let (unread, read) = std::mem::take(&mut render).into_iter().partition(is);
        render = read;
        note(notes, &unread, why);
    };
    let kind = runner_kind(cfg);
    let photometric = cfg.render.shading == Shading::Photometric;
    if kind != RunnerKind::Laser && !photometric && !cfg.render.lit_lens_psf {
        unread(&["photometric"], "only photometric shading uses it");
    }
    match kind {
        RunnerKind::Laser => {
            // `ScenarioConfig::ignored_settings` refuses another shading.
            render.retain(|s| !["render.noise_std_dn", "render.shading"].contains(&s.as_str()));
            note(
                notes,
                &render,
                "a seam run takes only noise_std_dn from render",
            );
        }
        RunnerKind::ObjectFollow => unread(
            &[
                "fg_dn",
                "edge_sigma_mm",
                "grad_x_dn_per_m",
                "occlusion_rect_px",
                "fg_texture_amp_dn",
                "bg_texture_amp_dn",
                "texture_freq_per_mm",
                "glare_spots",
                "motion_blur_samples",
            ],
            "the images of a part_following run have no such setting",
        ),
        RunnerKind::Image | RunnerKind::PoseReach | RunnerKind::Analytical => {
            unread(&["lit_lens_psf"], "only a part_following run uses it");
            if photometric {
                unread(
                    &["bg_dn", "fg_dn", "grad_x_dn_per_m", "glare_spots"],
                    "photometric shading takes the light and the materials from render.photometric",
                );
            }
            if kind == RunnerKind::PoseReach {
                unread(
                    &["motion_blur_samples"],
                    "the images of a pose_reach run have no motion blur",
                );
            }
        }
    }
}

/// The stereo pairs and their errors.
fn stereo(cfg: &ScenarioConfig, notes: &mut Vec<String>) {
    let rig = cfg.stereo_rig;
    let (wrist, ceiling, why) = match runner_kind(cfg) {
        RunnerKind::ObjectFollow => (false, false, "a part_following run uses no stereo pair"),
        RunnerKind::Laser => (
            false,
            overhead_uses_the_pair(cfg),
            "a seam run uses only the overhead pair, and only when the overhead view guides the arm",
        ),
        _ if cfg.fidelity() != FidelityTier::SyntheticImage => {
            (false, false, "a run without images uses no stereo pair")
        }
        RunnerKind::Image | RunnerKind::PoseReach | RunnerKind::Analytical => (
            rig.has_wrist_stereo(),
            rig.has_ceiling_stereo(),
            "stereo_rig does not have this pair",
        ),
    };
    let usual = StereoCalibrationMismatch::default();
    let mut unread = changed("stereo_mismatch", &cfg.stereo_mismatch, &usual);
    unread.retain(|s| {
        let of_wrist = s.starts_with("stereo_mismatch.eih_");
        !(if of_wrist { wrist } else { ceiling })
    });
    if rig != StereoRigMode::Mono && !wrist && !ceiling {
        unread.insert(0, "stereo_rig".to_owned());
    }
    note(notes, &unread, why);
}

/// The error of the overhead camera.
fn overhead(cfg: &ScenarioConfig, notes: &mut Vec<String>) {
    let mismatch = &cfg.calibration_mismatch;
    let wrist_only = match runner_kind(cfg) {
        RunnerKind::Analytical | RunnerKind::PoseReach => true,
        RunnerKind::ObjectFollow => cfg
            .object_follow()
            .is_some_and(|f| f.static_camera.is_none()),
        RunnerKind::Laser => cfg.laser_sensor_mode() == Some(LaserSensorMode::WristOnly),
        RunnerKind::Image => false,
    };
    // The pair finds the path. A line and the global search still need the single camera.
    let pair = match runner_kind(cfg) {
        RunnerKind::Laser => overhead_uses_the_pair(cfg),
        RunnerKind::Image => {
            let single =
                |run: &PlanarContourSpec| run.traces_a_line() || run.global_reloc_fps > 0.0;
            cfg.stereo_rig.has_ceiling_stereo() && !cfg.planar().is_some_and(single)
        }
        RunnerKind::Analytical | RunnerKind::PoseReach | RunnerKind::ObjectFollow => false,
    };
    let unread = [
        ("ext_d_mm", mismatch.ext_d_mm),
        ("ext_drot_deg", mismatch.ext_drot_deg),
    ];
    let unread = unread
        .into_iter()
        .filter(|(_, v)| (wrist_only || pair) && *v != [0.0; 3]);
    let unread: Vec<_> = unread
        .map(|(key, _)| format!("calibration_mismatch.{key}"))
        .collect();
    let why = if pair {
        "the overhead pair of stereo_rig takes the place of the single camera"
    } else {
        "this run does not use the overhead camera"
    };
    note(notes, &unread, why);
}

/// The laws that do not guide the arm.
fn laws(cfg: &ScenarioConfig, notes: &mut Vec<String>) {
    use GuidanceLawKind as Law;
    let Some(law) = cfg.guidance_law() else {
        return;
    };
    let (mut blocks, mut depth) = (Vec::new(), Vec::new());
    let mut add = |of: Law, mut changed: Vec<String>| {
        if of == law {
            changed.retain(|s| s.ends_with(".assumed_depth_m"));
            depth.extend(changed);
        } else {
            blocks.extend(changed);
        }
    };
    let (pbvs, ibvs) = match (cfg.set_point(), cfg.pose_reach()) {
        (Some(run), _) => {
            let mut pbvs = run.pbvs;
            // The log takes the age limit of a picture from here for both laws.
            pbvs.safety.max_stale_s = SafetyConfig::default().max_stale_s;
            (pbvs, run.ibvs)
        }
        (_, Some(run)) => {
            let usual = PoseReachSpec::default();
            let at = "task.look_then_move";
            add(
                Law::LookThenMove,
                changed(at, &run.look_then_move, &usual.look_then_move),
            );
            add(
                Law::Hybrid25d,
                changed("task.hybrid", &run.hybrid, &usual.hybrid),
            );
            (run.pbvs, run.ibvs)
        }
        _ => return,
    };
    add(Law::Pbvs, chosen_in("pbvs", &pbvs));
    add(Law::Ibvs, chosen_in("ibvs", &ibvs));
    let word = serde_json::to_value(law).unwrap_or_default();
    let word = word.as_str().unwrap_or_default();
    note(notes, &blocks, &format!("{word} guides the arm"));
    note(notes, &depth, "a run takes the depth from its goal");
}

/// What belongs to the wrist camera in a run with a fixed one.
fn fixed_camera(cfg: &ScenarioConfig, notes: &mut Vec<String>) {
    let run = cfg.object_follow();
    let Some(run) = run.filter(|run| run.static_camera.is_some()) else {
        return;
    };
    let usual = crate::ObjectFollowSpec::default();
    let mut unread = changed("task.follow.fov", &run.follow.fov, &usual.follow.fov);
    // The presets switch it off, and it is on by default.
    unread.retain(|s| s != "task.follow.fov.enabled");
    if run.follow.fov.enabled {
        unread.push("task.follow.fov.enabled".to_owned());
    }
    if run.detect_half_extent_mm != usual.detect_half_extent_mm {
        unread.push("task.detect_half_extent_mm".to_owned());
    }
    if run.start_offset_mm_deg != usual.start_offset_mm_deg {
        unread.push("task.start_offset_mm_deg".to_owned());
    }
    note(
        notes,
        &unread,
        "a run with a fixed camera has no use for the settings of the wrist camera",
    );
}
