//! Limits on the work of one search for a part: the counts that multiply its time. Without them,
//! one valid configuration could occupy a server practically without end.

use vg_core::{AssumedCalibration, m_to_mm};
use vg_perception::ObjectTrackerConfig;
use vg_sim::SimError;

use super::ScenarioConfig;
use super::validate::ConfigError;
use crate::object_follow::ObjectFollowSpec;
use crate::object_scene::survey_hint;
use crate::tip::refusal;

/// The most positions (places times turns) that one search may try. The largest search of a preset
/// has 97,200.
const MAX_SEARCH_POSITIONS: usize = 1_000_000;

const STEP: &str = "task.tracker.detect_step_m";

/// The settings of the searches in `run` that are out of their range.
pub(super) fn search_errors(run: &ObjectFollowSpec) -> Vec<ConfigError> {
    let t = &run.tracker;
    let mut errors = Vec::new();
    let mut check = |ok: bool, at: &str, rule: &str| {
        if !ok {
            errors.push(ConfigError::new(at, format!("{at} {rule}")));
        }
    };
    let counts = [
        ("detect_yaw_steps", t.detect_yaw_steps, 360),
        ("detect_refine_top", t.detect_refine_top, 100),
        ("passes", t.passes, 100),
        ("iterations", t.iterations, 100),
        ("max_samples", t.max_samples, 10_000),
    ];
    for (key, count, most) in counts {
        let at = format!("task.tracker.{key}");
        check(count <= most, &at, &format!("must be at most {most}"));
    }
    for (key, radius_px) in [
        ("search_radius_px", t.search_radius_px),
        ("refine_radius_px", t.refine_radius_px),
    ] {
        let at = format!("task.tracker.{key}");
        check(radius_px <= 1000.0, &at, "must be at most 1000 px");
    }
    if let Some(scene) = &run.scene {
        let at = "task.scene.search_refine_top";
        check(scene.search_refine_top <= 100, at, "must be at most 100");
    }
    let half_mm = run.detect_half_extent_mm;
    let at = "task.detect_half_extent_mm";
    check(half_mm <= 500.0, at, "must be at most 500 mm");
    let step = t.detect_step_m;
    check(step.is_finite() && step > 0.0, STEP, "must be > 0");
    if !errors.is_empty() {
        return errors;
    }
    // The step under the static camera depends on the cell.
    if run.static_camera.is_none() {
        let too_fine = too_fine_step(run, [half_mm * 1e-3; 2], |tracker| *tracker);
        errors.extend(too_fine.map(|text| ConfigError::new(STEP, text)));
    }
    errors
}

/// Refuses a search that has too many positions in this cell, or that the static camera does not
/// see. A survey searches what the wrist camera of the cell sees, and the step under a static camera
/// is scaled to its image, so a configuration alone does not tell.
pub(crate) fn check_search(
    cfg: &ScenarioConfig,
    assumed: &AssumedCalibration,
) -> Result<(), SimError> {
    let Some(run) = cfg.object_follow() else {
        return Ok(());
    };
    let too_fine = if let Some(camera) = &run.static_camera {
        let view = camera.view(assumed).map_err(|e| refusal(e.text))?;
        let half_m = [camera.search_half_extent_mm * 1e-3; 2];
        too_fine_step(run, half_m, |tracker| view.scaled(camera, tracker))
    } else if run.scene.is_some() {
        // Without an area there is no search either; the run says why.
        let hint = survey_hint(cfg, assumed).ok();
        hint.and_then(|hint| too_fine_step(run, hint.search_half_extent_m, |tracker| *tracker))
    } else {
        None
    };
    too_fine.map_or(Ok(()), |text| Err(refusal(text)))
}

/// Why the step is too small for a search over `half_m` around its centre, if it is. `scaled` gives
/// the tracker as the search uses it.
fn too_fine_step(
    run: &ObjectFollowSpec,
    half_m: [f64; 2],
    scaled: impl Fn(&ObjectTrackerConfig) -> ObjectTrackerConfig,
) -> Option<String> {
    let fits = |step_m: f64| {
        let tracker = ObjectTrackerConfig {
            detect_step_m: step_m,
            ..run.tracker
        };
        scaled(&tracker).search_positions(half_m) <= MAX_SEARCH_POSITIONS
    };
    if fits(run.tracker.detect_step_m) {
        return None;
    }
    let area = half_m.map(|half| (2.0 * m_to_mm(half)).round());
    let least = (1..=100_000)
        .map(|k| f64::from(k) / 1e5)
        .find(|step_m| fits(*step_m))
        .map_or_else(String::new, |least| format!(" must be at least {least}"));
    Some(format!(
        "{STEP}{least}: a search over {} × {} mm with {} detect_yaw_steps would try more than \
         {MAX_SEARCH_POSITIONS} positions",
        area[0], area[1], run.tracker.detect_yaw_steps
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenario_workcell;
    use crate::scenarios::{ScenarioId, list_scenarios};

    /// The refusal of `cfg` before it runs, for which no search is made.
    fn refused(cfg: &ScenarioConfig) -> Option<String> {
        if let Err(errors) = cfg.validate() {
            return Some(ConfigError::join(&errors));
        }
        let cell = scenario_workcell(cfg.own_cell().unwrap(), cfg);
        cell.err().map(|why| format!("{why:#}"))
    }

    fn with(id: ScenarioId, change: impl FnOnce(&mut ObjectFollowSpec)) -> ScenarioConfig {
        let mut cfg = ScenarioConfig::preset(id);
        change(cfg.object_follow_mut().unwrap());
        cfg
    }

    #[test]
    fn the_searches_of_the_presets_are_far_below_the_limit() {
        let mut largest = 0;
        for spec in list_scenarios() {
            let cfg = ScenarioConfig::preset(spec.id);
            let Some(run) = cfg.object_follow() else {
                continue;
            };
            let cell = scenario_workcell(cfg.own_cell().unwrap(), &cfg).unwrap();
            let assumed = cell.assumed_calibration();
            let (mut half_mm, mut tracker) = (run.detect_half_extent_mm, run.tracker);
            if let Some(camera) = &run.static_camera {
                half_mm = camera.search_half_extent_mm;
                tracker = camera.view(assumed).unwrap().scaled(camera, &tracker);
            }
            let mut areas = vec![[half_mm * 1e-3; 2]];
            if run.scene.is_some() {
                let hint = survey_hint(&cfg, assumed).unwrap();
                areas.push(hint.search_half_extent_m);
            }
            for area in areas {
                largest = largest.max(tracker.search_positions(area));
            }
        }
        assert_eq!(largest, 97_200);
    }

    #[test]
    fn the_smallest_step_that_a_refusal_names_is_the_smallest_that_runs() {
        for id in [
            ScenarioId::G7DomeConveyorWobble,
            ScenarioId::G7ClutterClassical,
            ScenarioId::G8StaticGuide,
        ] {
            for (yaw_steps, half_mm) in [(24, 200.0), (360, 60.0)] {
                let at = |step_m: f64| {
                    with(id, |run| {
                        run.tracker.detect_step_m = step_m;
                        run.tracker.detect_yaw_steps = yaw_steps;
                        run.detect_half_extent_mm = half_mm;
                        if let Some(camera) = &mut run.static_camera {
                            camera.search_half_extent_mm = half_mm;
                        }
                    })
                };
                // The error of the area under the wrist camera hides that of the survey.
                let mut least = 4e-6;
                assert!(refused(&at(least)).is_some(), "{id:?}");
                while let Some(why) = refused(&at(least)) {
                    let (_, rest) = why.split_once("must be at least ").expect(&why);
                    let named: f64 = rest.split(':').next().unwrap().parse().unwrap();
                    assert!(named > least, "{why}");
                    assert!(why.contains(STEP), "{why}");
                    least = named;
                }
                assert!(refused(&at(least - 1e-5)).is_some(), "{id:?}: {least}");
                if id == ScenarioId::G7DomeConveyorWobble && yaw_steps == 24 {
                    // 400 mm in 203 steps: 204 places on each side, 24 turns.
                    assert_eq!(least, 0.00197);
                }
            }
        }
    }

    #[test]
    fn every_count_of_a_search_has_a_limit() {
        type Set = fn(&mut ObjectFollowSpec, f64);
        let limits: [(&str, Set, f64, f64); 11] = [
            (
                "tracker.detect_yaw_steps",
                |r, x| r.tracker.detect_yaw_steps = x as usize,
                360.0,
                361.0,
            ),
            (
                "tracker.detect_refine_top",
                |r, x| r.tracker.detect_refine_top = x as usize,
                100.0,
                101.0,
            ),
            (
                "tracker.passes",
                |r, x| r.tracker.passes = x as usize,
                100.0,
                101.0,
            ),
            (
                "tracker.iterations",
                |r, x| r.tracker.iterations = x as usize,
                100.0,
                101.0,
            ),
            (
                "tracker.max_samples",
                |r, x| r.tracker.max_samples = x as usize,
                1e4,
                10_001.0,
            ),
            (
                "tracker.search_radius_px",
                |r, x| r.tracker.search_radius_px = x,
                1000.0,
                1000.1,
            ),
            (
                "tracker.refine_radius_px",
                |r, x| r.tracker.refine_radius_px = x,
                1000.0,
                f64::NAN,
            ),
            (
                "tracker.detect_step_m",
                |r, x| r.tracker.detect_step_m = x,
                0.5,
                0.0,
            ),
            (
                "tracker.detect_step_m",
                |r, x| r.tracker.detect_step_m = x,
                0.5,
                f64::NAN,
            ),
            (
                "scene.search_refine_top",
                |r, x| r.scene.as_mut().unwrap().search_refine_top = x as usize,
                100.0,
                101.0,
            ),
            (
                "detect_half_extent_mm",
                |r, x| r.detect_half_extent_mm = x,
                400.0,
                1e300,
            ),
        ];
        for (at, set, most, over) in limits {
            let errors = |value| {
                let cfg = with(ScenarioId::G7ClutterClassical, |run| {
                    run.tracker.detect_step_m = 0.02;
                    set(run, value);
                });
                let errors = cfg.validate().err().unwrap_or_default();
                errors.into_iter().map(|e| e.path).collect::<Vec<_>>()
            };
            assert!(errors(most).is_empty(), "{at} = {most}");
            assert_eq!(errors(over), [format!("task.{at}")], "{at} = {over}");
        }
    }
}
