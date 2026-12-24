//! How far a tool truly got along the true contour of a part.

use nalgebra::Isometry3;
use vg_sim::{ObjectMotion, ShapeOutline};

use crate::sim_loop::StepCtx;

/// Furthest the closest contour point may move in one step (mm). A tool moves less than 1 mm per
/// step; the limit keeps the closest point from jumping across the part.
const MAX_STEP_MM: f64 = 10.0;

/// The part of the last step. A part that jumps under the tool brings it to another place of the
/// path, and the tool did not go there: the jump is no progress, see [`followed`].
#[derive(Clone, Debug, Default)]
pub(crate) struct PartJump {
    last: Option<(f64, Isometry3<f64>)>,
}

impl PartJump {
    /// If the part jumped since the last step: the transform that takes a point from the frame of
    /// the part now to the frame it had before.
    pub(crate) fn since_last_step(
        &mut self,
        motion: &ObjectMotion,
        s: &StepCtx,
    ) -> Option<Isometry3<f64>> {
        let (before_s, before) = self.last.replace((s.t_sim, s.true_world_se3_object))?;
        motion
            .jumps_between(before_s, s.t_sim)
            .then(|| before.inverse() * s.true_world_se3_object)
    }
}

/// How much of the path from `path[0]` to `path[1]` the tool followed on `stretches`, given as
/// `[from, to]` along the path. A stretch counts once, what a jump skipped does not count, and
/// neither does what lies outside the path. `length` measures a piece of the path.
pub(crate) fn followed(
    stretches: impl IntoIterator<Item = [f64; 2]>,
    path: [f64; 2],
    length: impl Fn(f64, f64) -> f64,
) -> f64 {
    let mut stretches: Vec<[f64; 2]> = stretches.into_iter().collect();
    stretches.sort_by(|a, b| a[0].total_cmp(&b[0]));
    let (mut end, mut total) = (path[0], 0.0);
    for [from, to] in stretches {
        let (from, to) = (from.max(end), to.min(path[1]));
        if from < to {
            total += length(from, to);
            end = to;
        }
    }
    total
}

/// Net travel of a tool along a closed contour, measured from where it started. It is counted
/// step by step, so passing the start point of the loop neither resets nor completes it.
#[derive(Clone, Debug)]
pub(crate) struct ContourTravel {
    /// Loop vertices (mm), without repeating the first.
    points: Vec<[f64; 2]>,
    /// Arc length at each vertex, and the loop length last (mm).
    arc_mm: Vec<f64>,
    /// Arc length of the closest contour point (mm).
    at_mm: f64,
    /// `1` when the path runs in the vertex order, `-1` against it.
    direction: f64,
    /// Place on the path, from where the tool started (mm).
    place_mm: f64,
    /// The stretches before each jump of the part, and where the present one starts (mm).
    before_jumps: Vec<[f64; 2]>,
    since_mm: f64,
}

impl ContourTravel {
    /// Travel along the loop of `outline` closest to `start_mm`, positive in `path_direction`.
    pub(crate) fn new(outline: ShapeOutline, start_mm: [f64; 2], path_direction: [f64; 2]) -> Self {
        let mut best: Option<(f64, Self)> = None;
        for points in std::iter::once(outline.outer).chain(outline.holes) {
            let mut arc_mm = vec![0.0];
            for i in 0..points.len() {
                let [a, b] = [points[i], points[(i + 1) % points.len()]];
                arc_mm.push(arc_mm[i] + (b[0] - a[0]).hypot(b[1] - a[1]));
            }
            let mut travel = Self {
                points,
                arc_mm,
                at_mm: 0.0,
                direction: 1.0,
                place_mm: 0.0,
                before_jumps: Vec::new(),
                since_mm: 0.0,
            };
            let Some((distance, at_mm, tangent)) = travel.closest(start_mm, f64::INFINITY) else {
                continue;
            };
            travel.at_mm = at_mm;
            if tangent[0] * path_direction[0] + tangent[1] * path_direction[1] < 0.0 {
                travel.direction = -1.0;
            }
            if best.as_ref().is_none_or(|(d, _)| distance < *d) {
                best = Some((distance, travel));
            }
        }
        best.expect("a part has an outline").1
    }

    /// Length of the whole loop (mm).
    pub(crate) fn loop_length_mm(&self) -> f64 {
        *self.arc_mm.last().expect("never empty")
    }

    /// Net travel on a path of `path_len_mm` after the tool moved to `p_mm`; negative behind the
    /// start (mm).
    pub(crate) fn advance_to(&mut self, path_len_mm: f64, p_mm: [f64; 2]) -> f64 {
        self.move_to(p_mm, MAX_STEP_MM);
        if self.before_jumps.is_empty() {
            return self.place_mm;
        }
        self.since_mm = self.since_mm.min(self.place_mm);
        let now = [self.since_mm, self.place_mm];
        let stretches = self.before_jumps.iter().copied().chain([now]);
        followed(stretches, [0.0, path_len_mm], |from, to| to - from)
    }

    fn move_to(&mut self, p_mm: [f64; 2], reach_mm: f64) {
        if let Some((_, at_mm, _)) = self.closest(p_mm, reach_mm) {
            self.place_mm += self.direction * self.arc_from_here(at_mm);
            self.at_mm = at_mm;
        }
    }

    /// The part jumped, which moved the tool from `before_mm` to `now_mm` in the frame of the part.
    /// A new stretch starts at the contour point that is closest now.
    pub(crate) fn part_jumped(&mut self, before_mm: [f64; 2], now_mm: [f64; 2]) {
        self.move_to(before_mm, MAX_STEP_MM);
        self.before_jumps.push([self.since_mm, self.place_mm]);
        let jump_mm = (now_mm[0] - before_mm[0]).hypot(now_mm[1] - before_mm[1]);
        self.move_to(now_mm, jump_mm + MAX_STEP_MM);
        self.since_mm = self.place_mm;
    }

    /// Signed arc length from the current point to `at_mm`, the short way round.
    fn arc_from_here(&self, at_mm: f64) -> f64 {
        let length = self.loop_length_mm();
        let d = (at_mm - self.at_mm).rem_euclid(length);
        if d > 0.5 * length { d - length } else { d }
    }

    /// Distance, arc length and unit tangent of the contour point closest to `p` within
    /// `reach_mm` of the current point.
    fn closest(&self, p: [f64; 2], reach_mm: f64) -> Option<(f64, f64, [f64; 2])> {
        let mut best: Option<(f64, f64, [f64; 2])> = None;
        for i in 0..self.points.len() {
            let [a, b] = [self.points[i], self.points[(i + 1) % self.points.len()]];
            let length = self.arc_mm[i + 1] - self.arc_mm[i];
            if length <= 0.0 {
                continue;
            }
            let t = [(b[0] - a[0]) / length, (b[1] - a[1]) / length];
            let along = ((p[0] - a[0]) * t[0] + (p[1] - a[1]) * t[1]).clamp(0.0, length);
            let at_mm = self.arc_mm[i] + along;
            let distance = (p[0] - a[0] - along * t[0]).hypot(p[1] - a[1] - along * t[1]);
            if self.arc_from_here(at_mm).abs() <= reach_mm
                && best.is_none_or(|(d, _, _)| distance < d)
            {
                best = Some((distance, at_mm, t));
            }
        }
        best
    }
}

#[cfg(test)]
mod tests {
    use vg_sim::ObjectMotion;

    use super::*;
    use crate::{ScenarioConfig, ScenarioId, run_scenario};

    /// A 40 mm square, counter-clockwise from the origin, with a small square hole.
    fn square() -> ShapeOutline {
        ShapeOutline {
            outer: vec![[0.0, 0.0], [40.0, 0.0], [40.0, 40.0], [0.0, 40.0]],
            holes: vec![vec![[18.0, 18.0], [18.0, 22.0], [22.0, 22.0], [22.0, 18.0]]],
        }
    }

    /// Point at arc length `s` of the outer loop, 1 mm outside it.
    fn outside(s: f64) -> [f64; 2] {
        let s = s.rem_euclid(160.0);
        match (s / 40.0) as u32 {
            0 => [s, -1.0],
            1 => [41.0, s - 40.0],
            2 => [120.0 - s, 41.0],
            _ => [-1.0, 160.0 - s],
        }
    }

    #[test]
    fn a_tool_just_behind_the_start_has_no_progress() {
        // Start next to the first vertex, where the arc length wraps from 160 to 0.
        for (start, along) in [(0.2, [1.0, 0.0]), (159.8, [0.0, -1.0]), (60.0, [0.0, 1.0])] {
            let mut t = ContourTravel::new(square(), outside(start), along);
            assert_eq!(t.advance_to(160.0, outside(start)), 0.0);
            let behind = t.advance_to(160.0, outside(start - 2.0));
            assert!((behind + 2.0).abs() < 1.1, "start {start}: {behind}");
            assert!(behind < 0.0);
        }
    }

    #[test]
    fn a_whole_loop_counts_once_in_the_direction_of_the_path() {
        for (direction, sign) in [([1.0, 0.0], 1.0), ([-1.0, 0.0], -1.0)] {
            let mut t = ContourTravel::new(square(), outside(20.0), direction);
            let mut travelled = 0.0;
            for i in 0..=320 {
                travelled = t.advance_to(160.0, outside(20.0 + sign * 0.5 * f64::from(i)));
            }
            assert!((travelled - 160.0).abs() < 1e-9, "{travelled}");
        }
    }

    #[test]
    fn the_closest_point_never_jumps_across_the_part() {
        let mut t = ContourTravel::new(square(), [20.0, -1.0], [1.0, 0.0]);
        // The far side is closer, but it is 80 mm of contour away.
        assert!(t.advance_to(160.0, [20.0, 39.0]).abs() <= MAX_STEP_MM);
    }

    #[test]
    fn a_run_on_a_hole_is_measured_on_the_hole() {
        let t = ContourTravel::new(square(), [20.0, 17.5], [1.0, 0.0]);
        assert_eq!(t.loop_length_mm(), 16.0);
    }

    /// The part jumps along a side of 200 mm, on which the path has the 160 mm from 40 mm on.
    #[test]
    fn a_stretch_counts_once_and_a_skipped_one_does_not() {
        let side = 200.0;
        let outline = ShapeOutline {
            outer: vec![[0.0, 0.0], [side, 0.0], [side, side], [0.0, side]],
            holes: Vec::new(),
        };
        for (jumps, at_the_corner) in [
            // The tool never follows 60 mm of the path, and what comes after it does not count.
            (vec![(120.0, 60.0)], 100.0),
            (vec![(120.0, -60.0)], 160.0),
            // Back again, the tool follows what it had skipped, except for 10 or 40 mm.
            (vec![(120.0, 60.0), (190.0, -60.0)], 150.0),
            (vec![(120.0, 60.0), (190.0, -30.0)], 120.0),
        ] {
            // Along the first side and, on a path the other way round, against it.
            for direction in [1.0, -1.0] {
                let x = |way: f64| [0.5 * side + direction * (way - 0.5 * side), -1.0];
                let mut t = ContourTravel::new(outline.clone(), x(40.0), [direction, 0.0]);
                let mut way = 40.0;
                let mut travel = 0.0;
                for &(at, jump) in jumps.iter().chain(&[(side, 0.0)]) {
                    while way < at {
                        way += 1.0;
                        travel = t.advance_to(160.0, x(way));
                    }
                    t.part_jumped(x(way), x(way + jump));
                    way += jump;
                    assert!((t.advance_to(160.0, x(way)) - travel).abs() < 1e-9);
                }
                assert!((travel - at_the_corner).abs() < 1e-9, "{jumps:?}: {travel}");
                let past_the_end = t.advance_to(160.0, [x(side)[0] + direction, 8.0]);
                assert!((past_the_end - travel).abs() < 1e-9, "{past_the_end}");
            }
        }
    }

    /// The part jumps by 60 mm along and against the path. No runner may count that as a way of
    /// the tool, which moves less than 1 mm per step.
    #[test]
    fn a_jump_of_the_part_is_no_progress_in_any_runner() {
        for (id, at_s) in [
            (ScenarioId::E0LineFollowDisturbance, 2.0),
            (ScenarioId::E4EyeInHandContourFollow, 3.0),
            (ScenarioId::E5TiltedPlaneLaser, 3.0),
        ] {
            for (x, y) in [(60.0, 0.0), (-60.0, 0.0), (0.0, 60.0), (0.0, -60.0)] {
                let mut cfg = ScenarioConfig::preset(id);
                cfg.object_motion = ObjectMotion::StepShift {
                    at_s,
                    delta_x_mm: x,
                    delta_y_mm: y,
                    delta_yaw_deg: 0.0,
                };
                cfg.duration_s = at_s + 0.1;
                let steps = run_scenario(&cfg).unwrap().steps;
                let progress = |k: usize| steps[k].error.progress_frac.unwrap();
                for k in 1..steps.len() {
                    let gained = progress(k) - progress(k - 1);
                    assert!(gained.abs() < 0.01, "{id:?} {x} {y}, step {k}: {gained:.3}");
                }
            }
        }
    }

    /// The line jumps 60 mm ahead, and the tool has no time to reach its end. Or it jumps back, and
    /// the tool never follows 60 mm of it, but runs past its end.
    #[test]
    fn a_run_that_does_not_follow_its_whole_path_fails() {
        let mut cfg = ScenarioConfig::preset(ScenarioId::E0LineFollowDisturbance);
        let ObjectMotion::StepShift { at_s, .. } = cfg.object_motion else {
            panic!("{:?}", cfg.object_motion)
        };
        for delta_x_mm in [60.0, -60.0] {
            cfg.object_motion = ObjectMotion::StepShift {
                at_s,
                delta_x_mm,
                delta_y_mm: 0.0,
                delta_yaw_deg: 0.0,
            };
            let summary = run_scenario(&cfg).unwrap().summary;
            let progress = summary.final_progress_frac.unwrap();
            assert!((progress - 0.62).abs() < 0.02, "{delta_x_mm}: {progress}");
            assert!(!summary.success, "{delta_x_mm}: {progress}");
        }
    }
}
