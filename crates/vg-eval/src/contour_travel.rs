//! How far a tool truly got along the true contour of a part.

use nalgebra::Isometry3;
use vg_sim::{ObjectMotion, ShapeOutline};

use crate::sim_loop::StepCtx;

/// Furthest the closest contour point may move in one step (mm). A tool moves less than 1 mm per
/// step; the limit keeps the closest point from jumping across the part.
const MAX_STEP_MM: f64 = 10.0;

/// The part of the last step. A part that jumps under the tool brings it to another place of the
/// path, and the tool did not go there: the jump is no progress.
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
    travelled_mm: f64,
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
                travelled_mm: 0.0,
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

    /// Net travel after the tool moved to `p_mm`; negative behind the start (mm).
    pub(crate) fn advance_to(&mut self, p_mm: [f64; 2]) -> f64 {
        if let Some((_, at_mm, _)) = self.closest(p_mm, MAX_STEP_MM) {
            self.travelled_mm += self.direction * self.arc_from_here(at_mm);
            self.at_mm = at_mm;
        }
        self.travelled_mm
    }

    /// The part jumped, which moved the tool from `before_mm` to `now_mm` in the frame of the part.
    /// The travel stays and goes on from the contour point that is closest now.
    pub(crate) fn part_jumped(&mut self, before_mm: [f64; 2], now_mm: [f64; 2]) {
        let jump_mm = (now_mm[0] - before_mm[0]).hypot(now_mm[1] - before_mm[1]);
        if let Some((_, at_mm, _)) = self.closest(now_mm, jump_mm + MAX_STEP_MM) {
            self.at_mm = at_mm;
        }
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
            assert_eq!(t.advance_to(outside(start)), 0.0);
            let behind = t.advance_to(outside(start - 2.0));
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
                travelled = t.advance_to(outside(20.0 + sign * 0.5 * f64::from(i)));
            }
            assert!((travelled - 160.0).abs() < 1e-9, "{travelled}");
        }
    }

    #[test]
    fn the_closest_point_never_jumps_across_the_part() {
        let mut t = ContourTravel::new(square(), [20.0, -1.0], [1.0, 0.0]);
        // The far side is closer, but it is 80 mm of contour away.
        assert!(t.advance_to([20.0, 39.0]).abs() <= MAX_STEP_MM);
    }

    #[test]
    fn a_run_on_a_hole_is_measured_on_the_hole() {
        let t = ContourTravel::new(square(), [20.0, 17.5], [1.0, 0.0]);
        assert_eq!(t.loop_length_mm(), 16.0);
    }

    #[test]
    fn the_travel_goes_on_after_a_jump_of_the_part() {
        for jump in [25.0, -15.0] {
            let mut t = ContourTravel::new(square(), [16.0, -1.0], [1.0, 0.0]);
            assert_eq!(t.advance_to([17.0, -1.0]), 1.0);
            let now = [17.0 + jump, -1.0];
            t.part_jumped([17.0, -1.0], now);
            assert_eq!(t.advance_to(now), 1.0);
            // On the first edge again it counts as before.
            assert_eq!(
                t.advance_to([now[0].min(39.0) - 1.0, -1.0]),
                if jump > 0.0 { -1.0 } else { 0.0 }
            );
        }
    }

    /// The part jumps by 15 mm at 0.5 s. No runner may count that as a way of the tool, which
    /// moves less than 1 mm per step.
    #[test]
    fn a_jump_of_the_part_is_no_progress_in_any_runner() {
        for id in [
            ScenarioId::E0LineFollowDisturbance,
            ScenarioId::E4EyeInHandContourFollow,
            ScenarioId::E5TiltedPlaneLaser,
        ] {
            for sign in [1.0, -1.0] {
                let mut cfg = ScenarioConfig::preset(id);
                cfg.object_motion = ObjectMotion::StepShift {
                    at_s: 0.5,
                    delta_x_mm: sign * 15.0,
                    delta_y_mm: sign * 15.0,
                    delta_yaw_deg: 0.0,
                };
                cfg.duration_s = 0.6;
                let steps = run_scenario(&cfg).unwrap().steps;
                let progress = |k: usize| steps[k].error.progress_frac.unwrap();
                for k in 1..steps.len() {
                    let gained = progress(k) - progress(k - 1);
                    assert!(gained.abs() < 0.01, "{id:?} {sign}, step {k}: {gained:.3}");
                }
            }
        }
    }
}
