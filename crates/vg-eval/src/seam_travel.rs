//! How far a tool truly got along the true seam of a panel.

use vg_sim::Surface3D;

use crate::contour_travel::followed;

/// Travel of a tool along a seam from the lowest position it has been at, but not from before the
/// start of the path. So neither the approach to the start nor a lead at the outset counts, and a
/// tool that goes back first is credited with what it then covers.
#[derive(Clone, Debug)]
pub(crate) struct SeamTravel {
    /// The seam parameters at which the path starts and ends.
    path_u: [f64; 2],
    lowest_u: f64,
    /// The stretches before each jump of the panel, as seam parameters.
    before_jumps: Vec<[f64; 2]>,
}

impl SeamTravel {
    /// Travel along a path of `path_len_m` that starts at seam parameter `path_start_u` and runs
    /// towards `+u`.
    pub(crate) const fn new(path_start_u: f64, path_len_m: f64) -> Self {
        Self {
            path_u: [path_start_u, path_start_u + path_len_m],
            lowest_u: f64::INFINITY,
            before_jumps: Vec::new(),
        }
    }

    /// Seam length from the lowest position to the seam point closest to the tool (metres);
    /// negative before the start of the path. The tool position is given in the frame `surface`
    /// is drawn in, so travel is relative to the panel: a panel that drifts under a tool that
    /// stands still makes travel. A jump makes none, see [`Self::panel_jumped`].
    pub(crate) fn advance_to(&mut self, surface: &Surface3D, tool_m: [f64; 3]) -> f64 {
        let u = surface.nearest_seam_parameter(tool_m);
        self.lowest_u = self.lowest_u.min(u).max(self.path_u[0]);
        if self.before_jumps.is_empty() {
            return surface.seam_length_m(self.lowest_u, u);
        }
        let stretches = self
            .before_jumps
            .iter()
            .copied()
            .chain([[self.lowest_u, u]]);
        followed(stretches, self.path_u, |from, to| {
            surface.seam_length_m(from, to)
        })
    }

    /// The panel jumped, which moved the tool from `before_m` to `now_m` in the frame of the panel.
    /// A new stretch starts there.
    pub(crate) fn panel_jumped(
        &mut self,
        surface: &Surface3D,
        before_m: [f64; 3],
        now_m: [f64; 3],
    ) {
        let before = surface.nearest_seam_parameter(before_m);
        let now = surface.nearest_seam_parameter(now_m);
        self.before_jumps.push([self.lowest_u, before]);
        self.lowest_u = now;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cylinder() -> Surface3D {
        Surface3D::CylindricalFilletSeam {
            origin_world_m: [0.6, 0.0, 0.1],
            yaw_deg: 0.0,
            radius_m: 0.15,
            roll_deg: 5.0,
            seam_half_length_m: 0.10,
            groove_depth_m: 0.0035,
            groove_half_width_m: 0.0055,
        }
    }

    /// 5 mm above the seam point at parameter `u`.
    fn above(surface: &Surface3D, u: f64) -> [f64; 3] {
        let f = surface.eval_seam(u);
        [0, 1, 2].map(|i| f.point_world_m[i] + 0.005 * f.normal_world[i])
    }

    /// Travel at the last of `positions` on a path that starts at -55 mm.
    fn travel_over(s: &Surface3D, positions: &[f64]) -> f64 {
        let mut t = SeamTravel::new(-0.055, 0.100);
        let travel = positions.iter().map(|&u| t.advance_to(s, above(s, u)));
        travel.last().unwrap()
    }

    #[test]
    fn travel_is_counted_from_the_lowest_position_on_the_path() {
        let s = cylinder();
        // (first tool position, last tool position, travel), all along the seam (m).
        for (first, last, travel) in [
            (-0.055, 0.045, 0.100),
            // The approach from behind the start is not travel along the path.
            (-0.080, 0.045, 0.100),
            (-0.080, -0.060, -0.005),
            // A tool that sets out ahead of the start has not covered what lies behind it.
            (0.005, 0.045, 0.040),
            // Moving backwards is no progress.
            (0.005, -0.030, 0.0),
        ] {
            let got = travel_over(&s, &[first, last]);
            assert!((got - travel).abs() < 1e-5, "{first} to {last}: {got}");
        }
        // A tool that sets out ahead and goes back first covers the seam from there.
        let got = travel_over(&s, &[0.010, -0.050, 0.045]);
        assert!((got - 0.095).abs() < 1e-5, "{got}");
        let got = travel_over(&s, &[0.010, -0.080, 0.045]);
        assert!((got - 0.100).abs() < 1e-5, "{got}");
    }

    /// The path is the 100 mm from -55 mm on. The panel jumps when the tool is at the first of two
    /// positions, which brings it to the second.
    #[test]
    fn a_stretch_counts_once_and_a_skipped_one_does_not() {
        let s = cylinder();
        for (first, jumps, travel) in [
            // The tool never follows 60 mm of the path, and what comes after it does not count.
            (-0.055, vec![(-0.015, 0.045)], 0.040),
            (-0.055, vec![(0.025, -0.035)], 0.100),
            (-0.055, vec![(-0.015, -0.075)], 0.100),
            // Back again, the tool follows what it had skipped, except for 10 mm.
            (-0.055, vec![(-0.035, 0.025), (0.035, -0.025)], 0.090),
            // During the approach the count starts where the tool lands.
            (-0.075, vec![(-0.065, -0.005)], 0.050),
        ] {
            let mut t = SeamTravel::new(-0.055, 0.100);
            t.advance_to(&s, above(&s, first));
            for &(before, now) in &jumps {
                let until = t.advance_to(&s, above(&s, before)).max(0.0);
                t.panel_jumped(&s, above(&s, before), above(&s, now));
                let got = t.advance_to(&s, above(&s, now));
                assert!((got - until).abs() < 1e-5, "{jumps:?}: {got}");
            }
            for end in [0.045, 0.095] {
                let got = t.advance_to(&s, above(&s, end));
                assert!((got - travel).abs() < 1e-5, "{jumps:?} at {end}: {got}");
            }
        }
    }

    #[test]
    fn travel_follows_the_bends_of_the_seam() {
        let s = cylinder();
        let mut t = SeamTravel::new(-0.09, 0.18);
        t.advance_to(&s, above(&s, -0.09));
        let along = t.advance_to(&s, above(&s, 0.09));
        // The chord of this arc is 2 R sin(0.18 / 2 R) = 169 mm.
        assert!((along - 0.18).abs() < 1e-5, "{along}");
    }
}
