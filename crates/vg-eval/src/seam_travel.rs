//! How far a tool truly got along the true seam of a panel.

use vg_sim::Surface3D;

/// Travel of a tool along a seam from the lowest position it has been at, but not from before the
/// start of the path. So neither the approach to the start nor a lead at the outset counts, and a
/// tool that goes back first is credited with what it then covers.
#[derive(Clone, Copy, Debug)]
pub(crate) struct SeamTravel {
    path_start_u: f64,
    lowest_u: f64,
    /// How far jumps of the panel moved the tool along the seam.
    jumped_u: f64,
}

impl SeamTravel {
    /// Travel along a path that starts at seam parameter `path_start_u` and runs towards `+u`.
    pub(crate) const fn new(path_start_u: f64) -> Self {
        Self {
            path_start_u,
            lowest_u: f64::INFINITY,
            jumped_u: 0.0,
        }
    }

    /// Seam length from the lowest position to the seam point closest to the tool (metres);
    /// negative before the start of the path. The tool position is given in the frame `surface`
    /// is drawn in, so travel is relative to the panel: a panel that drifts under a tool that
    /// stands still makes travel. A jump makes none, see [`Self::panel_jumped`].
    pub(crate) fn advance_to(&mut self, surface: &Surface3D, tool_m: [f64; 3]) -> f64 {
        let u = surface.nearest_seam_parameter(tool_m) - self.jumped_u;
        self.lowest_u = self.lowest_u.min(u).max(self.path_start_u);
        surface.seam_length_m(self.lowest_u, u)
    }

    /// The panel jumped, which moved the tool from `before_m` to `now_m` in the frame of the panel.
    pub(crate) fn panel_jumped(
        &mut self,
        surface: &Surface3D,
        before_m: [f64; 3],
        now_m: [f64; 3],
    ) {
        self.jumped_u +=
            surface.nearest_seam_parameter(now_m) - surface.nearest_seam_parameter(before_m);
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
        let mut t = SeamTravel::new(-0.055);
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

    #[test]
    fn travel_follows_the_bends_of_the_seam() {
        let s = cylinder();
        let mut t = SeamTravel::new(-0.09);
        t.advance_to(&s, above(&s, -0.09));
        let along = t.advance_to(&s, above(&s, 0.09));
        // The chord of this arc is 2 R sin(0.18 / 2 R) = 169 mm.
        assert!((along - 0.18).abs() < 1e-5, "{along}");
    }
}
