//! How far a tool truly got along the true seam of a panel.

use vg_sim::Surface3D;

/// Travel of a tool along a seam, from the start of the path or from where the tool set out,
/// whichever is further along. So neither the approach to the start nor a lead at the outset
/// counts.
#[derive(Clone, Copy, Debug)]
pub(crate) struct SeamTravel {
    path_start_u: f64,
    origin_u: Option<f64>,
}

impl SeamTravel {
    /// Travel along a path that starts at seam parameter `path_start_u` and runs towards `+u`.
    pub(crate) const fn new(path_start_u: f64) -> Self {
        Self {
            path_start_u,
            origin_u: None,
        }
    }

    /// Seam length from the origin to the seam point closest to the tool (metres); negative
    /// behind the origin. The tool position is given in the frame `surface` is drawn in.
    pub(crate) fn advance_to(&mut self, surface: &Surface3D, tool_m: [f64; 3]) -> f64 {
        let u = surface.nearest_seam_parameter(tool_m);
        let origin_u = *self.origin_u.get_or_insert(u.max(self.path_start_u));
        surface.seam_length_m(origin_u, u)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cylinder() -> Surface3D {
        Surface3D::CylindricalFilletSeam {
            origin_world_m: [0.6, 0.0, 0.1],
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

    #[test]
    fn travel_is_counted_from_the_start_of_the_path_or_of_the_tool() {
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
            (0.005, -0.030, -0.035),
        ] {
            let mut t = SeamTravel::new(-0.055);
            t.advance_to(&s, above(&s, first));
            let got = t.advance_to(&s, above(&s, last));
            assert!((got - travel).abs() < 1e-5, "{first} to {last}: {got}");
        }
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
