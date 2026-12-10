//! A model's tolerance at a pose and the tracker's covariance: the tolerance-widened
//! thresholds, the object-centred covariance floor and its inverse mapping.

use nalgebra::{Isometry3, Matrix6, Vector6};
use vg_core::ObjectModel;

/// A model's tolerance ([`ObjectModel::tolerance_m`]) at a pose: as an image distance at the
/// object's range (px), an object position (m) and an orientation over the model's radius
/// (rad). Every field is `None` for a model without a tolerance.
#[derive(Clone, Copy, Debug)]
pub(super) struct ModelTolerance {
    pub(super) px: Option<f64>,
    pub(super) pos_m: Option<f64>,
    pub(super) rot_rad: Option<f64>,
}

impl ModelTolerance {
    pub(super) fn of(model: &ObjectModel, focal_px: f64, cam_se3_obj: &Isometry3<f64>) -> Self {
        let Some(t) = model.tolerance_m else {
            return Self {
                px: None,
                pos_m: None,
                rot_rad: None,
            };
        };
        let range = cam_se3_obj.translation.vector.z.max(0.05);
        let radius = model
            .positions_obj_m
            .iter()
            .map(|p| p.norm())
            .fold(0.0_f64, f64::max)
            .max(0.01);
        Self {
            px: Some(focal_px * t / range),
            pos_m: Some(t),
            rot_rad: Some(t / radius),
        }
    }
}

/// `base` widened by a tolerance term in quadrature (`base` itself without one).
pub(super) fn widen(base: f64, term: Option<f64>) -> f64 {
    term.map_or(base, |t| base.hypot(t))
}

/// The tracker's covariance re-expressed about the object origin (G8, ADR 0018).
///
/// The tracker solves for a left perturbation about the *camera* origin
/// (`x_c ← Exp(δθ)·x_c + δp`, see `apply_left`), so the position block of
/// [`ObjectTrackOutcome::covariance`](super::ObjectTrackOutcome::covariance) is not the covariance of the object position: a rotation
/// about the camera centre moves the object by `δθ × t`, and the solver trades the two. The
/// [`vg_core::ObjectPoseObservation`] contract and the SE(3) filter use the object-origin
/// position error `δp' = δp + δθ × t = δp − [t]×·δθ`. This returns `A·Σ·Aᵀ` with
/// `A = [[I, −[t]×], [0, I]]`, `t` the object position in the camera frame; it is the inverse of
/// the mapping [`floor_covariance`] applies. At a 0.32 m wrist stand-off the difference is a
/// fraction of a millimetre; at a 0.85 m static camera it is the dominant term. The G7 wrist
/// runs keep the tracker's covariance as it was (their logged results do not move); the G8
/// static-camera runs convert.
#[must_use]
pub fn covariance_about_object_origin(
    camera_se3_object: &Isometry3<f64>,
    cov: &Matrix6<f64>,
) -> Matrix6<f64> {
    let t = camera_se3_object.translation.vector;
    let mut a = Matrix6::<f64>::identity();
    a.fixed_view_mut::<3, 3>(0, 3)
        .copy_from(&(-t.cross_matrix()));
    a * cov * a.transpose()
}

/// Object-centred accuracy floor (`σ_p` per axis at the object origin, `σ_r` about it) as a
/// camera-frame left-perturbation covariance: `δθ = b`, `δp = a + [t]×·b`.
pub(super) fn floor_covariance(
    cam_se3_obj: &Isometry3<f64>,
    sigma_p: f64,
    sigma_r: f64,
) -> Matrix6<f64> {
    let t = cam_se3_obj.translation.vector;
    let mut m = Matrix6::<f64>::identity();
    m.fixed_view_mut::<3, 3>(0, 3).copy_from(&t.cross_matrix());
    let (vp, vr) = (sigma_p * sigma_p, sigma_r * sigma_r);
    let d = Matrix6::from_diagonal(&Vector6::new(vp, vp, vp, vr, vr, vr));
    m * d * m.transpose()
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Translation3, UnitQuaternion};

    #[test]
    fn model_tolerance_widens_thresholds_in_quadrature_only_when_present() {
        assert_eq!(widen(0.5, None).to_bits(), 0.5_f64.to_bits());
        assert!((widen(0.5, Some(1.2)) - 1.3).abs() < 1e-12);
        let (f, pose) = (1040.0, Isometry3::translation(0.0, 0.0, 0.45));
        let dome = ObjectModel::builtin(vg_core::WorkpieceAssetId::DomeFixture);
        let t = ModelTolerance::of(dome, f, &pose);
        assert!(t.px.is_none() && t.pos_m.is_none() && t.rot_rad.is_none());
        let housing = ObjectModel::builtin(vg_core::WorkpieceAssetId::TurnedHousing);
        let tol = housing.tolerance_m.unwrap();
        let t = ModelTolerance::of(housing, f, &pose);
        assert!((t.px.unwrap() - f * tol / 0.45).abs() < 1e-12);
        assert_eq!(t.pos_m, Some(tol));
        assert!(t.rot_rad.unwrap() > 0.0 && t.rot_rad.unwrap() < tol / 0.05);
    }

    #[test]
    fn object_origin_covariance_undoes_the_floor_mapping() {
        let pose = Isometry3::from_parts(
            Translation3::new(0.05, -0.12, 0.85),
            UnitQuaternion::from_euler_angles(0.3, -0.2, 1.0),
        );
        let (sp, sr) = (0.25e-3, 0.1_f64.to_radians());
        let back = covariance_about_object_origin(&pose, &floor_covariance(&pose, sp, sr));
        let want = Matrix6::from_diagonal(&Vector6::new(
            sp * sp,
            sp * sp,
            sp * sp,
            sr * sr,
            sr * sr,
            sr * sr,
        ));
        assert!((back - want).abs().max() < 1e-18, "{back}");
        // The camera-origin form inflates the position block by the lever arm.
        let floor = floor_covariance(&pose, sp, sr);
        assert!(floor[(0, 0)].sqrt() > 5.0 * sp);
    }
}
