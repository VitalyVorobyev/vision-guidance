//! Which valid cells the simulator can run. Some values of a cell file are not read yet. A cell
//! that states one of them is refused, so that no value is ignored in silence.

use super::validate::Issues;
use super::{CameraUncertainty, Cell, Checked};

/// Refuse a cell that lacks something the simulator needs, or that states a value which the
/// simulator would not use.
pub(super) fn check_supported(cell: &Cell) -> Checked<()> {
    let spec = cell.spec();
    let mut issues = Issues::default();

    for (path, there) in [
        ("roles.wrist_camera", spec.roles.wrist_camera.is_some()),
        (
            "roles.external_camera",
            spec.roles.external_camera.is_some(),
        ),
    ] {
        issues.require(there, path, "missing, but the simulator needs it");
    }
    issues.require(
        spec.roles.laser.is_none(),
        "roles.laser",
        "nothing draws or reads a laser in the scene yet; without the laser and this role the \
         cell can run, because guidance uses laser_plane alone",
    );

    // `null` is refused where perception computes with the number.
    let u = &spec.uncertainty;
    for (name, unknown) in [
        ("table", u.table.is_none()),
        ("wrist_camera", u.wrist_camera == Some(None)),
        ("external_camera", u.external_camera == Some(None)),
        ("wrist_stereo", u.wrist_stereo == Some(None)),
        ("external_stereo", u.external_stereo == Some(None)),
    ] {
        issues.require(
            !unknown,
            format!("uncertainty.{name}"),
            "null means that it is not known, but the simulator needs a number",
        );
    }

    let mut unread = |unknown: bool, path: &str| {
        let message = "must be null: the simulator does not read this field yet";
        issues.require(unknown, path, message);
    };
    unread(u.robot.is_none(), "uncertainty.robot");
    unread(
        !matches!(u.laser_plane, Some(Some(_))),
        "uncertainty.laser_plane",
    );

    if let (Some(Some(wrist)), Some(Some(external))) = (u.wrist_camera, u.external_camera) {
        let lens = |c: CameraUncertainty| (c.focal_sigma_px, c.principal_sigma_px);
        issues.require(
            lens(wrist) == lens(external),
            "uncertainty.external_camera",
            "focal_sigma_px and principal_sigma_px must be those of the wrist camera: the \
             simulator has one value for both cameras",
        );
    }
    issues.finish()
}
