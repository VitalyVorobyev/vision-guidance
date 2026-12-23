//! Which valid cells the simulator can run. Some values of a cell file are not read yet: the
//! program uses those of the built-in cell in their place, or nothing at all. A cell that says
//! something else there is refused, so that no value is ignored in silence.

use super::validate::Issues;
use super::{CameraUncertainty, Cell, Checked};

/// Refuse a cell that lacks something the simulator needs, or that states a value which the
/// simulator would not use.
pub(super) fn check_supported(cell: &Cell) -> Checked<()> {
    let (spec, built_in) = (cell.spec(), Cell::ur5e_bench());
    let bench = built_in.spec();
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

    // The robot decides its home pose, arm and pedestal, so another one is a single reason.
    let robot_known = cell.robot().id() == built_in.robot().id()
        && cell.robot().links() == built_in.robot().links();
    let message = format!(
        "the simulator runs only the robot `{}` so far; another robot is valid in the file and \
         follows later",
        built_in.robot().id()
    );
    issues.require(robot_known, "scene.robots[0]", message);

    let mut unread = |same: bool, path: &str, value: String| {
        let message = format!(
            "must be {value}: the simulator does not read this field yet and uses the value of the \
             built-in cell"
        );
        issues.require(same, path, message);
    };
    let (robot, bench_robot) = (&spec.scene.robots[0], &bench.scene.robots[0]);
    if robot_known {
        unread(
            robot.id == bench_robot.id,
            "scene.robots[0].id",
            format!("`{}`", bench_robot.id),
        );
        unread(
            robot.initial_q == bench_robot.initial_q,
            "scene.robots[0].initial_q",
            format!("{:?}", bench_robot.initial_q.as_deref().unwrap_or_default()),
        );
        unread(
            spec.arm_capsules == bench.arm_capsules,
            "arm_capsules",
            "the list of the built-in cell".to_owned(),
        );
        unread(
            spec.pedestal_size_m == bench.pedestal_size_m,
            "pedestal_size_m",
            format!("{:?}", bench.pedestal_size_m),
        );
    }
    if let (Some(Some(external)), Some(Some(known))) =
        (u.external_camera, bench.uncertainty.external_camera)
    {
        let path = "uncertainty.external_camera";
        for (name, value, used) in [
            (
                "position_sigma_mm",
                external.position_sigma_mm,
                known.position_sigma_mm,
            ),
            (
                "rotation_sigma_deg",
                external.rotation_sigma_deg,
                known.rotation_sigma_deg,
            ),
        ] {
            unread(value == used, &format!("{path}.{name}"), used.to_string());
        }
    }
    unread(u.robot.is_none(), "uncertainty.robot", "null".to_owned());
    unread(
        !matches!(u.laser_plane, Some(Some(_))),
        "uncertainty.laser_plane",
        "null".to_owned(),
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
