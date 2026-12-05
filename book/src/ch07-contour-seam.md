# Contour and seam following

> **Not yet written.** This page states the planned scope only.

This chapter will cover tasks in which the goal is a path and not a pose: acquiring
an unknown planar contour with the overhead camera, following it with the wrist camera
while correcting cross-track and yaw error, the moving frame along a curve (tangent,
normal, curvature) that the controller regulates in, and the extension to a
non-planar surface with a calibrated laser stripe, where stand-off and surface normal
are estimated by triangulation.

It will draw on:

- `crates/vg-control/src/contour.rs` (`ContourFollowerController`)
- `crates/vg-control/src/surface3d.rs` (`Surface3dController`)
- `crates/vg-perception/src/laser3d.rs` (`LaserSeamTracker`)
- `crates/vg-eval/src/image_runner.rs`, `crates/vg-eval/src/laser_runner.rs`
- scenarios `e0_line_follow_disturbance`, `e4_*`, `e5_*`
