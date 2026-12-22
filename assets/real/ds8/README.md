# DS8 subset: real images from a robot arm

Eight robot poses of dataset 8 of Tabb and Ahmad Yousef, 15 images of a chessboard (10 × 14 inner corners, 52 mm) taken by two JAI BB-500 cameras on a Denso VS-6577GM-B arm. `vg-cli real-eval` and the test `crates/vg-studies/tests/real_robot.rs` read it; see [ADR 0019](../../../docs/dev/adr/0019-real-robot-image-evaluation.md).

- **Source:** Tabb, A. and Ahmad Yousef, K. M. (2017), *Solving the robot-world hand-eye(s) calibration problem with iterative methods*, Machine Vision and Applications 28, 569–590. Data: [doi:10.15482/USDA.ADC/1340592](https://doi.org/10.15482/USDA.ADC/1340592).
- **Rights:** US public domain (work of the US Department of Agriculture).
- **Changes:** colour TIFF converted to 8-bit grey PNG (Pillow, ITU-R 601 luma). The SHA-256 of every PNG is in `views.json`. The published TIFFs were checked against the checksums in `calibration-rs`.
- **`views.json`:** per view the pose the robot reported (`base_se3_gripper`, metres, quaternion `x y z w`) and the corners `calibration-rs` detected (px).
- **`calibration.json`:** the hand-eye export of `calibration-rs` 1.3.0 for all 33 usable views and three cameras, with the joint covariance.

One of the 16 images is missing: in that view the camera did not see the whole board. Made with `scripts/prepare_real_dataset.py ds8 --every 4 --first 8`. `scripts/fetch-real-datasets.sh` downloads the full set.
