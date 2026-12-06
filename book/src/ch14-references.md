# References

Entries are listed alphabetically within each section. A DOI or URL is given only where
it was taken from the project's own literature notes (`docs/research.md`) or is the
publisher's stable identifier known to the authors of this book; where there was any
doubt, the identifier is left out and the bibliographic data is enough to find the
work.

## Visual servoing

- F. Chaumette. "Potential problems of stability and convergence in image-based and
  position-based visual servoing." In D. Kriegman, G. Hager and A. S. Morse (eds.),
  *The Confluence of Vision and Control*, Lecture Notes in Control and Information
  Sciences 237, Springer, 1998, pp. 66–78.
  — The analysis of camera retreat and of local minima. Used in chapter 5.
- F. Chaumette and S. Hutchinson. "Visual servo control. Part I: Basic approaches."
  *IEEE Robotics & Automation Magazine* 13(4), 2006, pp. 82–90.
  [doi:10.1109/MRA.2006.250573](https://doi.org/10.1109/MRA.2006.250573).
  — The main reference of chapter 5: interaction matrix, IBVS, PBVS, choices of
  $\hat{\mathbf{L}}$.
- F. Chaumette and S. Hutchinson. "Visual servo control. Part II: Advanced approaches."
  *IEEE Robotics & Automation Magazine* 14(1), 2007, pp. 109–118.
  [doi:10.1109/MRA.2007.339609](https://doi.org/10.1109/MRA.2007.339609).
  — Hybrid and partitioned schemes, target tracking, joint-space formulation.
- P. I. Corke and S. A. Hutchinson. "A new partitioned approach to image-based visual
  servo control." *IEEE Transactions on Robotics and Automation* 17(4), 2001,
  pp. 507–515.
  — Separates motion along and about the optical axis to avoid the retreat.
- B. Espiau, F. Chaumette and P. Rives. "A new approach to visual servoing in
  robotics." *IEEE Transactions on Robotics and Automation* 8(3), 1992, pp. 313–326.
  — The task-function formulation and the interaction matrix.
- S. Hutchinson, G. D. Hager and P. I. Corke. "A tutorial on visual servo control."
  *IEEE Transactions on Robotics and Automation* 12(5), 1996, pp. 651–670.
  — The classical tutorial; uses the position-based / image-based terminology of this
  book.
- E. Malis, F. Chaumette and S. Boudet. "2 1/2 D visual servoing." *IEEE Transactions
  on Robotics and Automation* 15(2), 1999, pp. 238–250.
  — The hybrid law of chapter 5.

## Robot kinematics

- S. R. Buss. "Introduction to inverse kinematics with Jacobian transpose,
  pseudoinverse and damped least squares methods." Technical note, University of
  California, San Diego, 2004.
  — A readable comparison of the inversion methods of chapter 3.
- K. M. Lynch and F. C. Park. *Modern Robotics: Mechanics, Planning, and Control.*
  Cambridge University Press, 2017.
  — Rigid-body motions, twists and the adjoint (chapter 3 of that book), velocity
  kinematics (chapter 5). Orders twists angular part first.
- Y. Nakamura and H. Hanafusa. "Inverse kinematic solutions with singularity
  robustness for robot manipulator control." *ASME Journal of Dynamic Systems,
  Measurement, and Control* 108(3), 1986, pp. 163–171.
  — Damped least squares with variable damping.
- B. Siciliano, L. Sciavicco, L. Villani and G. Oriolo. *Robotics: Modelling, Planning
  and Control.* Springer, 2009.
  — Geometric Jacobian, singularities and manipulability ellipsoids.
- C. W. Wampler. "Manipulator inverse kinematic solutions based on vector formulations
  and damped least-squares methods." *IEEE Transactions on Systems, Man, and
  Cybernetics* 16(1), 1986, pp. 93–101.
  — Damped least squares, independently of Nakamura and Hanafusa.
- T. Yoshikawa. "Manipulability of robotic mechanisms." *The International Journal of
  Robotics Research* 4(2), 1985, pp. 3–9.
  — The manipulability measure $w = \sqrt{\det(\mathbf{J}\mathbf{J}^{\top})}$.

## Cameras, geometry and calibration

- D. C. Brown. "Close-range camera calibration." *Photogrammetric Engineering* 37(8),
  1971, pp. 855–866.
  — The radial and decentring distortion model of chapter 4.
- R. Hartley and A. Zisserman. *Multiple View Geometry in Computer Vision.* 2nd
  edition, Cambridge University Press, 2004.
  — Pinhole model, homographies, the direct linear transform.
- R. Y. Tsai and R. K. Lenz. "A new technique for fully autonomous and efficient 3D
  robotics hand/eye calibration." *IEEE Transactions on Robotics and Automation* 5(3),
  1989, pp. 345–358.
  — The hand-eye calibration problem. This project does not implement it.
- Z. Zhang. "A flexible new technique for camera calibration." *IEEE Transactions on
  Pattern Analysis and Machine Intelligence* 22(11), 2000, pp. 1330–1334.
  — Intrinsic calibration from views of a plane.

## Image measurement and registration

- P. J. Besl and N. D. McKay. "A method for registration of 3-D shapes." *IEEE
  Transactions on Pattern Analysis and Machine Intelligence* 14(2), 1992, pp. 239–256.
  — The iterative closest point algorithm; chapter 6 uses its planar point-to-polyline
  form.
- J. Canny. "A computational approach to edge detection." *IEEE Transactions on Pattern
  Analysis and Machine Intelligence* 8(6), 1986, pp. 679–698.
  — Edges as maxima of a smoothed derivative; the trade-off between detection and
  localisation.
- D. H. Douglas and T. K. Peucker. "Algorithms for the reduction of the number of
  points required to represent a digitized line or its caricature." *The Canadian
  Cartographer* 10(2), 1973, pp. 112–122.
  — Polyline simplification, found independently of Ramer.
- R. Grompone von Gioi, J. Jakubowicz, J.-M. Morel and G. Randall. "LSD: A fast line
  segment detector with a false detection control." *IEEE Transactions on Pattern
  Analysis and Machine Intelligence* 32(4), 2010, pp. 722–732.
  — The line segment detector. The upstream implementation used in chapter 6 follows
  it in outline only.
- N. Otsu. "A threshold selection method from gray-level histograms." *IEEE
  Transactions on Systems, Man, and Cybernetics* 9(1), 1979, pp. 62–66.
  — The global threshold of chapter 6.
- U. Ramer. "An iterative procedure for the polygonal approximation of plane curves."
  *Computer Graphics and Image Processing* 1(3), 1972, pp. 244–256.
  — Polyline simplification.
- C. Steger. "An unbiased detector of curvilinear structures." *IEEE Transactions on
  Pattern Analysis and Machine Intelligence* 20(2), 1998, pp. 113–125.
  — Subpixel extraction of lines and their edges, with analysis of the bias; background
  for chapters 6 and 7.
- C. Steger. "Occlusion, clutter, and illumination invariant object recognition."
  *International Archives of Photogrammetry and Remote Sensing*, 2002.
  — Shape-based matching by gradient directions, the principle of the matcher used for
  re-localisation in chapter 10. (Volume and pages omitted; not verified for this
  book.)
- S. Umeyama. "Least-squares estimation of transformation parameters between two point
  patterns." *IEEE Transactions on Pattern Analysis and Machine Intelligence* 13(4),
  1991, pp. 376–380.
  — Closed-form rigid and similarity fits, equation (6.6).

## Estimation and uncertainty

- Y. Bar-Shalom, X. R. Li and T. Kirubarajan. *Estimation with Applications to Tracking
  and Navigation.* Wiley, 2001.
  — Kalman filtering, motion models, gating, and consistency tests (NEES) of chapters 8
  and 9.
- P. J. Huber. "Robust estimation of a location parameter." *The Annals of Mathematical
  Statistics* 35(1), 1964, pp. 73–101.
  — The loss function behind the attenuation of chapter 9.
- R. E. Kalman. "A new approach to linear filtering and prediction problems."
  *Transactions of the ASME, Journal of Basic Engineering* 82, 1960, pp. 35–45.
  — The filter of chapter 8.

## Textbook covering the whole subject

- P. Corke. *Robotics, Vision and Control: Fundamental Algorithms in MATLAB.* 2nd
  edition, Springer, 2017.
  — Frames and kinematics, image formation, and both families of visual servoing, with
  runnable examples.

## Software

These are established open-source systems that implement the methods of this book. The
project does not depend on any of them; they are listed for comparison and further
reading.

- ViSP, the Visual Servoing Platform (Inria): <https://github.com/lagadic/visp>
- Pinocchio, rigid-body kinematics and dynamics: <https://github.com/stack-of-tasks/pinocchio>
- MoveIt Servo, real-time Cartesian servoing for ROS: <https://moveit.picknik.ai/>

The libraries the code does depend on are pinned in the workspace `Cargo.toml` and
described in `docs/dev/adr/0001-workspace-and-upstream-pins.md`: `etendue-kinematics`
(robot model, forward kinematics, Jacobian), `vision-calibration` (camera models) and
`vision-metrology` (image measurement).

## Learned perception (chapter 11)

Only the first group was run in this project, offline and on tier B images, at the
weights revisions recorded in `assets/priors/learned/l1_clutter/manifest.json`.

Papers behind the models that were run:

- M. Caron, H. Touvron, I. Misra, H. Jégou, J. Mairal, P. Bojanowski and A. Joulin.
  "Emerging properties in self-supervised vision transformers." ICCV 2021.
  — DINO: self-distillation without labels, and the observation that patch features
  carry object and part structure.
- A. Kirillov et al. "Segment anything." ICCV 2023.
  — The promptable segmentation task, the encoder / prompt encoder / mask decoder
  structure and the three-mask output.
- M. Oquab et al. "DINOv2: Learning robust visual features without supervision."
  2023. [arXiv:2304.07193](https://arxiv.org/abs/2304.07193).
  — The predecessor of the feature model used in chapter 11.
- N. Ravi et al. "SAM 2: Segment anything in images and videos." 2024.
  [arXiv:2408.00714](https://arxiv.org/abs/2408.00714).
  — The model family of `sam2_click` (SAM 2.1 Hiera tiny).

Models cited by their repositories. For SAM 3 and DINOv3 the book gives the model
cards used for the study; the project's survey (`docs/research/learned-vision-track.md`)
records arXiv identifiers 2511.16719 (SAM 3) and 2508.10104 (DINOv3), which were not
verified independently for this book.

- SAM 3: <https://huggingface.co/facebook/sam3> (gated; "SAM License").
- SAM 2.1 Hiera tiny: <https://huggingface.co/facebook/sam2.1-hiera-tiny> (Apache-2.0).
- DINOv3 ViT-S/16: <https://huggingface.co/facebook/dinov3-vits16-pretrain-lvd1689m>
  (gated; "DINOv3 License",
  <https://ai.meta.com/resources/models-and-libraries/dinov3-license>).

Classical method used by the strengthened baseline:

- M.-K. Hu. "Visual pattern recognition by moment invariants." *IRE Transactions on
  Information Theory* 8(2), 1962, pp. 179–187.
  — Moment invariants; the shape descriptor of chapter 11 uses the first.

**The following were not run in this project.** They belong to model families that the
survey assesses and defers.

- C. Doersch et al. "TAPIR: Tracking any point with per-frame initialization and
  temporal refinement." ICCV 2023. Code: <https://github.com/google-deepmind/tapnet>
- N. Karaev et al. "CoTracker: It is better to track together." ECCV 2024.
  Code: <https://github.com/facebookresearch/co-tracker>
- P. Lindenberger, P.-E. Sarlin and M. Pollefeys. "LightGlue: Local feature matching
  at light speed." ICCV 2023. Code: <https://github.com/cvg/LightGlue>
- G. Potje et al. "XFeat: Accelerated features for lightweight image matching."
  CVPR 2024. Code: <https://github.com/verlab/accelerated_features>
- B. Wen, W. Yang, J. Kautz and S. Birchfield. "FoundationPose: Unified 6D pose
  estimation and tracking of novel objects." CVPR 2024.
  Code: <https://github.com/NVlabs/FoundationPose>
- J. Wang et al. "VGGT: Visual geometry grounded transformer." CVPR 2025.
  Project page: <https://vgg-t.github.io/>

`docs/research.md` cites further recent work (review and predictive-servoing papers,
newer model generations, benchmarks). Those entries were not verified independently
for this book and are not repeated here; consult that file for them.

## Project documents

- `docs/dev/system-design.md` — architecture and the invariants quoted in chapters 1
  and 2.
- `docs/dev/adr/0002-closed-loop-simulation-and-truth-isolation.md` — true and assumed
  calibration.
- `docs/dev/adr/0003-visual-control-and-safety-policy.md` — hold and stop policy.
- `docs/dev/adr/0004-fast-image-synthesis-and-metrology-pipeline.md` — the rasteriser
  and the classical perception pipeline of chapter 6.
- `docs/dev/adr/0006-perturbation-model-and-benchmark-metrics.md` — perturbations,
  benchmark groups and metric definitions used in chapters 8–10.
- `docs/dev/adr/0007-mode-c-replay-and-embedded-imx95-contract.md` — replay dataset and
  log comparison, with the amendment that withdraws the tier C renderer (chapter 12).
- `docs/dev/adr/0008-fidelity-vocabulary.md` — evidence tiers.
- `docs/dev/adr/0010-offline-learned-prior-protocol.md` — the offline protocol and
  provenance manifest of chapter 11.
- `docs/research/learned-vision-track.md` and
  `docs/research/l1-gate-preregistration.md` — the learned-prior study: results,
  critique, survey of model families, and the gate written before the held-out run.
- `docs/dev/adr/0009-pose-reach-and-guidance-law-interface.md` — the pose-reach task,
  the four laws and the metric definitions of chapter 5.
- `docs/dev/status.md` — the measured results, with the commands that produce them.
