# Modern Industrial Visual Robot Guidance: Research Landscape and Strategic Opportunities as of December 2, 2026

## Executive synthesis

The most important conclusion is that **industrial visual robot guidance is not converging toward a single end-to-end learned controller**. The strongest technical direction is instead a layered architecture in which foundation models and learned representations answer *what am I looking at, where is the relevant region, and how can I recover when nominal tracking fails?*, while calibrated geometry and deterministic control answer *where exactly is the task feature, what metric motion should the robot execute, and is that motion safe and stable?* The classical visual-servoing literature already provides a mature mathematical language for the latter problem—interaction matrices, task functions, Cartesian velocity control, hybrid image/pose errors, stability analysis and predictive extensions—and recent reviews still identify convergence, calibration robustness, latency and industrial precision as central issues rather than solved problems. citeturn144599search0turn144599search2turn144599search7

For the proposed demonstrator—following an unknown edge, seam or surface while maintaining metric offset, orientation and speed—the most promising architecture is therefore **semantic initialization/recovery → metric local geometry → uncertainty-aware state estimation → feed-forward path motion plus high-rate visual correction**. A DINO/SAM/point-tracking stack can make the system dramatically easier to initialize and more robust to appearance variation, but neither semantic segmentation nor generic point tracking is presently a substitute for subpixel edge localization, calibrated triangulation, curve/surface estimation, or deterministic servo control. DINOv3, SAM 3/3.1, CoTracker3 and the latest TAP-family work substantially improve dense representation, segmentation and correspondence, yet recent robotics-specific tracking benchmarks still expose large gaps under occlusion, manipulation-induced motion and difficult viewpoints. citeturn841766search2turn841766search7turn841766search8turn820781search2turn820781search9

The field has nevertheless moved materially since 2023. DINOv3 provides stronger high-resolution dense representations and smaller distilled variants; SAM 3 moves from purely visual prompting toward concept-driven detection, segmentation and tracking; CoTracker3 improves general point tracking with pseudo-labelled real data; TAP-family work now includes robotics-specialized and multiview benchmarks; FoundationPose, SAM-6D and Any6D have made previously unseen-object pose initialization substantially more practical; VGGT and Depth Anything 3 demonstrate that feed-forward networks can recover surprisingly rich scene geometry from small image sets. These developments are useful for *global localization, task selection, onboarding and failure recovery*, but they should not be interpreted as evidence that learned monocular geometry or generic 6D pose has reached industrial metrology accuracy. citeturn841766search2turn820781search0turn179933search3turn179933search7turn179933search9turn550828search5turn226050search3

The industrial market supports this interpretation. Commercial seam-tracking systems from SERVO-ROBOT and Scansonic already perform reliable closed-loop correction using structured-light triangulation, and KUKA exposes robot-side real-time path correction for such sensors. Automated metrology systems from Hexagon similarly combine robot motion with external optical measurement and often decouple measurement accuracy from robot absolute accuracy. These are evidence that closed-loop geometric sensing is commercially mature; they are also evidence that the industry still tends to solve the problem using controlled optics, explicit geometry and constrained task classes rather than generic learned perception. citeturn312221search0turn312221search2turn312221search3turn312221search7

The largest credible differentiation opportunity is consequently **not “AI robot guidance” in the abstract**, but a more specific capability that current products only partially address: *low-teach, high-precision, geometry-aware following of previously unseen or variable components, with quantified uncertainty, automatic recovery and embedded deployment*. That opportunity is particularly strong for optical inspection because the tool does not mechanically constrain the robot, making vision quality, viewpoint, focus, incidence angle and illumination explicit parts of the control problem. Recent active-vision work on surface reconstruction and inspection reinforces the value of moving the sensor to improve observability instead of treating perception as a passive input. citeturn360005search3turn360005search7turn360005search8

The team's existing repositories put it in an unusually favorable position for this direction. The inspected public repositories already cover camera and hand-eye calibration, uncertainty-aware calibration, optical and radiometric simulation, subpixel feature localization, metrology, contour and bead tracking, robot kinematics and synthetic rendering. The principal missing layer is not another generic vision toolkit; it is the **closed-loop stateful guidance layer** tying these capabilities together: task-relative geometric state, feature tracking and recovery, uncertainty propagation to control, visual servoing, curve/surface path generation, latency-aware estimation and reproducible closed-loop benchmarks. Those conclusions are based on public README/repository inspection only; I did not build, execute or independently validate the code. citeturn500947view0turn500947view1turn500947view2turn500947view3turn534573view0turn534573view1turn534573view2

**Principal findings, ranked by confidence:**

| Finding | Evidence strength | Consequence |
|---|---:|---|
| Hybrid neural–geometric guidance is the strongest near-term architecture | High | Keep learned perception out of the innermost deterministic control loop unless experimentally justified |
| Visual servoing itself is mature; unknown-object semantic-to-metric task specification is not | High | Research should target the interface between perception, local geometry and control rather than reinventing servo theory |
| Subpixel contour geometry remains a comparative advantage over generic segmentation | High | Use neural models to find/associate the contour; use photometric/geometric estimators to localize it |
| Generic monocular depth and feed-forward 3D are valuable priors, not metrology replacements | High | Anchor learned geometry with calibration, stereo, structured light, known motion or local surface fitting |
| Point trackers are excellent temporal association mechanisms but still drift, fail under occlusion and lack metric guarantees | High | Track features with confidence and geometry constraints; always include re-detection/recovery |
| Active vision is under-exploited commercially for inspection | Medium–high | Viewpoint, focus, incidence and uncertainty can become explicit optimization variables |
| i.MX95-class embedded compute is viable for distilled/quantized semantic models plus classical high-rate tracking | High for small CNNs; unproven for large foundation models | Design multirate inference rather than attempting full foundation-model execution every frame |
| A benchmark specifically for closed-loop subpixel contour/surface following is missing | High | Building one could itself be a meaningful research contribution |

## Scientific and algorithmic landscape

iturn567825image2

The traditional visual-servoing taxonomy remains useful because it separates *what is observed* from *what is controlled*. In image-based visual servoing (IBVS), the task error is expressed directly in image features. If \(s\) is the current feature vector, \(s^\*\) the desired one and \(v_c\) the camera twist,

\[
e=s-s^\*, \qquad \dot{s}=L_s\,v_c ,
\]

where \(L_s\) is the interaction matrix or image Jacobian. A common local control law is

\[
v_c=-\lambda \widehat{L_s}^{+}e .
\]

This is attractive because the observed error is driven directly toward zero and some calibration errors can be tolerated, but the Jacobian generally depends on depth, local convergence is not global convergence, image singularities can occur and poorly selected features may leave the field of view. Position-based visual servoing (PBVS) instead reconstructs camera/object pose and controls an \(SE(3)\) pose error. It produces a geometrically interpretable trajectory but inherits pose-estimation, object-model and calibration errors and can generate undesirable image-space motion. Hybrid or 2.5-D approaches combine image and metric variables to obtain a better compromise. These distinctions and their stability properties were codified by Chaumette and Hutchinson and remain the basis of current visual-servo design. citeturn144599search0turn144599search2

**Eye-in-hand** cameras provide local resolution, allow deliberate viewpoint adaptation and naturally support image-based correction as the sensor approaches the task. Their disadvantages are self-occlusion, rapidly changing appearance and dependence on hand-eye calibration. **Eye-to-hand** cameras offer stable global visibility and are excellent for gross localization or monitoring, but pixel resolution at the tool can be poorer and the robot/workpiece may occlude the feature. For high-reliability industrial guidance, a dual architecture—global eye-to-hand for localization and recovery, eye-in-hand or tool-near sensing for local metrology—is often more compelling than treating the configurations as alternatives. Recent work on active-observer visual servoing similarly uses a second robot/camera to preserve visual observability when the task camera becomes occluded. citeturn144599search9

The following taxonomy captures the relationships that matter industrially:

| Paradigm | Controlled information | Strength | Principal weakness | 2026 industrial maturity |
|---|---|---|---|---|
| IBVS | Image-space features | Direct visual correction; limited model dependence | Depth/Jacobian dependence, local convergence, feature loss | High in constrained tasks |
| PBVS | \(SE(3)\) pose | Metric and intuitive; straightforward path constraints | Pose/model/calibration sensitivity | High for known objects |
| Hybrid / 2.5-D | Image + metric geometry | Better FOV/trajectory compromise | More design complexity | High–medium |
| Model-based path following | CAD/seam/surface model | Predictable, certifiable, accurate | Onboarding/teaching burden | Very high |
| Model-free visual following | Current observed geometry | Handles unknown/variable parts | Harder metric consistency and recovery | Medium |
| Teach-and-repeat | Demonstrated visual trajectory | Low programming cost | Appearance and geometry dependence | Medium–high |
| Active vision / NBV | Perception quality or uncertainty | Improves observability | Optimization/control coupling | Medium, increasing |
| Learned end-to-end control | Pixels → motion | Can encode complex task priors | Validation, distribution shift, latency | Low for precision QA |
| VLA supervisory control | Semantics/language → actions | Flexible task specification and recovery | Non-determinism, precision, validation | Research/early deployment |

For your target problem, “visual path following” should be distinguished from simply tracking an object pose. If an edge or surface is parameterized by a spatial curve \(r(u)\), a local tangent is

\[
t(u)=\frac{r'(u)}{\lVert r'(u)\rVert}.
\]

Given a local surface normal \(n(u)\), one may construct a task frame from \(t,n,t\times n\) and a metric stand-off path

\[
p_d(u)=r(u)+d\,n(u).
\]

The controller then regulates cross-track displacement, stand-off distance and orientation while feed-forward advances \(u\) at the inspection speed. This formulation is attractive because **path geometry and motion timing are separated**: the robot can slow down when curvature, uncertainty, exposure or controller authority demands it without changing the geometric target. For an image-only edge, obtaining \(r(u)\) metrically requires some combination of calibrated stereo, structured light/laser plane, known surface geometry, multiview reconstruction or deliberate camera motion; monocular segmentation alone does not solve that scale problem.

A useful control architecture is therefore

\[
v = v_{\text{ff}}(u,\dot u) + K_e\,e_g + K_I\!\int e_g\,dt ,
\]

where \(v_{\text{ff}}\) advances along the curve and \(e_g\) contains task-relative normal, lateral and orientation errors. The visual correction can be formulated in image space, task space or both. Predictive visual servoing extends this with a finite-horizon optimization subject to field-of-view, velocity, acceleration, collision and smoothness constraints. Recent work shows the practical value of keeping the fast reactive loop while running predictive optimization more slowly—the reference-governor architecture demonstrated in 2023 is especially relevant to the proposed multirate design. citeturn493991search3

Latency deserves unusually high priority because neural perception changes the traditional servo assumption that sensing is effectively instantaneous. Let the image timestamp be \(t-\tau\). A controller using \(s(t-\tau)\) as if it were current sees a phase lag whose effect increases with task bandwidth. Timestamp-aware Kalman filtering, motion-model prediction, Smith-like compensation or MPC can estimate \(s(t)\) from delayed measurements. Delay compensation has been studied in visual servoing for decades, including variable-delay Kalman formulations on industrial robots, while recent work explicitly combines learned-perception confidence with predictive state estimation. citeturn493991search4turn493991search7

The following comparison is the practical algorithm hierarchy I would use.

| Algorithm family | Mathematical character | Accuracy/robustness characteristics | Compute character | Best industrial role |
|---|---|---|---|---|
| Gradient/subpixel edges, calipers | Local photometric model, derivatives, interpolation | Potentially excellent repeatability if edge optics are controlled; sensitive to illumination/specularity | Very low, \(O(N)\)-like | Final contour localization |
| Robust curve/spline fit | Least squares, M-estimators, RANSAC, B-splines | Smooths pixel noise; failure depends on outlier model and topology | Low–moderate | Metric contour/path estimation |
| Active contours | Energy minimization with image/prior terms | Useful when initialization is good; local minima possible | Iterative | Prior-guided local tracking |
| SAM-family segmentation | Transformer/VFM segmentation | Strong semantic region selection; boundary is not a calibrated subpixel measurement | High | Initialization, ROI, recovery |
| DINO-family dense features | Self-supervised dense embeddings | Strong semantic/geometric correspondence; not metric by themselves | Moderate–very high | Cross-object/task correspondence |
| LightGlue/XFeat | Learned sparse descriptors/matching | Strong registration; easier to geometrically verify than dense semantics | Low–moderate | Relocalization, local registration |
| CoTracker/TAP-family | Temporal point correspondence | Excellent association; drift/occlusion remain | Moderate–high | Stateful tracking |
| 6D pose foundation models | Detection/matching/refinement in \(SE(3)\) | Strong onboarding of unseen objects; local surface accuracy may differ from pose score | High | Gross pose initialization |
| Stereo/structured light | Calibrated triangulation | Metric and physically interpretable | Low–moderate | Precision geometry |
| Monocular learned depth | Learned inverse geometry prior | Impressive generalization but scale/systematic errors remain | Moderate–high | Geometry prior, recovery |
| IBVS/PBVS/hybrid | Jacobian/pose feedback | Mature local control; analyzable | Very low | Real-time servo |
| MPC | Receding-horizon constrained optimization | Handles latency/constraints; model dependence and compute | Moderate | Outer-loop constraint management |
| VLA/IL/RL | Learned action policy | Semantic flexibility; difficult validation and OOD behavior | High | Supervisor, task selection, recovery |

**Geometric estimation is where industrial precision is won or lost.** A segmentation mask should normally be treated as a region prior, not as the final measurement. Once the relevant edge is identified, a local profile model can fit the transition at subpixel resolution, reject saturated/specular samples and estimate a covariance. Curves can then be reconstructed using robust splines, moving least squares or a locally parameterized model. Surface normals can be estimated from a local plane/quadratic patch, from a CAD model when available, or from structured-light/stereo data. The local curve/surface frame should be filtered for continuity because independent normal estimates can flip or jitter.

Uncertainty propagation provides an underused bridge between metrology and control. If a measurement \(z\) has covariance \(\Sigma_z\) and geometry \(x=f(z)\), then locally

\[
\Sigma_x \simeq J_f\,\Sigma_z\,J_f^\top .
\]

The same principle extends to hand-eye and robot transforms using tangent-space perturbations on \(SE(3)\). This allows the system to distinguish “the edge moved” from “the edge is poorly observed,” adjust speed or stand-off, reject unsafe corrections and choose a new viewpoint when uncertainty becomes anisotropic. This is more informative than returning a neural confidence score disconnected from metric error.

Recovery should be designed as part of the controller rather than an exception handler. A robust hierarchy is: local photometric tracker → geometrically validated correspondence → wider learned re-detection → global pose/scene relocalization → safe stop and active reacquisition. The 2026 active-observation literature and predictive visual-servo work make the same conceptual point: maintaining or recovering observability is a control objective in its own right. citeturn144599search9turn360005search7

## Learned perception, literature and research communities

The **DINO line** is especially relevant because dense self-supervised features often encode correspondences that are much more invariant than classical descriptors. DINOv2 established a strong general visual representation for dense downstream tasks; DINOv3, released in 2025, targets still stronger high-resolution dense features and introduces “Gram anchoring” to stabilize dense representations during large-scale self-supervised training. Meta also released smaller distilled models, making DINO-derived perception more realistic as a teacher or occasional semantic module than earlier very large models. citeturn841766search0turn841766search2turn841766search3

For your application, however, DINO should be viewed as a **correspondence prior**. Suppose the system is taught “inspect this flange edge” on one part. Dense feature similarity can propose the semantically corresponding region on a geometrically different part, after which classical geometry establishes the actual edge, tangent, normal and metric stand-off. That “semantic-to-metric” transition is a promising research problem precisely because current foundation models are strongest at the semantic half and classical metrology is strongest at the metric half.

The **SAM trajectory** has evolved similarly. SAM 2 unified image and video promptable segmentation with streaming memory; SAM 3, announced in November 2025, adds concept-prompted detection/segmentation/tracking, and SAM 3.1 in 2026 extends multi-object operation and improves throughput in Meta's GPU measurements. These models make object/region acquisition and recovery much easier, but vendor H100 throughput should not be extrapolated to an embedded NPU, and mask boundaries still should not be equated with metrology-quality edge locations. citeturn841766search4turn841766search7turn841766search8

Point tracking has advanced from single-point two-frame matching toward long-range temporal reasoning. TAPIR combines local matching with temporal refinement and reported a large improvement over its contemporary baselines on DAVIS; RoboTAP used the same family for few-shot robotic imitation. CoTracker3 subsequently improved joint point tracking through pseudo-labelled real video and supports dense or quasi-dense tracking in online and offline modes. citeturn820781search3turn820781search4turn820781search0turn820781search2

A warning is important here. The field's benchmark results increasingly show that **generic video point tracking is not equivalent to robotic tracking**. The 2026 TAPVid-MV preprint introduces 284 sequences, 1,142 calibrated cameras and 109,769 tracks and reports that even explicit multiview trackers do not consistently dominate monocular baselines; recovering reliable 3-D geometry remains a bottleneck. The late-2026 RoboTrack effort similarly argues, using 307 manually annotated robotic videos and a 15-million-track synthetic training set, that leading general trackers degrade substantially on robotic motion. TAPVid-MV is a preprint and RoboTrack's current evidence includes a project/blog release, so neither should be treated as settled peer-reviewed consensus, but both are strong signals that robotics-specific evaluation is overdue. citeturn820781academia10turn820781search9

Learned local matching is closer to production readiness. **LightGlue** uses adaptive computation and pruning to make sparse learned matching faster and more accurate than earlier learned matching pipelines; it is particularly useful because its output can be checked using epipolar, homography or \(SE(3)\) geometry. Its implementation is Apache-2.0, although the licensing of individual feature weights such as SuperPoint must be considered separately. **XFeat**, published at CVPR 2024, specifically targets lightweight matching and reports up to a fivefold speed advantage over contemporary learned features, including real-time CPU use in its evaluation. These are better candidates for an embedded relocalization component than a full-size vision transformer. citeturn550828search0turn550828search1turn550828search2turn550828search3

Feed-forward scene geometry has also progressed rapidly. **MASt3R** grounds image matching in DUSt3R-like 3-D point maps; **VGGT**, a CVPR 2025 Best Paper, predicts camera parameters, depth/point maps and 3-D tracks jointly in a feed-forward network; **Depth Anything 3**, accepted to ICLR 2026, tackles spatially consistent any-view geometry and reports significant improvements over VGGT in its own evaluation. These are compelling global priors and bootstrapping tools, but none removes the need for metric calibration when tens of micrometers or a fraction of a millimeter matter. citeturn550828academia7turn550828search5turn226050search3

For object pose, **FoundationPose** is one of the most relevant breakthroughs: it unifies model-based and model-free 6D pose estimation of novel objects using either a CAD model or a small set of reference images and is trained predominantly from synthetic data. **MegaPose** helped establish synthetic render-and-compare as a scalable route to novel-object pose; **SAM-6D** combines SAM proposals, RGB-D geometry and correspondence; **Any6D** extends model-free pose-and-size estimation from a single RGB-D anchor. BOP has correspondingly shifted toward unseen-object, model-free and industrial tracks rather than assuming all object models are pre-known. citeturn179933search3turn179933search5turn179933search7turn179933search9turn226050search5

These approaches are excellent candidates for answering “where is the part approximately?” They do **not** imply that a six-degree-of-freedom pose score is an adequate proxy for a local inspection path. A 1-mm global pose error can be unacceptable for a seam but irrelevant elsewhere, while a local surface patch may be estimated much more accurately than the global object transform. Local task geometry should therefore be refined after global pose initialization.

Vision-language-action models warrant attention, but mainly at the supervisory level. **OpenVLA**, published in CoRL proceedings, uses a 7-billion-parameter model trained on 970,000 robot demonstrations with visual encoders including DINOv2 and SigLIP and reported a 16.5 percentage-point success advantage over RT-2-X in its 29-task evaluation. Physical Intelligence's **π0** introduced flow-matching continuous actions, while Google's Gemini Robotics family has expanded through 2026 to multimodal planning and on-device variants. These are important signals about the direction of general robot learning; they are not evidence for deterministic submillimeter contour following. citeturn388800search0turn388800search2turn388800search5turn388800search6turn388800search9

A useful division of labor is therefore:

> **Foundation/VLA layer:** identify task and region, interpret operator intent, transfer semantics, plan recovery.  
> **Learned geometric layer:** correspondence, pose initialization, rough depth, tracking.  
> **Metric perception layer:** calibrated edge/stripe/surface localization and uncertainty.  
> **Control layer:** deterministic state estimation, constrained motion and safety.

The final three layers can be validated quantitatively. The first should be treated as probabilistic supervisory intelligence whose failure is bounded by the others.

**Curated literature trajectory.** The following reading sequence is intentionally selective.

| Priority | Work | Why it matters | Limitation / caveat | Status / links |
|---|---|---|---|---|
| Essential | Chaumette & Hutchinson, *Visual Servo Control I* (2006) | Canonical IBVS/PBVS mathematics | Predates modern learned perception | Peer reviewed; [DOI](https://doi.org/10.1109/MRA.2006.250573) citeturn144599search0 |
| Essential | Chaumette & Hutchinson, *Visual Servo Control II* (2007) | Advanced convergence, hybrid and redundancy issues | Same | Peer reviewed; [DOI](https://doi.org/10.1109/MRA.2007.339609) citeturn144599search2 |
| Essential | *What Matters in Constructing a Visual Servoing Scheme* (2025/26) | Modern problem-oriented visual-servo review | Survey rather than implementation recipe | Peer reviewed; [DOI](https://doi.org/10.1109/TMECH.2025.3605943) citeturn144599search7 |
| High | *Fast Predictive Visual Servoing* (2023) | Strong multirate MPC/reactive-loop architecture | Model/control tuning still required | Peer reviewed; [DOI](https://doi.org/10.1016/j.conengprac.2023.105521) citeturn493991search3 |
| High | DINOv2 (2023) | General dense visual representation | Heavy; not metric | [arXiv](https://arxiv.org/abs/2304.07193), [code](https://github.com/facebookresearch/dinov2) citeturn841766search0turn841766search1 |
| High | DINOv3 (2025) | Better dense high-resolution features and distillation | Large models still expensive | [project/code](https://github.com/facebookresearch/dinov3) citeturn841766search2turn841766search3 |
| High | SAM 2 / SAM 3 family | Promptable acquisition, video tracking, concept segmentation | Boundary precision is not metrology precision | [SAM 2](https://ai.meta.com/sam2/) citeturn841766search4turn841766search5; SAM 3/3.1 citeturn841766search7turn841766search8 |
| High | TAPIR, ICCV 2023 | Strong long-term point tracking | Generic-video failure modes persist | [project/code](https://github.com/google-deepmind/tapnet) citeturn820781search3turn820781search6 |
| High | CoTracker3, ICCV 2025 | Joint, online/offline dense tracking | Not a metric estimator; drift/recovery remain | [code](https://github.com/facebookresearch/co-tracker) citeturn820781search0turn820781search2 |
| High | LightGlue, ICCV 2023 | Practical learned sparse matching | Feature/weight licensing must be checked | [paper/code](https://github.com/cvg/LightGlue) citeturn550828search0turn550828search1 |
| High | XFeat, CVPR 2024 | Lightweight learned feature matching | Less semantic than large VFM features | [code](https://github.com/verlab/accelerated_features) citeturn550828search2turn550828search3 |
| High | FoundationPose, CVPR 2024 | Unseen-object 6D pose with CAD or references | Pose is not local contour metrology | [paper](https://openaccess.thecvf.com/content/CVPR2024/), [code](https://github.com/NVlabs/FoundationPose) citeturn179933search0turn179933search1turn179933search3 |
| High | VGGT, CVPR 2025 | Feed-forward multi-view geometry | Accuracy/systematics require task-specific validation | [project](https://vgg-t.github.io/) citeturn550828search5turn550828search6 |
| High | Depth Anything 3, ICLR 2026 | Strong spatially consistent generic geometry | Learned geometry is not calibrated metrology | Peer reviewed citeturn226050search3turn226050search4 |
| High | Surface Edge Explorer, IJRR 2024 | NBV without rigid mesh/voxel assumption | Exploration/reconstruction, not servo metrology | Peer reviewed citeturn360005search2 |
| High | Visual Servoing-Based Active Vision for 3D Reconstruction, RA-L 2026 | Couples continuous NBV and visual control | Reconstruction focus | [DOI](https://doi.org/10.1109/LRA.2025.3641435) citeturn360005search7 |
| Watch | TAPVid-MV, 2026 | Exposes multiview tracking/3-D gap | Preprint | [arXiv](https://arxiv.org/abs/2609.01899) citeturn820781academia10 |
| Watch | IndustrialVLA-Bench, 2026 | Attempts deployment-aware VLA evaluation | Very recent preprint | citeturn388800search7 |
| Watch | CAP-VS, 2026 | Confidence/prediction under neural latency/occlusion | Single recent study; needs replication | [DOI](https://doi.org/10.1109/LRA.2026.3655294) citeturn493991search7 |

Several research communities are particularly relevant. **François Chaumette, Eric Marchand and colleagues in Inria's RAINBOW team** remain central to visual servoing, active vision and visually controlled robotics. The current RAINBOW activity report explicitly includes visual servoing, active perception and manipulation-related perception. citeturn640673search0turn640673search1

In Germany, **DLR's Institute of Robotics and Mechatronics** continues work on robot analysis/control and visual servoing and has a long history of robot-based surface acquisition and quality-assurance cells. **Fraunhofer IPA** is relevant for industrial AI, automated inspection and applied deployment, while **KIT's machine-vision/metrology groups** combine optical measurement, robot-mounted sensing and industrial inspection. These organizations are particularly valuable as comparators because they work at the boundary between academic novelty and industrial metrology. citeturn640673search12turn640673search17turn640673search20turn640673search28turn640673search30

Internationally, the groups around **Google DeepMind** should be followed for TAP/TAPIR/RoboTAP and general robot learning; **Meta AI/Oxford VGG** for DINO, CoTracker and VGGT; **NVIDIA** for FoundationPose and simulation; **ETH/European geometric-vision groups** around Marc Pollefeys, Paul-Edouard Sarlin and related researchers for learned correspondence and 3-D vision; and the **MASt3R/DUSt3R lineage** for dense geometric representation. Their relevance is not that any single stack can be adopted wholesale, but that they are producing the reusable representation, matching and reconstruction primitives most likely to feed an industrial hybrid architecture. citeturn820781search3turn550828search0turn550828search5turn179933search0turn550828academia7

The core venues to follow are ICRA, IROS, RSS, CoRL and IEEE RA-L/T-RO for robotics; CVPR, ICCV and ECCV for perception; IEEE/ASME Transactions on Mechatronics for control/mechatronics; Robotics and Computer-Integrated Manufacturing, CIRP Annals and Journal of Manufacturing Processes for industrial deployment. BOP/R6D workshops are particularly relevant to industrial pose estimation because the benchmark has explicitly moved toward unseen-object and industrial scenarios. citeturn226050search5

## Software, simulation and embedded deployment

For reusable software, **ViSP** remains the most directly relevant visual-servoing library. It implements visual tracking and servoing in C++, is actively maintained and has current ROS 2 packaging. Its GPL-2.0 licensing, however, deserves architectural/legal review before embedding it directly into proprietary product code; it is still extremely useful as a reference implementation and experimental oracle. citeturn120447search0turn120447search2

**Pinocchio** is an excellent component-level fit for kinematics, rigid-body dynamics, Jacobians and derivatives. It is actively maintained, BSD-2 licensed and has C++/Python interfaces, making a thin C ABI or Rust `cxx`/FFI wrapper practical without adopting a large robotics framework. citeturn120447search6turn120447search8

**MoveIt Servo** provides real-time Cartesian/joint servo commands plus collision, singularity and joint-limit handling. Its current ROS package is BSD-3-Clause and maintained. It is highly useful for research integration and comparison, but if the objective is a small, deterministic embedded guidance component, it may impose more ROS architecture than ultimately desired. citeturn120447search3turn120447search4turn120447search5

A compact technology comparison is:

| Component | Main value | Maturity | Licensing / integration | Fit |
|---|---|---|---|---|
| ViSP | IBVS/PBVS/tracking | Very high | GPL-2.0, C++ | Excellent research/reference; license caution |
| Pinocchio | Kinematics/dynamics/Jacobians | Very high | BSD-2, C++/Python | Excellent reusable core |
| MoveIt Servo | Robot-side velocity/pose servoing | High | BSD-3, ROS 2 | Excellent experiments, possibly too heavyweight product-side |
| LightGlue | Learned sparse matching | High research maturity | Apache-2 core; weights vary | Strong |
| XFeat | Lightweight local features | Medium–high | Verify dependency/weight terms before productization | Strong embedded candidate |
| CoTracker3 | Temporal points | High research maturity | PyTorch-oriented | Strong experiment/recovery layer |
| DINOv3 | Dense semantics/correspondence | State of art research | Foundation-model stack | Teacher / low-rate semantic layer |
| SAM 3 | ROI/semantic segmentation/tracking | State of art research | GPU-heavy | Low-rate semantic/recovery layer |
| Isaac Sim | Robot/sensor simulation, SIL/HIL | High | NVIDIA/Omniverse stack | Strong high-fidelity validation |
| Existing `etendue`/`calib-light` | Optical/robot/sensor simulation | Internal, inspected README only | Rust/Blender-oriented | Potentially more controllable for precision research |

NVIDIA currently positions **Isaac Sim** as an open-source reference framework for robot simulation, synthetic data and testing on Omniverse, including software-in-the-loop and hardware-in-the-loop workflows. It is attractive for robot/control integration and realistic scenes, but it is not automatically the best optical metrology simulator; your existing `etendue` and `calib-light` capabilities appear more specialized in camera calibration, BRDF, polarization, blur and radiometry. citeturn120447search10turn120447search11turn500947view0turn500947view1

A **three-level simulation strategy** is particularly appropriate.

| Level | What is simulated | Primary questions | Why it matters |
|---|---|---|---|
| Analytical | Exact camera/curve/surface observations with controlled noise | observability, stability, Jacobian errors, estimator consistency | Fast enough for exhaustive Monte Carlo and regression |
| Fast image synthetic | Rasterized images + robot motion + modest photometric effects | tracking loss, segmentation, contour refinement, latency | Closed-loop perception/control without rendering bottleneck |
| Physically rich | BRDF, illumination, exposure, blur, polarization, sensor noise | domain gap, difficult surfaces, optical design | Sim-to-real and sensor/algorithm co-design |

Level 1 should deliberately vary camera calibration, hand-eye transformation, robot kinematic bias, depth error, timestamps, actuation lag and quantization independently. This is where claims about calibration robustness and control stability should be established. Level 2 should add texture, occlusion, glare, edge contrast, motion blur, frame loss and topology changes. Level 3 should add physically based material/illumination behavior and realistic sensor formation.

The simulation harness should model **latency as a distribution rather than a constant**: exposure duration, sensor readout, transfer, inference, control scheduling, robot-interface transport and controller delay should all be independently timestamped. Jitter and burst frame loss should be first-class perturbations. Similarly, robot errors should include repeatability-like random variation, slowly varying kinematic bias and dynamic tracking error rather than a single Gaussian Cartesian noise source.

Existing benchmarks cover pieces of the problem but not the full loop. BOP now includes industrial/unseen-object pose tasks; TAP-Vid, RoboTAP, TAPVid-3D and TAPVid-MV cover temporal correspondence; MVTec AD remains a standard industrial anomaly dataset with more than 5,000 high-resolution images across 15 categories and pixel-level anomaly labels, although its CC BY-NC-SA licensing prevents straightforward commercial reuse. None of these measures closed-loop path error, orientation error, speed regulation, uncertainty consistency and recovery on an unknown contour. citeturn226050search5turn820781search6turn820781academia10turn226050search6

A new benchmark would therefore be scientifically useful. It should provide synchronized ground truth for camera, robot, curve/surface geometry and commanded motion, and score at least: normal/cross-track error; stand-off error; angular error; along-path speed error; maximum and RMS deviation; tracking-loss probability; time-to-recovery; false recovery; latency/jitter; controller smoothness/jerk; uncertainty calibration; and failure rate under controlled perturbation. It should contain diffuse, specular, weakly textured, low-contrast, curved and partially occluded surfaces. A synthetic benchmark can give exact ground truth that is difficult to obtain physically; a small traceable physical benchmark then tests the domain gap.

For **Verdin i.MX95**, the current evidence supports a multirate architecture but does not support the claim that large foundation models can simply be moved onto the sensor. NXP documents the i.MX95's integrated eIQ Neutron NPU; Toradex provides Torizon support for TensorFlow Lite/LiteRT with the Neutron delegate. Toradex has published a measured MobileNet V1 example in which NPU inference was approximately 1.3 ms versus approximately 16.5–16.7 ms on CPU and 27–46 ms on the GPU path, depending on the demo/configuration. These are **specific MobileNet measurements**, not general NPU throughput guarantees. citeturn450726search0turn450726search3turn450726search4turn450726search6

The current software-path picture is important: Toradex lists TensorFlow Lite/LiteRT support on i.MX95, while ONNX Runtime acceleration remains much less mature. NXP's 2026 guidance states that the supported NPU path is primarily conversion to TensorFlow Lite followed by the Neutron compiler/delegate; ONNX Runtime is essentially a CPU path or experimental integration rather than a production NPU route. citeturn450726search5turn450726search7turn450726search8

I found **no trustworthy public measurements as of December 2, 2026 for DINOv3, SAM 3, CoTracker3, LightGlue or VGGT running on a Verdin i.MX95 NPU**. That is an evidence gap worth preserving rather than replacing with theoretical TOPS arithmetic.

A realistic embedded architecture is consequently:

\[
\text{semantic model (slow)} \rightarrow
\text{ROI/task hypothesis} \rightarrow
\text{compact tracker/geometric estimator (fast)}
\rightarrow
\text{robot controller (faster)}
\]

with asynchronous timestamps and explicit confidence. The expensive semantic layer may run only when the object enters the scene, when topology changes, periodically for drift detection, or after tracking failure. Between those events, classical edge/curve tracking, optical flow, lightweight learned features or a distilled detector can maintain the task state. Distillation from DINO/SAM into a task-specific small CNN is more plausible on this hardware than attempting to execute the teacher itself at servo rate.

Quantization should be treated empirically. INT8 is attractive because the NPU is designed for quantized workloads, but localization networks can lose boundary precision when activations or coordinate heads are aggressively quantized. The validation metric should therefore be *task-space localization error*, not only classification accuracy or segmentation IoU. Similarly, memory bandwidth and preprocessing can dominate latency even when nominal neural inference is fast; end-to-end sensor-to-command latency must be measured with timestamps.

## Industrial applications and competitive landscape

The commercial precedent for visual robot guidance is strongest in **welding seam tracking**. SERVO-ROBOT markets laser-vision seam tracking and adaptive process control for complex seams and reflective materials; Scansonic provides optical seam-tracking sensors for arc and laser applications; KUKA's SeamTech integrates triangulation sensors from multiple vendors and performs real-time path correction over the robot interface. These systems demonstrate that industrial customers will buy closed-loop vision guidance when the sensing problem is narrowly defined and reliability is measurable. citeturn312221search0turn312221search1turn312221search2turn312221search3

The same architecture transfers to non-contact inspection:

| Application | Core customer requirement | Current limitation | Opportunity |
|---|---|---|---|
| Weld inspection | stay centered/oriented despite seam variation | task-specific sensor geometry | semantic seam identification + precision local tracking |
| Adhesive/sealant inspection | follow deposited bead at known stand-off | changing appearance/occlusion | robust bead + substrate geometry fusion |
| Robotic dispensing | maintain nozzle pose relative to varying edge/seam | teaching/CAD dependence | automatic local path adaptation |
| Optical metrology | stable incidence/focus/sampling | robot absolute accuracy and path setup | visual feedback + uncertainty-aware viewpoint control |
| Edge inspection | complete coverage of variable perimeter | contour onboarding | unknown-part contour reconstruction |
| Polishing/grinding/deburring | geometry + force/process regulation | contact dynamics | visual geometry as outer loop; force control inner loop |
| High-mix inspection | low programming cost | expensive per-part setup | semantic-to-metric task transfer |
| Surface scanning | coverage + optical quality | CAD/view-planning reliance | active inspection based on expected information gain |

Cognex markets 3-D vision for inspection, measurement and robot guidance; Hexagon's robot-based metrology offerings combine robot motion with laser scanning and, in some configurations, an external tracker so that metrology accuracy does not depend solely on robot absolute pose. Hexagon's 2026 software also emphasizes automatic path planning for ABB, KUKA and FANUC systems. These offerings show that customers value automated path creation and robot-independent metrology, but they remain predominantly CAD/model-centered rather than “unknown-part” systems. citeturn312221search4turn312221search5turn312221search7turn312221search8turn312221search9

Actual market activity is more useful here than generic “AI robotics CAGR” forecasts. IFR reports that the worldwide operational stock of industrial robots passed five million. Germany installed just under 25,000 robots in 2025, down approximately 8% year over year, while retaining roughly 41% of EU installations; in 2024 Germany installed 26,982 units, with automotive installations falling sharply. This indicates a large installed automation base but also a cost-conscious automotive market rather than an environment where new perception technology will be purchased merely for novelty. citeturn671344search0turn671344search1

North American machine-vision activity was healthier in 2026: the Association for Advancing Automation reported Q3 transactions up 11.9% year over year and first-nine-month transactions up 9.2%, with systems growing faster than components. This is transaction growth, not a market-size forecast. citeturn671344search4

The purchasing criteria implied by mature industrial systems are therefore likely to be: measurable reduction in teaching/integration time; compatibility with existing robot controllers; repeatable traceable accuracy; robustness against surface/material variation; predictable cycle-time effect; failure detection rather than silent degradation; maintainability by plant staff; and an ROI that does not require replacing the existing automation stack. This is partly an inference from the cited commercial product architectures and automation market conditions rather than a direct survey result. citeturn312221search3turn312221search7turn671344search1

A technically important alternative to challenge the initial premise is that **unknown geometry does not always need to be solved online**. For many high-mix applications, a fast pre-scan can construct a local model first, followed by deterministic execution. That “scan → reconstruct → plan → servo correct” pipeline may be more robust and easier to validate than continuously discovering geometry while moving. Online contour following becomes most valuable when the part moves, deforms, varies between instances, or the required optical viewpoint depends on newly observed geometry. A research program should compare these architectures rather than assume fully simultaneous perception/control is always superior.

Another alternative is to use **structured illumination or laser triangulation wherever appearance makes passive vision unnecessarily hard**. The commercial welding market is a strong reminder that controlled sensing can dominate sophisticated inference when accuracy and reliability matter. Learned perception should be added where it reduces setup burden or resolves ambiguity, not where it merely replaces a well-conditioned physical measurement. citeturn312221search0turn312221search2

Patent activity illustrates that the basic concept of visual seam correction is old. US 4,812,614 and related late-1980s patents already describe machine-vision seam tracking and taught-path correction; US 4,833,381 describes laser-stripe triangulation, 6-DOF seam estimation and real-time robot control. More recent filings cover laser/visible-light fusion and automated contour-program generation. US 2024/0042605 A1, for example, concerns automatically programming a robot to follow an object's contours using a robot-mounted perception sensor; US 2024/0048848 A1 concerns path planning for a movable inspection camera over a surface. citeturn995608search1turn995608search3turn995608search0turn995608search8turn995608search19

Representative patent links—not an exhaustive search and **not a freedom-to-operate opinion**—are [US4812614A](https://patents.google.com/patent/US4812614A), [US4833381A](https://patents.google.com/patent/US4833381A), [US20240042605A1](https://patents.google.com/patent/US20240042605A1), and [US20240048848A1](https://patents.google.com/patent/US20240048848A1). The breadth and age of the seam-tracking prior art suggest that defensible novelty is more likely to lie in **unknown-object semantic transfer, uncertainty-aware geometry/control, active optical inspection, benchmark methodology, or a specific high-precision hybrid architecture** than in the broad concept “use camera feedback to correct a robot path.” citeturn995608search3turn995608search8turn995608search19

## Fit with the existing technological ecosystem

I inspected the publicly accessible GitHub repository pages and README-level documentation for the repositories listed in the prompt. I did **not** clone, compile, execute tests, benchmark numerical performance, inspect private branches or independently verify README claims. The following distinction between “inspected” and “described” matters because a README capability is not equivalent to a validated production component.

**`etendue`** is already close to the simulation foundation this research direction needs. Its public documentation describes camera/laser sensor and robot-cell modeling, UR5e/ABB IRB1200/igus ReBeL kinematics, jerk-limited robot motion and singularity checks, exact camera/hand-eye/laser-plane ground truth, Blender-generated synthetic imagery mapped through the camera model, calibration experiments with predicted uncertainty and pose planning based on predicted measurement error. That is unusually well aligned with simulation-driven visual guidance. [Repository](https://github.com/VitalyVorobyev/etendue) citeturn500947view0

**`calib-light`** adds radiometric and optical realism: its public README describes LED geometry, spectrum/wavelength, polarization, lenses, apertures, Scheimpflug geometry and integration with real target detectors. Its reported numerical examples should be treated as repository self-evaluation rather than independent benchmarks. [Repository](https://github.com/VitalyVorobyev/calib-light) citeturn500947view1

**`calibration-rs`** covers an important part of the uncertainty chain already: intrinsics/distortion, multicamera extrinsics, eye-in-hand and eye-to-hand calibration, laser-plane calibration and joint bundle-adjustment-style optimization, with Rust, Python and GUI access according to the README. [Repository](https://github.com/VitalyVorobyev/calibration-rs) citeturn500947view2

**`calib-targets-rs`** provides reusable calibration-target detection—including chessboard, ChArUco and additional board types—with Rust/Python/WASM/C ABI interfaces. [Repository](https://github.com/VitalyVorobyev/calib-targets-rs) citeturn534573view0

**`ringgrid`** is particularly relevant to the proposed precision philosophy: the public documentation describes subpixel ellipse localization, projective correction and optional photometric-center refinement, exposed to Rust, Python, C/C++ and WASM. [Repository](https://github.com/VitalyVorobyev/ringgrid) citeturn534573view1

**`vision-metrology`** appears to contain much of the classical measurement layer that generic robotics stacks lack: subpixel calipers, robust fitting, contour graphs, bead tracking, registration and laser-stripe extraction, implemented in pure Rust according to its README. [Repository](https://github.com/VitalyVorobyev/vision-metrology) citeturn500947view3

**`lab-ui`** supplies visual research tooling—image inspection/measurement interfaces, 2-D overlays/editors, charts and three.js robot-cell visualization—which is useful for experiment diagnostics and failure analysis rather than merely product UI. [Repository](https://github.com/VitalyVorobyev/lab-ui) citeturn534573view2

The reusable/missing capability map is consequently:

| Capability | Existing evidence | Gap for `vision-guidance` |
|---|---|---|
| Camera/intrinsic/hand-eye calibration | Strong | Runtime calibration-health monitoring |
| Calibration uncertainty | Strong | Propagation into task geometry/control |
| Optical/radiometric simulation | Strong | Closed-loop temporal/sensor pipeline |
| Robot kinematics/scene simulation | Strong | Dynamic controller/actuator/interface models |
| Subpixel feature extraction | Strong | Stateful unknown-contour association |
| Classical contours/calipers/registration | Strong | Semantic initialization and recovery |
| Laser geometry | Strong | Fusion with learned/global perception |
| UI/visualization | Strong | Closed-loop experiment dashboards/trace replay |
| Learned feature inference | Not evident from inspected READMEs | Runtime abstraction, model conversion, embedding/tracking |
| Visual servo control | Not evident | IBVS/PBVS/hybrid controller primitives |
| Latency-aware state estimation | Not evident | Timestamped filtering/prediction |
| 3-D curve/surface task representation | Partial geometry foundations | Explicit task frames, offset paths, continuity |
| Active perception | Some pose-planning foundations | Online information/uncertainty-based view selection |
| Recovery/supervision | Not evident | Hierarchical tracking/relocalization state machine |
| Closed-loop benchmarks | Simulation pieces exist | Reproducible guidance benchmark and regression suite |

This suggests a useful architectural principle for the planned **`vision-guidance`** workspace: it should be an *integration and experimentation layer around task-relative perception and control*, not a second calibration library, second metrology library or second optical simulator. Existing assets already cover those domains unusually well.

There is also a strong case **not to reimplement mature external mathematical components**. Pinocchio can supply kinematic/dynamic machinery; ViSP can act as a reference for visual-servo formulations; LightGlue/XFeat can provide learned matching; foundation-model implementations should be treated as external model adapters. The novel value lies in combining these with your metric and simulation infrastructure while maintaining deterministic, inspectable interfaces.

The team's background in optical design gives it a further advantage that is easy to understate: most current foundation-model research treats the camera as a fixed generic image source. An industrial system can instead jointly choose optics, illumination, exposure, polarization, camera pose and algorithm. That makes **simulation-driven optical/control co-design** a credible research direction, not just an implementation detail.

## Ranked research opportunities, experiments and reading programme

The opportunity ranking below separates **scientific novelty** from **industrial value**. Scores are qualitative, 1–5, with higher “risk” meaning greater technical uncertainty.

| Rank | Research direction | Novelty | Industrial value | Feasibility | Fit with existing expertise | Risk | Horizon |
|---:|---|---:|---:|---:|---:|---:|---|
| 1 | Hybrid neural-to-subpixel contour following of unknown parts | 5 | 5 | 4 | 5 | 3 | Near/medium |
| 2 | Uncertainty-aware visual guidance with calibrated geometry | 4 | 5 | 4 | 5 | 3 | Near/medium |
| 3 | Multirate semantic/global + geometric/local feedback | 4 | 5 | 5 | 5 | 2 | Near |
| 4 | Semantic-to-metric task transfer between part variants | 5 | 5 | 3 | 4 | 4 | Medium/long |
| 5 | Robust visual servoing under calibration/latency error | 4 | 4 | 5 | 5 | 2 | Near |
| 6 | Active optical inspection driven by uncertainty | 5 | 4 | 3 | 5 | 4 | Medium |
| 7 | Simulation-driven optical/algorithm/control co-design | 5 | 4 | 4 | 5 | 3 | Medium |
| 8 | Embedded teacher→student perception on i.MX95 | 4 | 4 | 3 | 5 | 3 | Near/medium |
| 9 | Automatic local trajectory adaptation to varying surfaces | 4 | 5 | 4 | 5 | 3 | Medium |
| 10 | VLA-supervised industrial inspection | 4 | 3 | 2 | 3 | 5 | Long |

**Highest-priority hypothesis: a foundation model should choose the feature; a metrology algorithm should measure it.** A concrete experiment is to present previously unseen manufactured parts with ambiguous edges. Compare four pipelines: pure classical ROI/edge detection; SAM/DINO boundary directly; DINO/SAM ROI followed by subpixel classical refinement; and learned correspondence followed by geometry-constrained subpixel refinement. Measure normal localization error against traceable ground truth, failure rate under surface/lighting variation, and compute latency. The expected hypothesis is that the hybrid pipeline will dominate direct neural boundaries in precision while significantly outperforming classical-only initialization in generalization. That is testable and publishable regardless of whether the hypothesis succeeds.

**Second: make uncertainty observable in the control loop.** Simulate and then physically perturb intrinsic calibration, hand-eye calibration, local edge SNR, depth and robot pose. Compare nominal feedback, heuristic confidence gating and covariance-aware feedback. Evaluate actual error against predicted confidence and ask whether the controller slows, reorients or stops when the geometry is genuinely unobservable. The novelty is not covariance propagation by itself; it is closing the loop from optical measurement uncertainty to robot trajectory behavior.

**Third: explicitly validate the multirate architecture.** Run a slow semantic/relocalization process asynchronously while a lightweight local tracker and subpixel estimator operate at the highest sustainable camera rate. Introduce artificial 20–200-ms semantic delays, dropped frames and false segmentations. The controller should remain stable because semantic inference does not directly command the robot; instead it proposes or reinitializes state that must pass geometric consistency checks. This experiment directly tests the architectural thesis of the entire research program.

**Fourth: semantic-to-metric task transfer is the strongest long-term differentiator.** Teach the system on one object: “follow the upper outer edge of this flange at 20 mm stand-off with camera axis 25° from the surface normal.” On unseen part variants, a DINO-family representation or newer dense correspondence model should propose corresponding semantic regions; local geometric inference must convert that proposal into a continuous metric curve and surface frame. Success should be measured by task-relative geometry, not mask overlap. No current foundation-model benchmark adequately captures this transition.

**Fifth: compare passive following against active perception.** On shiny/curved objects, allow the robot to alter sensor pose slightly while maintaining the process constraint. Optimize a cost combining expected geometric covariance, focus/incidence constraints, path deviation and motion time. Compare fixed-view, heuristic view-control and information-driven view-control. Recent active-vision results show the viability of integrating view selection and visual servoing, but precision optical inspection remains comparatively open. citeturn360005search0turn360005search3turn360005search7turn360005search8

**Sixth: evaluate learned 3-D only where it can add value.** Compare stereo/laser/local surface fitting, VGGT/Depth Anything 3 priors and their fusion on weakly textured or partially observed parts. The important result may be negative: if calibrated triangulation dominates everywhere relevant, learned depth should remain a global/recovery cue rather than enter the metric loop. Negative evidence of this kind would prevent substantial architectural over-complexity.

**Seventh: use i.MX95 as a distillation target, not a foundation-model target.** Choose a narrow task such as relevant-edge ROI detection or “tracking confidence / reacquire” classification. Generate labels from a larger DINO/SAM teacher and synthetic scenes, train a compact student, quantize to INT8 and measure *end-to-end task-space error and latency* on the Verdin. The Toradex MobileNet measurements make this direction plausible, but they do not establish that your chosen model will meet its deadline. citeturn450726search3turn450726search4

The main scientific risks are equally clear. **Visual foundation features can be semantically stable while geometrically biased.** Segmentation can fail gracefully in IoU while moving an edge enough to violate inspection tolerances. Temporal trackers can retain identity while drifting spatially. Pose estimators can report a plausible object transform that is locally wrong at the seam. Neural confidence is generally not calibrated task-space covariance. Monocular depth can have coherent systematic scale or shape error that a controller will faithfully follow. Robot motion can make perception worse through blur or unfavorable illumination. Any program that ignores these failure modes risks producing a visually impressive demonstration that is not an industrial measurement system.

The most important unresolved research questions are therefore:

- How can semantic correspondence be converted into **traceable local metric geometry** without requiring a complete CAD model?
- How should uncertainty from calibration, learned perception, local fitting and robot pose be represented jointly and used by the controller?
- What observability conditions guarantee that a local edge/surface-following task is recoverable from the selected camera geometry?
- How can a system distinguish gradual visual drift from real part geometry change?
- Can active viewpoint control improve measurement information without violating the primary process path?
- Which foundation-model knowledge can be distilled into tiny task-specific models without losing cross-part generalization?
- What benchmark would reveal industrially meaningful failure modes that current segmentation, pose and tracking metrics hide?

A prioritized learning programme for an experienced industrial R&D team should proceed in four passes rather than by technology fashion.

**First pass — visual-servo fundamentals.** Read Chaumette & Hutchinson Parts I and II, then the 2025/26 T-Mech review. Implement and simulate point/line IBVS, PBVS and hybrid task functions with deliberately wrong depth and hand-eye calibration. The objective is to internalize interaction matrices, singularities and convergence rather than adopt a library blindly. citeturn144599search0turn144599search2turn144599search7

**Second pass — modern correspondence rather than generic “AI.”** Study DINOv2/DINOv3, LightGlue/XFeat and TAPIR/CoTracker3. Test the representations on your own industrial imagery before investigating VLA systems. The key questions are correspondence stability, geometric verification, drift and failure detection. citeturn841766search0turn841766search2turn550828search0turn550828search2turn820781search3turn820781search2

**Third pass — novel-object geometry and active perception.** Study FoundationPose/SAM-6D/Any6D, VGGT/Depth Anything 3 and current NBV work. Evaluate them as initialization and recovery mechanisms against calibrated stereo/laser baselines. citeturn179933search3turn179933search7turn179933search9turn550828search5turn226050search3turn360005search7

**Fourth pass — robot learning and VLA only after the metric loop works.** OpenVLA, π0 and Gemini Robotics are worth understanding because they indicate where flexible task specification is heading. Their most plausible near-term role in this program is to select operations, interpret demonstrations or invoke recovery behaviors—not to replace the inner visual-servo controller. citeturn388800search0turn388800search2turn388800search6

**Reference and implementation links.** Core sources used above include [Chaumette & Hutchinson Part I](https://doi.org/10.1109/MRA.2006.250573), [Part II](https://doi.org/10.1109/MRA.2007.339609), [2025/26 visual-servo review](https://doi.org/10.1109/TMECH.2025.3605943), [Fast Predictive Visual Servoing](https://doi.org/10.1016/j.conengprac.2023.105521), [DINOv2](https://github.com/facebookresearch/dinov2), [DINOv3](https://github.com/facebookresearch/dinov3), [SAM 2](https://ai.meta.com/sam2/), [TAPNet/TAPIR](https://github.com/google-deepmind/tapnet), [CoTracker](https://github.com/facebookresearch/co-tracker), [LightGlue](https://github.com/cvg/LightGlue), [XFeat](https://github.com/verlab/accelerated_features), [FoundationPose](https://github.com/NVlabs/FoundationPose), [VGGT](https://vgg-t.github.io/), [ViSP](https://github.com/lagadic/visp), [Pinocchio](https://github.com/stack-of-tasks/pinocchio), and [MoveIt Servo](https://moveit.picknik.ai/). The 2026 TAPVid-MV preprint is [arXiv:2609.01899](https://arxiv.org/abs/2609.01899). citeturn144599search0turn144599search2turn493991search3turn841766search0turn820781search6turn550828search1turn179933search1turn120447search0turn120447search6turn120447search3

The overall strategic recommendation is to define the research direction as **precision intelligent visual guidance**, not generic robot learning. Its scientific thesis would be that modern learned perception can make previously brittle industrial visual tasks *semantic, transferable and recoverable*, while calibrated geometry, optical modeling, uncertainty estimation and deterministic control preserve the precision and predictability required in manufacturing. The proposed unknown-part contour-following demonstrator is an excellent test because it forces every important issue into one measurable loop: semantic task definition, correspondence, subpixel geometry, 3-D reconstruction, calibration, uncertainty, latency, control stability, trajectory smoothness, recovery and embedded execution. Current commercial systems solve important subsets of this problem; current foundation models solve different subsets. The technically distinctive opportunity lies in joining those subsets without weakening either.
