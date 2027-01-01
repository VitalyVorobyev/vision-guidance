# Learned proposers: pose, depth, correspondence, regions

A learned model may propose a region, a correspondence, a depth map or an initial pose. Classical refinement with a checked residual measures.

**How each source was read.** *Text*: numbers taken from the full text, which was searched and not read end to end. *Page*: a model card, repository or leaderboard. *Search*: a search summary only; treat the number as unverified. No model on this page was run here.

## What this repository has already measured

On 48 held-out synthetic scenes ([learned vision track](../../research/learned-vision-track.md)):

- **With a teach image, the classical method wins.** Outline matching fails on 0 of 48 scenes, the learned methods on 9 to 27.
- **With one click on an unseen shape, the click model wins.** SAM 3 fails on 3 of 48 and SAM 2.1 tiny on 5. Thresholding with the same click fails on 23.

So a new proposer must beat outline matching wherever a teach image or CAD model exists.

## Candidates

| Model | Needs → returns | Licence: code / weights | Reported accuracy | Latency | Read |
|---|---|---|---|---|---|
| [FoundationPose](https://arxiv.org/abs/2312.08344) | RGB-D, CAD, box → pose | non-commercial; the [NVIDIA TAO build](https://catalog.ngc.nvidia.com/orgs/nvidia/teams/tao/models/foundationpose) states commercial use | AP 0.495 on [BOP-Industrial](https://bop.felk.cvut.cz/leaderboards/pose-detection-unseen-bop24/bop-industrial/) | [0.89 fps AGX Orin, 5 fps RTX 5090](https://nvidia-isaac-ros.github.io/performance/index.html) | Page |
| [3PT](https://openaccess.thecvf.com/content/CVPR2026/html/Kalra_3D-Object_Perception_Transformer_3PT_CVPR_2026_paper.html) | calibrated RGB views, CAD → pose | no release found | AP 0.916 (entry 3PTv2), same leaderboard | 19.8 s per image, hardware not stated | Page |
| [AlignPose](https://arxiv.org/abs/2512.20538) | calibrated RGB views, CAD, candidate poses → pose | repository without a licence | AP 0.744, same leaderboard | 0.56 s per refinement, L40S | Text |
| [Fast-FoundationStereo](https://arxiv.org/abs/2512.11130) | rectified pair → disparity | research only; a separate [commercial checkpoint](https://huggingface.co/nvidia/c-fast-foundationstereo) | error above 2 px: 2.12 % Middlebury-Q, 6.61 % Booster-Q | 49 ms, 21 ms with TensorRT, RTX 3090 | Text |
| [LingBot-Depth](https://arxiv.org/abs/2601.17895) | RGB-D → completed depth | Apache-2.0 / Apache-2.0 | steel-cup grasps 17/20, raw depth 13/20 | not reported | Text |
| [RoMa v2](https://arxiv.org/abs/2511.15706) | image pair → dense matches, 2×2 precision per pixel | MIT, its DINOv3 part under Meta's licence / weights not checked | within 1 px: 45.5 % ScanNet++, 79.6 % MegaDepth | 30.9 pairs/s, H200, batch 8 | Text |
| [RaCo](https://arxiv.org/abs/2602.15755) | RGB → keypoints with covariance | Apache-2.0 / not checked | covariance slope 0.94 (ideal 1) | 4.8 ms, hardware not noted | Text |
| [RF-DETR-Seg](https://arxiv.org/abs/2511.09554) | RGB → instance masks, trained per part | Apache-2.0 / Apache-2.0 | 40.3 to 45.3 mask AP on COCO (N to M) | 3.4 to 5.9 ms, hardware not checked | Page |
| [CAD-prompted SAM 3](https://arxiv.org/abs/2602.20551) | RGB, CAD → masks | no release found | F1 0.61 ITODD, 0.33 T-LESS | not checked | Text |

AP is not an error in millimetres.

## Reading

**Pose.** The leading BOP-Industrial entries use several calibrated RGB views; a camera on the wrist can collect such views. AlignPose assumes accurate extrinsics and does not test errors in them. [XYZ-IBD](https://arxiv.org/abs/2506.00599) has reflective metal parts, but its labels carry about 1 mm error, so it cannot support a sub-millimetre claim (*text*).

**Depth.** In [Pickalo](https://arxiv.org/abs/2604.04690), a bin-picking cell with a low-cost stereo camera, learned stereo kept grasp success at 96.3 % after 30 minutes; the camera's own depth gave 88.5 % (*text*). Grasp success is not depth accuracy. The Fast-FoundationStereo figures belong to the research model; none were found for the commercial checkpoint. Completed depth is a guess where the sensor returned nothing and must never count as a measurement. Monocular depth (Depth Anything V2) had a 26 mm mean error on XYZ-IBD. Of its successor, [Depth Anything 3](https://arxiv.org/abs/2511.10647), only the Small, Base and Metric-Large weights are Apache-2.0 (*page*).

**Correspondence.** More than half of RoMa v2's matches miss by over 1 px on ScanNet++. It can find the basin of convergence, not replace subpixel refinement. [TAPNext++](https://arxiv.org/abs/2604.10582) (Apache-2.0) is the point tracker to watch (*search*).

**Regions.** A [domain-randomisation study](https://arxiv.org/abs/2506.07539) reached 96.4 % mAP@50 on real images from synthetic training alone (*text*).

**Cell setup.** [MapAnything](https://arxiv.org/abs/2509.13414) offers an Apache-2.0 checkpoint. [Calib3R](https://arxiv.org/abs/2509.08813) reports 4.2 to 11.3 mm hand-eye error over 25 poses (*text*). Its target-based baselines are unusually poor (Tsai 26 mm). Such methods can initialise a calibration, not replace it.

## Verdicts

- **Adopt as proposer, subject to the experiments below:** Fast-FoundationStereo (commercial checkpoint), RF-DETR-Seg, FoundationPose (TAO build), RoMa v2.
- **Watch:** 3PT, AlignPose, LingBot-Depth, Depth Anything 3, RaCo, TAPNext++, CAD-prompted SAM 3, MapAnything, Calib3R.
- **Skip:** [S2M2](https://arxiv.org/abs/2507.13229) stereo, whose code and weights are non-commercial (*page*).

Licence entries are a reading of repositories and cards, not legal advice.

## Deciding experiments

Common rules: the proposer and its baseline feed the same classical refinement with the same settings. Settings, sample size and gate are frozen before the held-out run. "Fewer failures" means significant in an exact sign test on paired scenes. Rendered images can reject a candidate; adoption needs recorded real images.

| Proposer | Hypothesis | Baseline | Data | Metric | Adopt if |
|---|---|---|---|---|---|
| Fast-FoundationStereo | covers bare metal where classical stereo leaves holes | semi-global matching | machined parts, bare, then matte-sprayed as reference | valid area; 95th percentile depth error | coverage rises and the error after refinement does not |
| RF-DETR-Seg | separates touching and overlapping parts | outline matching with the same CAD model | bins of mixed parts; training on synthetic images only | failures; boundary error after refinement | significantly fewer failures, boundary error no worse |
| FoundationPose | starts refinement in the right basin more often | classical 3D matching from the same depth and CAD | single parts and clutter, including symmetric parts | convergence rate; wrong poses accepted; time | convergence rises and wrong accepted poses do not |
| RoMa v2 | re-acquires low-texture parts from far offsets | AKAZE and LightGlue matches | teach-and-repeat pairs, 50 to 250 mm offsets | convergence rate; residuals normalised by predicted covariance | significantly more convergence; covariance usable after one fitted scale |
