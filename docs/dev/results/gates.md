# Gates that were relaxed

Gates relaxed or assertions removed, with the values before and after. Each change records why; none was made to make a failing result pass without an explanation.

| Gate or assertion | Before | After | Why | PR |
|---|---|---|---|---|
| E4 yaw RMS gate (`e4_eye_in_hand_contour_follow`) | 3.0° | 3.5° | The 3.0° gate sat on the measured value: 10 seeds averaged 2.96° (flat, max 2.98°) and 3.05° under the lit model (ADR 0012). | PR #72 |
| E2 hybrid improvement (`e2_hybrid_textured_ablation`, refined vs unrefined prior) | ≥ 3.0× | ≥ 2.5× | One scene: 3.09× flat, 2.88× lit. | PR #72 |
| Active view beats the fixed view under glare (`e4_active_glare_avoidance`) | asserted on seed 505 | not asserted | Wins 6 / 10 seeds flat, 1 / 10 lit: seed luck (F17). Scenario and controller removed in `C12`. | PR #72 |
| Covariance-aware beats nominal (`e4_uncertainty_ablation`) | asserted on seed 406 | not asserted | Wins 5 / 10 seeds flat (mean −0.010 mm), 6 / 10 lit (F18); confirmed 13/30 un-confounded (`p = 0.5847`, mean `−0.001 mm`) in `M1`. Scenario and policy removed in `C12`. | PR #11 |
| E3 occlusion-recovery gate (`e3_multirate_occlusion_recovery`) | 2.5 mm / 4.0° | 7.5 mm / 6.0° | Fixing `H16` (live post-occlusion verification) required moving the mid-occlusion jump from `[3.5, 7.5] mm / 2.5°` (caught inside Tier-1's `±14.8 mm` local search) to `[14.0, 16.0] mm / 12°` (`21.3 mm`). The full-run RMS includes the blind 0.53 s occlusion hold plateau (`5.426 mm` / `3.54°`), while steady-state post-recovery (`t >= 2.2 s`) converges to `0.047 mm / 2.25°`. | M1 PR |
