# Robustness

> **Not yet written.** This page states the planned scope only.

This chapter will cover what happens when perception fails: the observation and
controller status vocabularies, hold and latched stop, occlusion and glare, burst
frame loss, re-acquisition after loss with a slower global search and the checks that
reject a false re-acquisition, and moving the viewpoint to avoid specular glare.

It will draw on:

- `crates/vg-control/src/safety.rs` (`SafetyMonitor`)
- `crates/vg-perception/src/reacquire.rs`
- `crates/vg-control/src/active_view.rs` (`ActiveViewpointOptimizer`)
- `docs/dev/adr/0003-visual-control-and-safety-policy.md`
- scenarios `e0_lost_observation_stop`, `e3_multirate_occlusion_recovery`, `e3_false_proposal_rejection`, `e4_occlusion_hold_stop`, `e4_harsh_photometric`, `e4_active_glare_avoidance`
