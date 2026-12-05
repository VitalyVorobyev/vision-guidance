# Learned perception

> **Not yet written.** This page states the planned scope only.

**No learned model has been run in this project.** The code contains an interface
for a coarse region prior that a segmentation or foundation model could supply, and
three providers behind it, none of them learned: a classical threshold, a perturbed
copy of the simulation's ground truth (used to study how good a prior must be), and a
prior read from a frozen file. The optional Python sidecar implements only a NumPy
threshold baseline and answers "not implemented" for every model name. This chapter
will describe that interface, the coarse-prior-to-sub-pixel refinement that follows
it, and the published methods that are candidates for the prior, with the evidence
that would be needed before any of them is claimed to work here.

It will draw on:

- `crates/vg-perception/src/prior.rs`
- `ml/README.md` and `ml/vg_ml/`
- `docs/research.md` (literature survey with links)
- scenarios `e2_hybrid_textured_ablation`, `e6_prior_guided_acquisition_moved`, `e6_prior_guided_acquisition_scaled`
