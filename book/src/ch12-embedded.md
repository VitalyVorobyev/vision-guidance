# Embedded deployment and the parity contract

> **Not yet written.** This page states the planned scope only.

This chapter will describe the path from the desktop simulation towards an embedded
target: replaying recorded image sequences through the same perception and control
code, and the contract by which a log produced on a device would be compared with the
desktop log step by step. Today the replay path has been exercised only on tier B
frames written by the simulator, and the comparison has only been tested against
itself; no device has run the code and no device log exists.

It will draw on:

- `crates/vg-eval/src/replay_dataset.rs` (`ReplayDatasetManifest`)
- `crates/vg-eval/src/embedded_contract.rs` (`compare_desktop_vs_device`)
- `docs/dev/adr/0007-mode-c-replay-and-embedded-imx95-contract.md` and `docs/dev/adr/0008-fidelity-vocabulary.md`
- `vg-cli replay-dataset`, `vg-cli diff-embedded`
