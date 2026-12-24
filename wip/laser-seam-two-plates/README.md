# Work in progress: a groove between two raised plates

Not part of the program, not built and not tested by CI. Remove this folder before the branch is merged.

**Open:** two raised plates of about the same height, one on each side of a groove, give a seam point that is as wrong in height as the plates are high, and up to 3.8 mm to the side, without a sign (239 of 250 clean profiles of an independent test).

- `attack.rs`: test with random surfaces beside a groove. Paste it with `ad_head.rs` at the end of `mod tests` in `crates/vg-perception/src/laser3d.rs` and run `RN=250 ROUT=<file> cargo test --release -p vg-perception --lib -- reviewer_attack`. `an.py` evaluates the output, `focus.rs` is a narrower test.
- `final.sh`, `fin_sum.py`, `bounds.py`: the last test with new seeds and its evaluation by the conditions in `docs/dev/results/laser-seam.md`. **It has not been run, and seeds from 90000 are unused.** The programs for it are not built.

In the scripts WORK stands for a folder for results and REPO for the checkout. Set them first.
