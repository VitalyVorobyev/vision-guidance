# Classical perception

> **Not yet written.** This page states the planned scope only.

This chapter will explain how the project turns a grey-level image into geometry
without learned models: global thresholding (Otsu) and boundary extraction to find a
part, line-segment detection for straight edges, sub-pixel edge localisation along
search lines (the two-pass `EdgeTracker`), lifting image measurements to the table
plane, and registering a measured outline to a nominal shape to obtain a part pose
(the measurement that chapters 4 and 5 already use). It will state what each step
assumes about contrast, background and shape, and where each fails.

It will draw on:

- `crates/vg-perception/src/external.rs` (`extract_line_lsd`, `extract_unknown_contour`)
- `crates/vg-perception/src/eye_in_hand.rs` (`track_local_edge`)
- `crates/vg-perception/src/part_pose.rs` (`measure_part_pose`)
- the pinned `vision-metrology` library, reached only through `vg_core::bridge`
- `docs/dev/adr/0004-fast-image-synthesis-and-metrology-pipeline.md`
- scenarios `e1_external_line_open_loop`, `e2_unknown_contour_suite`, `e2_hybrid_textured_ablation`
