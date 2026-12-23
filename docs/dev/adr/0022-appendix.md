# ADR 0022, appendix: numbers and checks

Belongs to [ADR 0022](0022-tool-point.md). All numbers are calculated unless marked as measured. "Second ABB cell" is `irb1200-other-cameras`: wrist camera 55 mm beside the tool axis, 30 mm in front of the tool link, tilted by 9° towards the axis, 720 × 540 px, focal length 870 px. Pixels include the lens distortion of the file.

## What the camera sees

| Tip in front of the tool link | Pixel row (of 540) | Distance from the camera | Laser line ahead of the tip |
|---:|---:|---:|---:|
| 150 mm | 508.0 | 127 mm | 174 mm |
| 300 mm | 304.1 | 275 mm | 70 mm |
| 390 mm | 261.1 | 364 mm | 8.1 mm |
| 410 mm | 254.3 | 384 mm | −5.8 mm: refused |

- A wrong table height moves the measured edge sideways by the camera's offset divided by its height: 55 / 350 = 0.16 mm per mm, with 100 mm of offset 0.29.
- An angle error of the tool link counts with the length of the tool: 1° over 390 mm is 6.8 mm.

## A camera that is turned about its own axis

The built-in cell with the wrist camera turned about its optical axis, all 52 presets, one run each (measured, 2026-12-23):

| Turned by | Presets that fail and pass without the turn | `e1_external_line_open_loop`, yaw RMS (limit 1.5°) | `e4_eye_in_hand_contour_follow`, yaw RMS (limit 3.5°) |
|---:|---:|---:|---:|
| 0° | | 0.00° | 3.04° |
| 2° | 13 | 2.00° | 5.01° |
| 90° | 16 | 90.00° | 92.96° |

All of them are contour runs. The position error stays, within 0.02 mm, because the camera is still on the tool axis. No result of the laser, pose reach and part following changes. A tool link that is turned about its `Z` has the same effect (measured by the independent review).

## Speed of the camera

On a panel with a radius of 280 mm, camera 350 mm above the tip, feed 32 mm/s:

| Panel | Camera |
|---|---:|
| convex | 32 · (280 + 350) / 280 = 72 mm/s |
| flat | 32 mm/s |
| concave | 32 · (280 − 350) / 280 = −8 mm/s, backwards |

The speed of any point on the arm is `v = v_tip + ω × r`, with `r` from the tip to that point. A factor on the feed does not do, because the sign changes.

## No look-ahead for contours

A look-ahead measures the edge some way in front of the tip, for a tool that hides it. It needs answers that nobody has yet:

- **Corners.** On an edge with a radius of 60 mm, the point 100 mm ahead lies 66 mm to the side and may leave the image.
- **Moving parts.** 100 mm at 32 mm/s are 3.1 s. A part that moves at 5 mm/s has then moved 15.6 mm.
- **Start and end.** The first and the last piece of the edge are never measured in advance.
- **After a lost edge.** How long stored points stay valid.

## Checks

Each check has an answer that does not come from the code under test. A check whose numbers come from the same conversion as the code would agree with a wrong one.

| Input | Expected | Fails if |
|---|---|---|
| Second ABB cell, straight tool of 390 mm and 150 mm | rows 261.1 and 508.0, written as numbers (without lens distortion 261.1 and 509.1) | pose of tool or camera is wrong |
| Tip at (30, 40, 300) mm, no rotation | pixel (458.8, 424.8) | the pose is inverted |
| Bent tool: the same tip with a rotation | the tip worked out by hand | translation and rotation are applied in the wrong order |
| True tool off by +5 and −5 mm in X, Y and Z | X: 0, along the edge. Y: 5 mm sideways, Z: 5 mm in height, each with its sign | the score uses the assumed tool, or an axis is swapped |
| Tool turned about its own Z by 90° | the arm turns by 90°, the tip stays on the edge, scored angle 0 | the camera's X is still in use |
| Tip beside the image; laser line behind the tip (410 mm) | refused, with the pixel or the distance | the start check does not look |
| G8 with a rotated tool in the cell | the same hashes as with the tool in the scenario | the pose is read differently |
| Tool with uncertainty `null`, known parts above 5 mm | the seam run holds and stops | the missing value switches the limit off |
| Stand-off or look-ahead stated in a cell with a tool | error with the name of the field | "given" and "default" are mixed up |

**`tool_error_mm_deg`** has six numbers, `x, y, z` in millimetres and `roll, pitch, yaw` in degrees. They are along and about the axes of the assumed tip, and the rotation is about the tip: `true = assumed · error`. This is the convention of ADR 0021.
