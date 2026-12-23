# ADR 0022: The tool point of a cell

Status: accepted (2026-12-23). Numbers and checks: [appendix](0022-appendix.md).

## Context

A cell file states where the wrist camera is, but not where the tool works. Each task family fills the gap in its own way:

| Task | Steered | Measured | Scored |
|---|---|---|---|
| Contour (E0 to E4, E6) | camera: position, height, image X along the edge, view straight down | edge point nearest to where the image centre meets the plane | tool link: position, height, its X along the edge |
| Laser seam (E5) | point on the camera axis, `tool_lookahead_m` behind the camera | seam at the laser line | the same point, `desired_standoff_m` in front of the camera |
| Set point (E0), pose reach (G1), following with the wrist camera (G7) | camera | target points or part | camera, because the goal is a camera pose |
| Following with a static camera (G8) | `tool0_se3_tool` of the scenario | part | the same tool |

In the built-in cell the camera is on the tool axis and not turned, so contour following is right by luck. With a camera 55 mm beside the axis and tilted by 9°, the tool link runs 59 mm beside a straight edge and leans by 9° (measured). A camera that is only turned about its own axis breaks contour following as well: 2° make [13 presets fail](0022-appendix.md#a-camera-that-is-turned-about-its-own-axis) that pass today.

## Decision

1. **The cell file gets an optional list `tools`, with exactly one entry for now.** An entry has an `id`, which the run log repeats, and `parent_se3_self`: the pose of the tip in the robot's tool link, in metres and as a quaternion like every pose of the file. `+Z` points out of the tool, `+X` in the direction of travel. `uncertainty.tools.<id>` holds `position_sigma_mm` and `rotation_sigma_deg`, or `null` for not known. An absent list is not written, so no hash of an existing cell changes. An older program refuses the list by name.
2. **Without a tool every task works as today.** The table above is then the documented meaning, and the built-in cell stays without a tool. If the wrist camera is beside the tool link, tilted or turned against it, a contour or seam run that this concerns says so.
3. **With a tool, one point is steered, scored and brought to the goal: the tip.** This holds for contour and seam runs. The tip is `tool_gap_mm` above the edge, `+Z` is perpendicular to the surface, and `+X` points along the edge, for steering and for the scored angle. How the camera is turned no longer matters. Pose reach and G7 keep their camera goal. G8 takes the tool of the cell; a scenario that states another one is an error.
4. **Error and feed are those of the tip relative to the part.** The code gets the two poses and does not assume that the tip sits on the robot.
5. **Contour: the edge point nearest to the tip is measured directly.** There is no look-ahead. On a flat part this point stays at one pixel during the whole run, corners included, because camera and tip are one rigid body. The laser keeps its method; its look-ahead is the distance from the tip to the laser line, taken from the cell.
6. **A run that cannot see its point does not start.** The program projects the goal of the tip into the assumed camera. It refuses the run if the point is outside the image, less the search window, and names the pixel and the image size. It also refuses a laser line that is not ahead of the tip. If the point is lost later, the run holds and stops as today, and the reason says whether it was expected outside the image, or inside and not found.
7. **The feed is commanded at the tip.** The limits of the tool link and of the camera stay. Their speeds follow from the tip's speed and turning rate, also where the camera has to move backwards. If one reaches its limit, the feed drops and the log says so.
8. **The uncertainty of the tip is a constant error, like the hand-eye error** ([ADR 0021](0021-constant-calibration-error.md)): it is added once to the reported sigma at the tip, after the filter, and changes no gain. The laser's 5 mm limit tests the total. With `null` the reported sigma is missing, but the limit stays on: it tests the known parts, and the run states that the uncertainty of the tool is not in it. A missing value never switches off a safety limit.

### Scenario fields

- **`desired_standoff_m` and `tool_lookahead_m` become optional; absent means "from the cell".** Without a tool that is today's default. With a tool, a scenario that states one of them is an error that names the field. A preset is made for its cell, like the laser panel today, and then leaves them out. Its path and its limits stay the same.
- **`tool_gap_mm`** is required with a tool, because no number fits every process. The presets use 5 mm. The camera's height is then a result: the start check reports it with the image scale at the edge.
- **`tool_error_mm_deg`** moves the true tool, so a badly measured tip shows in the score.
- The last two are refused in a cell without a tool.
- The camera goal of the E0 set points gets its own field. It uses the contour stand-off today.

### When a run is refused for a missing tool

Contour runs from step 2 on, seam runs from step 3 on, if the cell states no tool and the camera is beside the tool link or, for a contour run, turned against it, by more than the note of point 2 allows. A camera that is only tilted gets the note and no refusal: the point is on the edge, and the tool leans. The tilt limit of a contour run judges that; a seam run does not score it. This does not narrow `vg-cell/1`: the cell file stays valid, and its other tasks run. Refused is a run whose result is known to be wrong. ADR 0020 does the same with a cell that lacks a role.

## What an engineer measures

| Number | How |
|---|---|
| Position of the tip | the controller's tool calibration: touch one fixed point from at least four directions. The tip is where the process happens, for a torch the end of the wire, not of the nozzle |
| Direction of the tip | the extra points of the same procedure, for `+Z` and `+X`. Every tool needs them |
| Uncertainty | the residual that the controller reports. Without one: turn the wrist about the tip and read how far it moves |
| The numbers in the file | `vg-cli cell` prints the tool in millimetres and degrees, for comparison with the controller. Compare one displayed robot pose as well: the tool link of the URDF may be turned against the controller's flange |
| Camera and tool together | find a mark with the camera, send the tip to it, measure the miss. Repeat with the wrist turned by 180°, because the two errors can cancel in one position |

The book gives the order of the quaternion and the conversion.

## Consequences

- The score of a contour or seam run contains the hand-eye error and the error of the tool, as in a real cell. Pose reach reports the miss of the tool at the tip.
- The edge is no longer at the image centre, so a wrong table height becomes a sideways error: 0.16 mm per mm with the camera of the second ABB cell.
- **A small gap is a collision question.** The gap rests on the assumed table height, unless stereo measures it. A run warns at the start if the gap is below three sigma of that height, and it fails if the true tip touches the part.
- A short tool brings the camera close: more pixels per millimetre and a smaller view. The search windows are in pixels and fit 1.5 px/mm; until ADR 0020 states them in millimetres, a run says when its scale is another one. The cell file has no focus distance, so nothing checks whether the edge is sharp.

**Not covered:** a look-ahead for contours ([why](0022-appendix.md#no-look-ahead-for-contours)), a push or work angle (most welding needs one, so "perpendicular" is wrong there), a laser sensor beside the wrist camera, several tools, a part in the hand, a goal for the tip in pose reach (a later optional field), and a tool that hides the edge: it is not drawn in the wrist image.

## Steps

| Step | Change | Check |
|---|---|---|
| 1 | List `tools`, scenario fields, start check. Contour and seam runs with a tool are refused after the check until steps 2 and 3, so a stated tool is never ignored | all motion hashes unchanged |
| 2 | Contour steers and scores the tip. The controller gets either a camera with a stand-off or a tip with a gap, and the default distances go away | second ABB cell with a tool, first with the old lens; the limits of the presets, unchanged |
| 3 | Laser seam, feed at the tip | the same, and the speed along the curved seam is logged (`H91`) |
| 4 | G8 takes the tool of the cell | hashes unchanged with the same tool |

Each step also has the checks with a known answer in the [appendix](0022-appendix.md#checks).

## Alternatives

- **Always score the camera.** Simple, and wrong for a user: the tool does the work.
- **State the camera's offset as `desired_lateral_offset_mm`.** It has no height and is repeated in every scenario.
- **A default tip on the camera axis.** One meaning for all tasks, but it invents a tool of 350 mm.
