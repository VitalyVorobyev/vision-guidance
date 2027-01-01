# ADR 0023: A guidance session without input or output

Status: accepted (2027-01-01)

## Context

The estimators, control laws and stop rules are usable without the simulator. What joins them is not. The loop is private to `vg-eval` and needs a simulated `Workcell`, a random number stream and a simulated actuator. Each of its five modes mixes perception with rendering and scoring, and a sixth loop replays recorded images for one task only. A program that owns a robot and a camera would have to copy parts of eight files.

Three properties of the types stood in the way as well: `CalibrationSet` demanded a wrist camera, an external camera and a table (point 7 removes that); `RobotCommand` says neither when it was computed nor how long it holds; and a wrong number of joints panics.

The users of this library own their devices. They receive frames in a callback of a camera driver, robot states in another thread, and send commands at the rate of their controller.

## Decision

1. **A new crate, `vg-runtime`, holds the online part of every task.** It depends on `vg-core`, `vg-perception` and `vg-control`, never on `vg-sim` or `vg-eval`.
2. **It does no input or output.** It opens no device, file or socket, starts no thread and draws no random number. The caller passes every time as an argument, and no result depends on a clock that the code reads itself. A measured run time may be reported beside a result, never used. There are no driver traits: a trait for a camera would decide how the caller's program is built.
3. **Every task has two objects.**

   | Object | Work | Called |
   |---|---|---|
   | Perceiver | image and pose at exposure → observation; owns the tracker's state, loss counting and re-acquisition | once per frame, on any thread; may take tens of milliseconds |
   | Guide | robot states and observations → command; owns pose history, filter, law and stop rules | at the rate of the robot; never waits for an image |

   The guides share one private, plain struct, `GuideCore`, which each of them owns: the robot states, the order and the numbers of the observations, refused stamps, missing robot states, the validity of the command, the restart, and whether an observation is a new exposure. It knows no law and no task, and it is no trait. What a law has to do in a hold, when an observation arrives and at a restart is in the trait `GuidanceLaw` of `vg-control`.

   What one needs from the other passes as a value: the guide gives the pose at exposure time and, where a task needs it, a prediction; the perceiver gives an `ObservationEnvelope`. They share no lock and no reference, so the caller chooses the threads. Nothing may depend on every value arriving, because a caller may keep only the newest one between two threads. A new start of the track is therefore a number in every observation and not an event: the guide starts its filter afresh when the number differs from the last one. Pose reach measures every image on its own, so it has no track.
4. **One clock.** All times are seconds on the clock of the robot states. The caller maps the camera's clock to it. The guide refuses an observation from the future and one that is too old, and says so. One that was exposed before the newest one is an error, in whatever order the images were measured. Time stamps are made where the image and the joint angles are measured, not where they arrive.

   The pose at an exposure comes with how well it is known: how far it was extrapolated, and how far apart the two robot states around it are. Between states more than 0.12 s apart, and after the newest state while the states cover less than 20 ms, there is no pose but an error. To take the arm as standing would be an invented speed.
5. **The same calls give the same commands, bit for bit.** The result depends only on the sequence of calls and their arguments. This holds for one build on one platform; other platforms differ in the last digits ([ADR 0015](0015-simulation-loop-core.md)). A recording is therefore the list of calls. The simulator, a recording and a user's program are three hosts of the same code.
6. **A command says when it holds**: time of issue, end of validity, status, reason and cause of a stop. The host must stop the arm when the validity ends without a new command, because this library cannot act when nobody calls it. An error is not a command: it neither extends nor withdraws the last one, so a host that gets only errors stops when the last validity ends. A control time that is not finite gives an error, because no validity could be given for it.
7. **A calibration names roles, and each role is optional:** `wrist_camera`, `external_camera`, `wrist_stereo`, `external_stereo`, `laser_plane` and `world_se3_table`, the plane of the work. The cameras and the laser plane have the names of the cell file ([ADR 0020](0020-cell-file-and-task-type.md)). `vg_core::CalibrationSet` holds them, and its accessors return the role or the error `MissingRole` that names it. No function takes another camera instead. A task states the roles it needs and is refused at construction with the name of a missing one. A cell with more cameras than roles builds one calibration per session.
8. **Nothing that the runtime sees is a true value.** Scoring compares the runtime's output with the truth in `vg-eval`, after the fact. A function that needs the truth cannot move into `vg-runtime`; it has to be split.
9. **Wrong input is an error, and a fault of the clock is a stop.** A wrong number of joints or a joint value that is not finite is refused as an error, and no state changes. A control time that runs backwards or is not finite is a fault of the running system: the guide holds and then stops, until the caller restarts it in a new time base. So is a robot state that is more than 10 ms older than the newest one. One that is less old was overtaken on its way; it is refused and nothing else happens. That is how `TimeGuard` in `vg-control` works.

## Limits

- The world frame is the base of the robot, as in a cell file.
- Commands are joint velocities and the twist they stand for. Joint positions for servo interfaces, and the limits on position, acceleration and jerk, come with a motion layer in `vg-control`. Until then the host must limit what it sends.
- A command is computed for the newest joint angles as if they were those of its time. Their age is not made up for.
- The guides of a contour and of a seam do not know where the path ends. The host decides when to stop asking. Past the end of a seam the laser line shows no joint. That is a loss like every other: the arm holds and stops. The guide of pose reach says when it takes the goal as reached (`goal_reached`). That is a judgement from images and the assumed calibration, not a measurement of the true pose.
- A laser profile sensor that delivers points has no role in the calibration. Its frame takes the place of the wrist camera's, which also demands a lens that nothing reads. A role of its own would need only a pose on the flange and, for a fillet, the plane of the light.
- A host that leaves out images because they have no pose must report that error. The guide only sees that no observation comes, and stops because of that.
- This is not a safety function. Rated limits belong in the robot's controller.

## Moving the code

One task moves at a time, in the order contour following, pose reach, laser seam, part following and static camera. The simulator's modes become hosts: they render, call the runtime and score. The order of the random draws ([ADR 0015](0015-simulation-loop-core.md)) and every golden hash stay. If a hash must change, the pull request lists the reason.

## Rejected

- **Traits for camera, robot and clock.** They bring an execution model (blocking, callbacks or `async`) that the caller's program already has.
- **One object that does everything.** A control tick would wait for a detection that takes 80 to 90 ms.
- **Publishing the loop of `vg-eval`.** It steps simulated time and holds the truth.
