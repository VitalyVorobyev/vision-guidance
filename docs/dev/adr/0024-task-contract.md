# ADR 0024: What makes a task complete

Status: accepted (2027-01-01)

## Context

The work is organised by experiment codes (E0 to G8) and the book by method. A reader with a part, a sensor and a tolerance does not learn which method to use, what accuracy to expect, or how to start on their own cell. Each family has other gaps: one has no formalism, another no statistics, none has instructions for a user's own cell.

## Decision

1. **The unit of work is a task**, named by what it does: `follow-contour`, not `E4`. Experiment codes stay as identifiers of presets and results.
2. **A task is complete when it has all seven parts:**

   | Part | Content |
   |---|---|
   | Page | `book/src/tasks/<task>.md` with the sections of the template below |
   | Scenario | a preset with a tolerance that was written down before the run |
   | Evidence | a results table over new scenes, a new scene for every seed, with sample size, tier and the rate of silent errors |
   | Illustration | an interactive demo or a recorded run on the page |
   | Example | a program of the facade crate that CI compiles and runs on recorded data |
   | Studio | a start card with the name of the task |
   | Own cell | steps from calibration to shadow mode, in which commands are computed and not sent |

3. **Sections of a page, in this order:** Problem; Frames and symbols; Assumptions; Measurement; Estimation; Control; Error budget; When it fails; Expected accuracy; On your own cell. A task without motion or without a filter keeps the section and says in one sentence why it does not apply.
4. **A silent error** is a run, or a part of one, in which the error is beyond the tolerance while the library reports a usable result. The error is measured against a reference that does not come from the method under test: the simulated truth at tiers A to C, an independent measurement at tiers R and L. Without such a reference the rate is not given. The rate has a 95 % interval and a limit that was set beforehand; no silent error in 100 runs only shows that the rate is below about 3 %. A stop is a failure of the task and not a silent error; both are reported.
5. **Each task has a file, `tasks/<task>.toml`**, that points to its parts. A script, `scripts/check_tasks.py`, checks that every part exists and that the page has its sections. Script, folder and CI gate come with the first page. A task that is not complete states which parts are missing, and its page says so at the top.
6. **Tolerances are not moved to fit a result.** When a scenario misses its tolerance, the page gives the accuracy that was reached.

## Consequences

The catalogue of a release is the list of complete tasks. An algorithm that serves no task is not added. Results stay in `docs/dev/results/`, and a page quotes them with a link.
