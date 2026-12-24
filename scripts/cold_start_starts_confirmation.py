#!/usr/bin/env python3
"""Runs and judges the second confirmation of the cold start: the start at every height that fits,
and the pose that is judged (docs/dev/adr/0016-3d-object-model-tracking-and-following.md, "Final
tests"). Every limit and every scene count here is the one of that section.

    python3 scripts/cold_start_starts_confirmation.py run   <programs> <out>
    python3 scripts/cold_start_starts_confirmation.py judge <programs> <out>

<programs> holds vg-cli-old (the program before) and vg-cli-full (the one under test).
"""

import cold_start_confirmation as c

c.SHA256 = {
    "old": "@OLD@",
    "full": "@FULL@",
}
c.BANDS = ((0.0, 1.01, "0.75 to 0.9"),)
c.SERIES = {}
for _part, _scenes, _edge in (("dome", 3200, 0.005), ("housing", 1000, 0.01), ("snowflake", 1000, 0.04)):
    _first = 2_750_000 if _part == "dome" else 2_770_000
    c.SERIES[f"ordinary {_part}"] = c.cold(_part, 2000, 2_720_000) | {"limit": 0.005}
    c.SERIES[f"beside {_part}"] = c.cold(_part, 500, 2_730_000, second_part=1.0) | {"limit": 0.02}
    c.SERIES[f"edge {_part}"] = c.cold(_part, _scenes, _first, in_view=[0.75, 0.9]) | {"limit": (_edge,)}


def verdict(_wrong_old: int, wrong_full: int, missed: bool) -> str:
    return "\n".join((
        "a wrong pose is accepted: #257 stays open" if wrong_full else "no wrong pose",
        "a limit for lost starts is missed" if missed else "all limits for lost starts met",
    ))


c.verdict = verdict

if __name__ == "__main__":
    c.main()
