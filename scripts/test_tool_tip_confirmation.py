#!/usr/bin/env python3
"""Unit tests of the verdict on the runs with a tool (``scripts/tool_tip_confirmation.py``).

Run: ``python3 -m unittest discover -s scripts -p 'test_*.py'`` (standard library only).
"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import tool_tip_confirmation as tip  # noqa: E402

GLARE, MULTIRATE, HYBRID = tip.GLARE, "e3_multirate_occlusion_recovery", "e2_hybrid_textured_ablation"
CONSTANT = "e3_dynamic_constant_velocity"
NO_STOP = "controller did not stop; expected a stop because of lost observations at 0.49 to 0.51 s"
CROSS_TRACK = "cross_track_rms_mm 9.000 > gate 7.500"
YAW = "yaw_rms_deg 6.200 > gate 6.000"
NORMAL = "normal_rms_deg 5.000 > gate 1.000"
LOST = "controller stopped unexpectedly at {:.2f} s because of lost observations (latched stop after 0.50 s)"


def log(*reasons, stop_s=None, cross_mm=0.5, yaw_deg=2.0, height_mm=0.001, tilt_deg=0.0, progress=0.3):
    error = {"cross_track_mm": cross_mm, "yaw_deg": yaw_deg, "standoff_mm": height_mm}
    steps = [
        {
            "sim_time_s": 0.1 * i,
            "command": {"status": "tracking" if stop_s is None or 0.1 * i < stop_s - 1e-6 else "stopped"},
            "error": error,
            "observation": {"seq": 0},
            "true_world_se3_tcp": {"rotation": [1.0, 0.0, 0.0, 0.0]},
        }
        for i in range(45)
    ]
    summary = {
        "success": not reasons,
        "failure_reasons": list(reasons),
        "cross_track_rms_mm": cross_mm,
        "yaw_rms_deg": yaw_deg,
        "tilt_rms_deg": tilt_deg,
        "final_progress_frac": progress,
    }
    return {"steps": steps, "summary": summary}


def judged(cell, slug, run, reference, output="ok"):
    beyond = {} if run is None else tip.outside(cell, slug, run, reference, reference, 375.0)
    return tip.verdict(cell, slug, run, reference, beyond, output)


class Glare(unittest.TestCase):
    """The reference stops before it moves: 2.9 mm beside the edge, and the angle is good by luck."""

    reference = log(cross_mm=2.9, yaw_deg=0.37, height_mm=0.0, progress=0.004, stop_s=0.5)

    def verdicts(self, *reasons, **values):
        return {judged(cell, GLARE, log(*reasons, **values), self.reference) for cell in ("T59", "M", "N")}

    def test_a_run_that_works_is_named(self):
        self.assertEqual(self.verdicts(NO_STOP), {"named"})

    def test_a_run_that_does_not_work_is_a_miss(self):
        for values in (
            {"cross_mm": 40.0},
            {"cross_mm": 0.56},
            {"yaw_deg": 4.1},
            {"height_mm": -5.0},
            {"tilt_deg": 0.03},
            {"progress": 0.1},
        ):
            with self.subTest(values):
                self.assertEqual(self.verdicts(NO_STOP, **values), {"MISS"})

    def test_every_other_reason_is_a_miss(self):
        self.assertEqual(self.verdicts(NO_STOP, NORMAL), {"MISS"})
        self.assertEqual(self.verdicts(LOST.format(2.0), stop_s=2.0), {"MISS"})

    def test_no_other_cell_is_exempt(self):
        self.assertEqual(judged("T90", GLARE, log(NO_STOP), self.reference), "MISS")


class NamedLimits(unittest.TestCase):
    def test_only_the_named_limits_may_be_missed(self):
        for cell, slug, allowed in (
            ("T59", MULTIRATE, [CROSS_TRACK, YAW]),
            ("M", HYBRID, [YAW]),
            ("N", HYBRID, [YAW]),
        ):
            with self.subTest(cell):
                self.assertEqual(judged(cell, slug, log(*allowed), log()), "named")
                self.assertEqual(judged(cell, slug, log(*allowed, NORMAL), log()), "MISS")
                self.assertEqual(judged(cell, slug, log(LOST.format(2.0), stop_s=2.0), log()), "MISS")
        self.assertEqual(judged("M", HYBRID, log(CROSS_TRACK), log()), "MISS")

    def test_the_bounds_hold_for_them(self):
        self.assertEqual(judged("T59", MULTIRATE, log(YAW, height_mm=-5.0), log()), "MISS")
        self.assertEqual(judged("T59", MULTIRATE, log(YAW, tilt_deg=0.03), log()), "MISS")


class ReferenceFails(unittest.TestCase):
    reference = log(LOST.format(4.0), stop_s=4.0)

    def test_a_run_that_stops_about_when_the_reference_does(self):
        for stop_s in (3.5, 4.0, 4.3):
            with self.subTest(stop_s):
                run = log(LOST.format(stop_s), stop_s=stop_s)
                self.assertEqual(judged("N", CONSTANT, run, self.reference), "reference fails")

    def test_a_run_that_stops_much_earlier_is_a_miss(self):
        for stop_s in (0.5, 3.4):
            with self.subTest(stop_s):
                run = log(LOST.format(stop_s), stop_s=stop_s)
                self.assertEqual(judged("N", CONSTANT, run, self.reference), "MISS")

    def test_another_reason_is_a_miss(self):
        self.assertEqual(judged("N", CONSTANT, log(YAW), self.reference), "MISS")

    def test_stop_and_progress_are_stated(self):
        self.assertEqual(tip.stop_and_progress(self.reference), "stop at 4.00 s, progress 0.300")
        self.assertEqual(tip.stop_and_progress(log()), "no stop, progress 0.300")


class Refused(unittest.TestCase):
    def test_only_the_expected_text_counts(self):
        text = tip.REFUSED["N", tip.SCALED]
        self.assertEqual(judged("N", tip.SCALED, None, log(), text), "refused")
        for other in ("", "Error: no such file", text.replace("TooFewObserved", "LowSupport")):
            with self.subTest(other):
                self.assertEqual(judged("N", tip.SCALED, None, log(), other), "MISS")
        self.assertEqual(judged("M", tip.SCALED, None, log(), text), "MISS")
        self.assertEqual(judged("N", tip.SCALED, log(), log()), "MISS")


if __name__ == "__main__":
    unittest.main()
