import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))
from evaluate import evaluate, overlap


def label(frame, name, x, y=0.0, truncation=0):
    return {"frame": frame, "class": name, "x": x, "y": y, "truncation": truncation,
            "length": 4.0, "width": 2.0, "yaw": 0.0}


def box(frame, x, y=0.0):
    return {"frame": frame, "x": x, "y": y, "length": 4.0, "width": 2.0, "yaw": 0.0}


class Evaluate(unittest.TestCase):
    def test_limits_ranges_and_frames(self):
        labels = [label(1, "Car", 10), label(1, "Pedestrian", 30), label(2, "Van", 50)]
        # 1.5 m away is close enough for the car, but not for the person. Frame 2 has no box.
        total, found, fits, extra = evaluate([1, 2], labels, [box(1, 11.5), box(1, 31.5)])
        self.assertEqual(dict(total), {("Car", "0-20 m"): 1, ("Pedestrian", "20-40 m"): 1, ("Car", "40+ m"): 1})
        self.assertEqual(dict(found), {("Car", "0-20 m"): 1})
        self.assertEqual(dict(fits), {("Car", "0-20 m"): 1})  # overlap 2.5 of 5.5 metres
        self.assertEqual(extra, 1)

    def test_overlap(self):
        a, b = box(1, 0), box(1, 2)
        self.assertAlmostEqual(overlap(a, a), 1)
        self.assertAlmostEqual(overlap(a, b), 4 / 12)
        self.assertAlmostEqual(overlap(a, box(1, 9)), 0)
        self.assertAlmostEqual(overlap(a, {**a, "yaw": math.pi / 2}), 4 / 12)  # a cross
        square = {**a, "length": 2.0}
        eighth_turn = {**square, "yaw": math.pi / 4}  # together they share a regular octagon
        shared = 8 * (math.sqrt(2) - 1)
        self.assertAlmostEqual(overlap(square, eighth_turn), shared / (8 - shared))

    def test_a_box_is_used_once_by_the_closest_label(self):
        _, found, _, extra = evaluate([1], [label(1, "Car", 18.5), label(1, "Car", 21)], [box(1, 20.5)])
        self.assertEqual(dict(found), {("Car", "20-40 m"): 1})
        self.assertEqual(extra, 0)

    def test_leaves_out_what_the_camera_cannot_see(self):
        labels = [label(1, "Car", 10, truncation=2), label(1, "Tram", 20), label(5, "Car", 10)]
        total, _, _, extra = evaluate([1], labels, [box(1, -10)])  # frame 5 has no scan, the box is behind
        self.assertEqual(dict(total), {})
        self.assertEqual(extra, 0)


if __name__ == "__main__":
    unittest.main()
