"""Tests for calibration_region.py. Run: python3 -m unittest discover -s python_vision -p "test_*.py"."""

import unittest

from calibration_region import convex_hull, hull_contains, nearest_calibrated_index


class CalibrationRegionTest(unittest.TestCase):
    def test_hull_drops_interior_points(self):
        hull = convex_hull([(0, 0), (10, 0), (10, 10), (0, 10), (5, 5), (2, 8)])
        self.assertEqual(sorted(hull), [(0.0, 0.0), (0.0, 10.0), (10.0, 0.0), (10.0, 10.0)])

    def test_inside_edge_and_outside(self):
        hull = convex_hull([(0, 0), (10, 0), (5, 10)])
        self.assertTrue(hull_contains(hull, (5, 3)))
        self.assertTrue(hull_contains(hull, (5, 0)))  # on an edge
        self.assertFalse(hull_contains(hull, (0, 10)))
        self.assertFalse(hull_contains(hull, (11, 0)))

    def test_degenerate_point_sets_contain_nothing(self):
        self.assertFalse(hull_contains(convex_hull([(0, 0), (1, 1)]), (0.5, 0.5)))
        self.assertFalse(hull_contains(convex_hull([(0, 0), (1, 1), (2, 2)]), (1, 1)))

    def test_shipped_calibration_covers_its_own_points(self):
        # Image points of python_vision/camera_calibration.json (calibration pixels).
        pts = [(202.75, 379.0), (239.0, 332.5), (261.5, 304.0), (367.5, 352.0), (89.5, 343.0), (385.5, 388.0),
               (438.0, 348.0), (477.75, 389.0), (405.5, 321.0), (48.75, 340.0), (117.75, 467.0)]
        hull = convex_hull(pts)
        for p in pts:
            self.assertTrue(hull_contains(hull, p))
        self.assertFalse(hull_contains(hull, (320.0, 100.0)))  # far up the image: beyond 30 cm


    def test_nearest_is_chosen_inside_the_calibrated_region_only(self):
        items = [
            {"r_cm": 12.0, "in_calibrated_region": False},  # nearest overall, but extrapolated
            {"r_cm": 30.0, "in_calibrated_region": True},
            {"r_cm": 20.0, "in_calibrated_region": True},
        ]
        self.assertEqual(nearest_calibrated_index(items), 2)

    def test_no_nearest_when_nothing_is_calibrated(self):
        self.assertIsNone(nearest_calibrated_index([{"r_cm": 12.0, "in_calibrated_region": False}]))
        self.assertIsNone(nearest_calibrated_index([]))


if __name__ == "__main__":
    unittest.main()
