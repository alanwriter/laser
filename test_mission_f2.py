import unittest

import cv2
import numpy as np

from mission_demo import fixture
from mission_f2 import check_photo
from pi_rover.f2_observe import candidate


def score(frame):
    return candidate(cv2.imencode(".bmp", frame)[1].tobytes())


class StaticObservationTests(unittest.TestCase):
    def test_pale_rotated_x(self):
        frame = fixture("blank")
        cv2.line(frame, (385, 306), (505, 331), (170, 217, 201), 15)
        cv2.line(frame, (412, 357), (486, 274), (170, 217, 201), 15)
        self.assertGreater(score(frame), score(fixture(radius=24)))
        self.assertTrue(check_photo(frame))

    def test_dark_background_and_green_stripe(self):
        frame = np.full((480, 640, 3), (16, 45, 5), dtype=np.uint8)
        cv2.line(frame, (10, 146), (141, 46), (81, 121, 93), 12)
        self.assertEqual(score(frame), 0)
        self.assertFalse(check_photo(frame))

    def test_green_square_is_only_a_candidate(self):
        frame = fixture("square")
        self.assertGreater(score(frame), 0)
        self.assertFalse(check_photo(frame))

    def test_fallback_and_occlusion(self):
        self.assertTrue(check_photo(fixture(radius=24)))
        self.assertFalse(check_photo(fixture("blank")))
        self.assertEqual(score(fixture("blank")), 0)

    def test_truncated_bmp_is_not_an_empty_scene(self):
        with self.assertRaises(ValueError):
            candidate(cv2.imencode(".bmp", fixture())[1].tobytes()[:100])
