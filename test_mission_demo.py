import unittest
from unittest.mock import Mock

from mission_demo import fixture, run


class MissionDemoTests(unittest.TestCase):
    def setUp(self):
        self.target = fixture()
        self.blank = fixture("blank")
        self.previews = {"F1": fixture(radius=45), "F2": fixture(radius=75)}

    def replay(self, leader, previews, evidence, expected):
        capture = Mock(side_effect=evidence.get)
        result = run(leader, previews, capture, log=lambda message: None)
        self.assertEqual(result, expected)
        self.assertEqual([call.args[0] for call in capture.call_args_list], expected[1])

    def test_no_x_no_task(self):
        self.replay(fixture("square"), self.previews, {}, ("NO_TARGET", []))

    def test_no_candidates(self):
        self.replay(self.target, {"F1": self.blank, "F2": self.blank}, {}, ("FAILED", []))

    def test_visible_follower_only(self):
        self.previews["F2"] = self.blank
        self.replay(self.target, self.previews, {"F1": self.target}, ("DONE", ["F1"]))

    def test_larger_candidate_first(self):
        self.replay(self.target, self.previews, {"F2": self.target}, ("DONE", ["F2"]))

    def test_reassign_after_wrong_shape(self):
        photos = {"F2": fixture("square"), "F1": self.target}
        self.replay(self.target, self.previews, photos, ("DONE", ["F2", "F1"]))

    def test_reassign_after_missing_response(self):
        self.replay(self.target, self.previews, {"F1": self.target}, ("DONE", ["F2", "F1"]))

    def test_exhausted_without_false_success(self):
        photos = {"F2": self.blank, "F1": fixture("square")}
        self.replay(self.target, self.previews, photos, ("FAILED", ["F2", "F1"]))


if __name__ == "__main__":
    unittest.main()
