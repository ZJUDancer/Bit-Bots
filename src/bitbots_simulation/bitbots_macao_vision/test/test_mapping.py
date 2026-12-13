import math
import unittest

from bitbots_macao_vision.mapping import convert
from bitbots_macao_vision.protocol import parse


class MappingTest(unittest.TestCase):
    def test_duplicate_classes_and_player_penalty_disambiguation(self):
        text = "(time (now 1.2))(See (L (pol 2 0 0))(L (pol 3 90 0))(P (pol 4 0 0))(P (team Rival)(id 2)(head (pol 5 0 0))))"
        f = convert(text)
        self.assertEqual(len(f["intersections"]), 2)
        self.assertEqual(len(f["players"]), 1)
        self.assertEqual(len(f["penalty_points"]), 1)
        self.assertEqual(f["intersections"][0]["num_rays"], 2)
        self.assertEqual(f["intersections"][0]["rays"], [])
        self.assertAlmostEqual(f["intersections"][1]["center"]["x"], -3)

    def test_optical_axis_and_unit_conversion(self):
        f = convert("(time (now 0))(See (B (pol 2 0 -30)))(HJ (n hj1)(ax 90)(vx 180)(tau 2))(GYR (rt 0 0 90))")
        p = f["balls"][0]["center"]
        self.assertAlmostEqual(p["y"], 1)
        self.assertAlmostEqual(p["z"], math.sqrt(3))
        self.assertNotIn("joints", f)

    def test_missing_see_is_not_negative_observation(self):
        self.assertFalse(convert("(time (now 1))")["has_see"])
        self.assertTrue(convert("(time (now 1))(See)")["has_see"])

    def test_invalid_feature_is_dropped_with_reason(self):
        f = convert("(time (now 0))(See (B (pol nan 0 0))(B (pol 1 0 0)))")
        self.assertEqual(len(f["balls"]), 1)
        self.assertEqual(len(f["issues"]), 1)
        self.assertEqual(f["balls"][0]["confidence"], -1)

    def test_unknown_boxes_are_not_invented(self):
        f = convert("(time (now 1))(See (G (pol 4 0 10)))")
        self.assertIsNone(f["goalpost_points"][0]["bbox"])
        self.assertEqual(f["availability"]["line_segments"], "not_provided")

    def test_st_and_stop_differ(self):
        self.assertFalse(convert("(time (now 1))(GS (st 20)(s ready))")["game"]["stopped"])
        self.assertTrue(convert("(time (now 1))(GS (stop)(st 20)(s ready))")["game"]["stopped"])

    def test_malformed_expression(self):
        for text in ["(See", "See)", "(See))"]:
            with self.assertRaises(ValueError):
                parse(text)

    def test_unrecognized_labels_do_not_become_known_features(self):
        frame = convert("(time (now 1))(See (Lamp (pol 2 0 0))(g_rup (pol 3 0 0))(l_ruf (pol 4 0 0)))")
        self.assertEqual(len(frame["unsupported"]), 1)
        self.assertEqual(len(frame["intersections"]), 1)
        self.assertEqual(len(frame["goalpost_points"]), 1)

    def test_malformed_label_and_point_cloud_overflow_are_reported(self):
        frame = convert("(time (now 1))(See ((B)(pol 2 0 0))(B (pol 1e100 0 0))(B (pol 2 0 0)))")
        self.assertEqual(len(frame["balls"]), 1)
        self.assertEqual(len(frame["issues"]), 2)


if __name__ == "__main__":
    unittest.main()


class TeamIdentityTest(unittest.TestCase):
    def test_home_away_indices_are_resolved_by_gs_names(self):
        from bitbots_macao_vision.mapping import observed_team_attribute
        for own, expected in (("Blue", [1, 2]), ("Red", [2, 1])):
            frame = convert("(time (now 1))(GS (TI (n Blue))(TI (n Red)))(See "
                            "(P (team 0)(id 2)(head (pol 1 0 0)))"
                            "(P (team 1)(id 2)(head (pol 2 0 0))))")
            assert [observed_team_attribute(p, own, frame["server_teams"])
                    for p in frame["players"]] == expected
        assert observed_team_attribute({"team": ["0"]}, "Blue", []) == 0
        assert observed_team_attribute({"team": ["unknown"]}, "Blue", [["Blue"], ["Red"]]) == 0
