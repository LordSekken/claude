"""Tests for dr2_stage.py on made-up data (no game files): py -3.13 -m unittest drift-sim/tools/test_dr2_stage.py"""
import json
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dr2_stage as d  # noqa: E402


def n(tag, text="", children=None, **attrs):
    return d.Node(tag, text, {k: str(v) for k, v in attrs.items()}, children or [])


def fake_ai(gate_count=40, spacing=20.0, width=8.0, corner_gate=20, hold_gate=22, vmin=10.0, vmax=25.0):
    """A straight road along +X, centre z = 0, gates every `spacing` m; the gate position is the left edge (z = -width/2)."""
    gates = []
    for i in range(gate_count):
        wps = [n("waypoint", id=0, type="right_track_limit", length=width), n("waypoint", id=3, type="left_track_limit", length=0.0),
               n("waypoint", id=4, type="racing_line", length=width / 2, children=None)]
        gates.append(n("gate", id=i, children=[
            n("position", "%.2f 0.0 %.2f" % (i * spacing, -width / 2), format="float3"), n("normal", "0.0 0.0 1.0", format="float3"),
            n("waypoints", num_waypoints=3, children=wps)]))
    brake = n("brake_line", id=0, gate_id=corner_gate, children=[n("brake_data", type="curve", min_speed=vmin, max_speed=vmax, hold_line_id=0)])
    hold = n("hold_line", id=0, gate_id=hold_gate, brakeline_id=0)
    track = n("track", name="default", children=[n("gates", num_gates=gate_count, children=gates), n("brake_lines", num_brake_lines=1, children=[brake]),
                                                 n("hold_lines", num_hold_lines=1, children=[hold])])
    return n("ai_track_data", version_major=3, children=[track])


def fake_spline(gate_count=40, spacing=20.0):
    cps = "".join('<cp posX="%.2f" posY="0.0" posZ="0.0" forX="1.0" forY="0.0" forZ="0.0" upX="0" upY="1" upZ="0" />' % (i * spacing) for i in range(gate_count))
    return "<TrackSplines><CentralSplineOriginal><spline>%s</spline></CentralSplineOriginal></TrackSplines>" % cps


def fake_codriver():
    sub = lambda t, a: n("subcall", type=t, angle=a, delay=0, distanceLink=12)
    calls = [n("call", name="", audioName="Test_fwd_001", distanceAlongTrack=1, children=[sub(3, 0), sub(2, 50)]),
             n("call", name="", audioName="Test_fwd_002", distanceAlongTrack=250, children=[sub(1, 40)])]
    return n("root", children=[n("shakedown_info", cutoffDistance=1049, finishCallDistance=1169), n("codriver_calls", children=calls)])


class BxmlTests(unittest.TestCase):
    def test_round_trip(self):
        root = fake_ai(5)
        back = d.read_bxml(d.write_bxml(root))
        self.assertEqual(d.to_text(root), d.to_text(back))
        self.assertEqual(back.find("track").find("gates").findall("gate")[2].find("position").text, "40.00 0.0 -4.00")

    def test_rejects_garbage(self):
        with self.assertRaises(ValueError):
            d.read_bxml(b"\x00" * 64)
        with self.assertRaises(ValueError):
            d.read_bxml(b"PK")

    def test_text_is_readable_xml(self):
        t = d.to_text(fake_codriver())
        self.assertIn('<call name="" audioName="Test_fwd_001" distanceAlongTrack="1">', t)
        self.assertIn("</codriver_calls>", t)


class StageTests(unittest.TestCase):
    def setUp(self):
        self.ai = d.read_bxml(d.write_bxml(fake_ai()))
        self.gates, self.brakes = d.parse_ai_track(self.ai)
        self.cps = d.parse_spline(fake_spline())

    def test_parsers(self):
        self.assertEqual(len(self.gates), 40)
        self.assertEqual((self.gates[0]["left"], self.gates[0]["right"]), (0.0, 8.0))
        self.assertEqual(self.brakes, [{"gate": 20, "min_speed": 10.0, "max_speed": 25.0, "hold_gate": 22}])
        self.assertEqual(len(self.cps), 40)
        notes = d.parse_pacenotes(d.read_bxml(d.write_bxml(fake_codriver())))
        self.assertEqual([c["distance"] for c in notes["calls"]], [1.0, 250.0])
        self.assertEqual(notes["calls"][0]["subcalls"][1]["angle"], 50.0)

    def test_resample_straight(self):
        pts, s = d.resample(self.cps, 10.0)
        self.assertAlmostEqual(s[-1], 780.0, delta=0.5)
        self.assertTrue(all(abs(p[2]) < 1e-6 for p in pts))
        steps = [s[i] - s[i - 1] for i in range(1, len(s))]
        self.assertTrue(8.0 < min(steps) and max(steps) < 12.0)

    def test_build(self):
        notes = d.parse_pacenotes(d.read_bxml(d.write_bxml(fake_codriver())))
        line, notes_out, r = d.build_stage(self.cps, self.gates, self.brakes, notes, step=10.0)
        self.assertFalse(line["closed"])
        self.assertEqual(line["columns"], ["x", "y", "z", "speed_ms"])
        self.assertEqual(len(line["points"]), r["points"])
        self.assertEqual(len(line["limits"]), r["points"])
        self.assertAlmostEqual(line["length"], 780.0, delta=0.5)
        # Straight 8 m wide road, line on the centre: 4 m to each edge everywhere.
        self.assertTrue(all(abs(l - 4.0) < 0.1 and abs(rr - 4.0) < 0.1 for l, rr in line["limits"]))
        self.assertAlmostEqual(r["width_min"], 8.0, delta=0.2)
        self.assertEqual(r["covered_by_ai"], r["points"])
        # Speed: slowest at the corner (gate 20 = x 400), at least the corner speed, capped at cruise far away.
        sp = [p[3] for p in line["points"]]
        k = min(range(len(sp)), key=lambda i: abs(line["points"][i][0] - 400.0))
        self.assertAlmostEqual(sp[k], 10.0, delta=0.5)
        self.assertEqual(max(sp), 25.0)
        self.assertGreater(sp[k - 5], sp[k])   # braking approach
        self.assertGreater(sp[k + 12], sp[k + 5])   # accelerating away
        self.assertEqual(notes_out["calls"][1]["audio"], "Test_fwd_002")

    def test_offset_centre_line_splits_the_width(self):
        # Spline 1 m to the right of the road centre (z = +1): 3 m to the left edge... (edge at -4 -> 5 m), 3 m to the right.
        cps = [(x, 0.0, 1.0, 1.0, 0.0, 0.0) for x in range(0, 780, 20)]
        line, _, _ = d.build_stage(cps, self.gates, self.brakes, None, 10.0)
        l, r = line["limits"][10]
        self.assertAlmostEqual(l, 5.0, delta=0.1)
        self.assertAlmostEqual(r, 3.0, delta=0.1)

    def test_repeated_spline_stretches_are_removed(self):
        # A straight road whose control points run 5-6-7, jump back onto 5-6-7 and carry on: each stretch is kept once.
        xs = [0, 20, 40, 60, 80, 100, 60, 80, 100, 120, 140, 160, 200, 160, 200, 240]
        cps = [(x, 0.0, 0.0, 1.0, 0.0, 0.0) for x in xs]
        out = d.dedupe_cps(cps)
        self.assertEqual([c[0] for c in out], [0, 20, 40, 60, 80, 100, 120, 140, 160, 200, 240])
        line, _, r = d.build_stage(cps, self.gates, self.brakes, None, 10.0)
        self.assertGreaterEqual(r["raw_spline_length_m"], 399.0)
        self.assertEqual(r["spline_points_removed"], 5)
        self.assertAlmostEqual(line["length"], 780.0, delta=2.0)   # extended to the 40 gates (0..780)

    def test_pacenote_distance_maps_to_the_line(self):
        # The spline starts at the third gate (40 m into the stage): calls are stage distances.
        cps = [(x, 0.0, 0.0, 1.0, 0.0, 0.0) for x in range(40, 780, 20)]
        notes = d.parse_pacenotes(d.read_bxml(d.write_bxml(fake_codriver())))
        line, out, _ = d.build_stage(cps, self.gates, self.brakes, notes, 10.0, extend=False)
        self.assertAlmostEqual(line["stage_distance_at_start"], 40.0, delta=0.5)
        self.assertAlmostEqual(out["calls"][1]["line_distance"], 210.0, delta=0.5)

    def test_line_is_extended_to_the_gates(self):
        # The spline covers x 40..740 of a stage whose gates run 0..780: the line is extended both ends.
        cps = [(x, 0.0, 0.0, 1.0, 0.0, 0.0) for x in range(40, 760, 20)]
        line, out, r = d.build_stage(cps, self.gates, self.brakes, None, 10.0)
        self.assertAlmostEqual(line["points"][0][0], 0.0, delta=1.0)
        self.assertAlmostEqual(line["points"][-1][0], 780.0, delta=1.0)
        self.assertAlmostEqual(line["stage_distance_at_start"], 0.0, delta=0.5)
        self.assertAlmostEqual(line["length"], 780.0, delta=2.0)

    def test_outside_ai_coverage_is_flagged(self):
        cps = [(x, 0.0, 0.0, 1.0, 0.0, 0.0) for x in range(-300, 780, 20)]   # starts 300 m before the first gate
        _, _, r = d.build_stage(cps, self.gates, self.brakes, None, 10.0)
        self.assertLess(r["covered_by_ai"], r["points"])

    def test_route_dir_end_to_end(self):
        with tempfile.TemporaryDirectory() as t:
            route, out = os.path.join(t, "route"), os.path.join(t, "out")
            os.makedirs(route)
            with open(os.path.join(route, "ai_track.xml"), "wb") as f:
                f.write(d.write_bxml(fake_ai()))
            with open(os.path.join(route, "track_spline.xml"), "w") as f:
                f.write(fake_spline())
            with open(os.path.join(route, "x_codriver_1_pro_0_data.xml"), "wb") as f:
                f.write(d.write_bxml(fake_codriver()))
            d.build_from_route(route, out, 10.0, text=True)
            with open(os.path.join(out, "racing_line.json")) as f:
                line = json.load(f)
            with open(os.path.join(out, "pacenotes.json")) as f:
                notes = json.load(f)
            self.assertEqual(line["format"], "drift_lab_racing_line_1")
            self.assertEqual(len(notes["calls"]), 2)
            self.assertTrue(os.path.exists(os.path.join(out, "ai_track.txt")))
            self.assertTrue(os.path.exists(os.path.join(out, "codriver.txt")))


if __name__ == "__main__":
    unittest.main()
