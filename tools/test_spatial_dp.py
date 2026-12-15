"""Run python -B tools/test_spatial_dp.py with NumPy and SciPy."""
import unittest

import numpy as np

from spatial_dp import (A, J, Layer, curve, duration, grid, line_edge, phases, refine,
                        shortest, solve, two_phase, valid)
from straight_line_optimality import minimum_time, PROFILES, V
from check_spatial_search import compare


def line(length):
    stations = np.zeros((17, 2, 6))
    stations[:, 0, 0] = 1.
    return dict(prepared_kind="retained_line", length=length, stations=stations,
                third=np.zeros((17, 6)), axis_speed=np.full(6, V),
                entry_velocity=0., entry_acceleration=0., exit_velocity=0.,
                exit_acceleration=0., programmed_velocity_limit=V,
                static_velocity_limit=np.inf)


AXES = np.array([[A, J]]*6)


class SearchTests(unittest.TestCase):
    def test_alternating_curvature(self):
        # Unit tangent at angle 0.2 sin(10 pi s), with exact arc-length
        # derivatives. The constant 0.9 in/s seed is feasible throughout.
        pieces = []
        for i in range(6):
            p = line(.05)
            angle = (i+np.linspace(0., 1., 65))*np.pi/2
            theta = .2*np.sin(angle)
            tangent = np.zeros((65, 6))
            tangent[:, 0], tangent[:, 1] = np.cos(theta), np.sin(theta)
            normal = np.zeros_like(tangent)
            normal[:, 0], normal[:, 1] = -tangent[:, 1], tangent[:, 0]
            k = (2*np.pi*np.cos(angle))[:, None]
            third = -k**2*tangent-(20*np.pi**2*np.sin(angle))[:, None]*normal
            p.update(prepared_kind="synthetic", entry_velocity=.9, exit_velocity=.9,
                     stations=np.stack([tangent, k*normal], axis=1), third=third,
                     phases=np.array([[.05/.9, .9, 0., 0.]]))
            pieces.append(p)
        coarse, stats = solve(pieces, AXES, 5)
        self.assertEqual(stats["spatial_rejected"], 0)
        fine, _ = solve(pieces, AXES, 9)
        self.assertLess(duration(coarse), .3/.9)
        self.assertLessEqual(duration(fine), duration(coarse))
        self.assertLess(duration(refine(pieces, AXES, fine)), duration(fine))

    def test_bellman(self):
        # Fastest first edge leads to a slow continuation.
        first = Layer([0], [0, 1], np.array([0, 0]), np.array([0, 1]),
                      np.array([1., 2.]), None, [])
        last = Layer([0, 1], [0], np.array([0, 1]), np.array([0, 0]),
                     np.array([5., 1.]), None, [])
        self.assertEqual(shortest([first, last]), [1, 1])
        last.time[1] = np.inf
        self.assertEqual(shortest([first, last]), [0, 0])
        last.time[0] = np.inf
        self.assertIsNone(shortest([first, last]))

    def test_straight_oracle(self):
        for length in PROFILES.values():
            p = line(length)
            # Deliberately disconnected baseline. The graph must construct
            # the correct rest-to-rest answer independently.
            p["phases"] = np.array([[1., 0., 0., 0.]])
            result, stats = solve([p], AXES, 5)
            self.assertEqual(stats["spatial_rejected"], 1)
            self.assertAlmostEqual(duration(result), minimum_time(length), places=9)

    def test_nested(self):
        p = line(.1)
        p.update(entry_velocity=.751, exit_velocity=.751,
                 entry_acceleration=.03, exit_acceleration=.03)
        self.assertTrue(set(map(tuple, grid(p, p, 5))) <= set(map(tuple, grid(p, p, 9))))

    def test_two_phase(self):
        p = line(.02)
        left, right = np.array([[1., 2.]]), np.array([[1.02, -.5]])
        checked = 0
        for _, _, times, f in two_phase(p["length"], V, left, right):
            for t in times:
                edge = phases(*left[0], *right[0], t, f)
                self.assertTrue(valid(p, curve(p), AXES, left[0], right[0], edge))
                checked += 1
        self.assertGreater(checked, 1)

    def test_physical_rejection(self):
        p = line(1.)
        state = (0., 0.)
        edge = line_edge(p, state, state)
        self.assertTrue(valid(p, curve(p), AXES, state, state, edge))
        p["axis_speed"][0] = 1.
        self.assertFalse(valid(p, curve(p), AXES, state, state, edge))
        p["axis_speed"][0] = V
        p["third"][:, 1] = J
        self.assertFalse(valid(p, curve(p), AXES, state, state, edge))

    def test_compare_phase_exports(self):
        p = line(1.)
        p.update(plan=0, timing_piece=0, prepared_piece=1, knot_interval="none",
                 curve_from=0., curve_to=1., phases=line_edge(p, (0., 0.), (0., 0.)))
        fields = np.concatenate((p["stations"], p["third"][:, None]), axis=1)[None]
        trial = dict(p, phases=p["phases"].copy())
        args = [p], [trial], fields, p["axis_speed"], AXES
        self.assertEqual(compare(*args), ([], []))
        # Changing jerk alone must trigger replay even at equal duration.
        trial["phases"][0, 3] *= 2
        self.assertEqual(compare(*args), ([0], [0]))
        trial["length"] = 2.
        with self.assertRaisesRegex(ValueError, "different geometry"):
            compare(*args)


if __name__ == "__main__":
    unittest.main()
