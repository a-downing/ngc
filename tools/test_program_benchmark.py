"""Run with python -B tools/test_program_benchmark.py. No machine configuration required."""
from contextlib import redirect_stdout
from io import StringIO
import unittest

import numpy as np
from scipy.sparse import eye

from trajectory_bound import adaptive_bound, bound, geometric_cuts
from blend_probe import disjoint, probe, regions_for
from program_benchmark import compare, cruise_phases, cruise_time, initial_velocity, rest_time
from straight_line_optimality import A, J, V, PROFILES, minimum_time


def piece(plan, length, duration):
    return dict(plan=plan, prepared_piece=1, prepared_kind="retained_line",
                length=length, duration=duration, programmed_velocity_limit=V,
                static_velocity_limit="inf", entry_velocity=0, entry_acceleration=0,
                exit_velocity=0, exit_acceleration=0)


class BenchmarkTests(unittest.TestCase):
    def test_s_curve(self):
        for length in PROFILES.values():
            self.assertAlmostEqual(rest_time(length, V, A, J), minimum_time(length))
        # Cruise reached before the acceleration limit.
        self.assertAlmostEqual(rest_time(1, 0.1, 10, 10), 10.2)

    def test_initial_velocity(self):
        stations = np.zeros((4, 17, 3, 6))
        stations[:, :, 0, 0] = 1.
        stations[1, 7, 1, 1] = 2.5
        stations[2, 3, 2, 2] = 500.
        stations[3, 4, 1, 3] = 1.
        axes = np.full((6, 2), np.inf)
        axes[3, 0] = 0.25
        caps = initial_velocity(stations, np.full(6, 3.), axes, 10., 500.)
        np.testing.assert_allclose(caps, [3., 2., 1., 0.5])

    def test_cruise_time(self):
        line = piece(0, 1., 0.)
        line.update(velocity_limit=V, acceleration_limit=A, jerk_limit=J)
        self.assertAlmostEqual(cruise_time(line), minimum_time(1.))
        line.update(entry_velocity=1., exit_velocity=1.)
        self.assertAlmostEqual(cruise_time(line), 0.56)
        line.update(length=0.01)
        self.assertIsNone(cruise_time(line))

    def test_cruise_seed(self):
        line = piece(0, 2., 0.)
        line.update(velocity_limit=V, acceleration_limit=A, jerk_limit=J,
                    entry_velocity=0.6, entry_acceleration=-2.,
                    exit_velocity=0.9, exit_acceleration=3.)
        distance = 0.
        phases = cruise_phases(line)
        self.assertEqual(phases[0][1:], (0.6, -2.))
        for (dt, v, a), (_, w, b) in zip(phases, phases[1:] + [(0., 0.9, 3.)]):
            self.assertAlmostEqual(w, v + dt*(a+b)/2)
            distance += dt*(v + dt*(2*a+b)/6)
        self.assertAlmostEqual(distance, line["length"])

    def test_regions(self):
        pieces = [dict(plan=1, prepared_piece=i, prepared_kind=kind) for i, kind in
                  enumerate(["retained_arc", "junction_blend", "retained_line",
                             "junction_blend", "retained_arc"])]
        self.assertEqual([i for i, _ in regions_for(pieces)], [0, 2])
        pieces[-1]["plan"] = 2
        self.assertEqual([i for i, _ in regions_for(pieces)], [0])
        rows = [dict(start=i, stop=i+3, spatial=10., free_coupled=t)
                for i, t in [(2, 5.), (0, 7.), (3, 7.), (6, 11.)]]
        self.assertEqual([r["start"] for r in disjoint(rows)], [0, 3])

    def test_fixed_handoffs(self):
        stations = np.zeros((5, 2, 6))
        stations[:, 0, 0] = 1.
        straight = piece(0, 0.1, 0.1)
        straight.update(entry_velocity=1., exit_velocity=1., programmed_velocity_limit=1.,
                        velocity_limit=V, acceleration_limit=A, jerk_limit=J,
                        stations=stations, third=np.zeros((5, 6)))
        _, duration, _ = probe([straight]*3, phases=2, fixed=(1, 2))
        self.assertAlmostEqual(duration, 0.3)

    def test_acceleration_envelope(self):
        args = [1.], [V], [A], [J], 1
        original = bound(*args)
        tightened = bound(*args, envelope=True)
        self.assertGreater(tightened, original)
        self.assertLessEqual(tightened, minimum_time(1.) + 1e-8)

    def test_semicircle(self):
        radius, divisions = 0.1, 16
        angle = np.linspace(0., np.pi, divisions + 1)
        tangent = np.stack([-np.sin(angle), np.cos(angle)], axis=1)
        curvature = -np.stack([np.cos(angle), np.sin(angle)], axis=1) / radius
        stations = np.stack([tangent, curvature], axis=1)[None]
        args = [np.pi*radius], [V], [A], [J], divisions
        scalar = bound(*args)
        coupled = bound(*args, stations, np.full((2, 2), np.inf))
        limited = bound(*args, stations, np.array([[2., 50.], [A, J]]))
        self.assertLess(scalar, coupled)
        self.assertLess(coupled, limited)
        straight = np.zeros_like(stations)
        straight[:, :, 0, 0] = 1
        self.assertAlmostEqual(bound(*args, straight, np.full((2, 2), np.inf)), scalar)

    def test_adaptive_grid(self):
        # Only the middle piece merits a split. Compare with a manual bisection.
        angle = np.linspace(0., np.pi, 25)
        tangent = np.stack([-np.sin(angle), np.cos(angle)], axis=1)
        curvature = -np.stack([np.cos(angle), np.sin(angle)], axis=1) / 0.1
        circle = np.stack([tangent, curvature], axis=1)
        samples = circle[np.arange(9) + np.array([[0], [8], [16]])]
        axes = np.full((2, 2), np.inf)
        length = np.pi / 30
        args = [length]*3, [V]*3, [A]*3, [J]*3
        value, count = adaptive_bound(*args, samples, axes, [-1., 1., 0.])
        manual = circle[[[0, 8], [8, 12], [12, 16], [16, 24]]]
        expected = bound([length, length/2, length/2, length], [V]*4, [A]*4, [J]*4,
                         1, manual, axes)
        self.assertEqual(count, 4)
        self.assertAlmostEqual(value, expected)
        coarse, times = bound(*args, 1, samples[:, [0, -1]], axes, return_times=True)
        self.assertEqual(len(times), 3)
        self.assertAlmostEqual(sum(times), coarse, places=6)
        unsplit, count = adaptive_bound(*args, samples, axes, np.zeros(3))
        self.assertEqual(count, 3)
        self.assertAlmostEqual(unsplit, coarse)

    def test_integrated_jerk(self):
        # A unit-speed quarter circle rotates unit acceleration by 90 degrees.
        # Each component changes by 1, while the vector changes by sqrt(2).
        stations = np.array([[[[0., 1.], [-1., 0.]], [[-1., 0.], [0., -1.]]]])
        ident = eye(8, format="csr")

        def cuts(duration, axis_jerk):
            solution = np.array([1., 1., 1., 0., 0., 0., duration/2, duration/2])
            return list(geometric_cuts(solution, stations, np.array([0, 2]),
                                       ident[:3], ident[3:6], ident[6:],
                                       np.ones(1), np.ones(1), np.array([[1., axis_jerk], [1., 1.]])))

        self.assertFalse(cuts(np.pi/2, 1.))
        self.assertEqual(len(cuts(1.2, 1.)), 1)
        self.assertEqual(len(cuts(np.pi/2, 0.5)), 1)

    def test_rolling_cut_is_not_a_stop(self):
        t = minimum_time(1)
        rolling = [piece(0, 0.5, t/2), piece(1, 0.5, t/2)]
        whole = [piece(0, 1, t)]
        with redirect_stdout(StringIO()):
            compare((rolling, [], A, J, None), (whole, [], A, J, None), 1)
            whole[0]["exit_velocity"] = 1
            with self.assertRaisesRegex(ValueError, "moving boundary"):
                compare((rolling, [], A, J, None), (whole, [], A, J, None), 1)
            rolling[0]["length"] = 0.4
            with self.assertRaisesRegex(ValueError, "prepared path differs"):
                compare((rolling, [], A, J, None), (whole, [], A, J, None), 1)


if __name__ == "__main__":
    unittest.main()
