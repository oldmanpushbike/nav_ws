#!/usr/bin/env python3
"""Deterministic checks of the cmd_vel slew-rate + filter used by d1_controller.

Mirrors smoothCmdVel() in src/jie_3d_nav/octo_planner/src/d1_controller.cpp:
per-axis slew-rate limit (accel * dt) followed by a first-order filter (alpha).
Zero commands bypass smoothing entirely so stop latency is unchanged.
"""
import unittest


def slew_step(target, current, max_delta):
    delta = target - current
    if abs(delta) <= max_delta:
        return target
    return current + (max_delta if delta > 0 else -max_delta)


def smooth(target, current, accel, alpha, dt):
    limited = slew_step(target, current, accel * dt)
    return alpha * limited + (1.0 - alpha) * current


def smooth_cmd(target, current, accel, alpha, dt, enabled=True, startup=False):
    is_zero = all(abs(v) < 1e-9 for v in target)
    if not enabled or is_zero or startup:
        return tuple(target)
    return tuple(smooth(t, c, a, alpha, dt) for t, c, a in zip(target, current, accel))


class CmdVelSmoothing(unittest.TestCase):
    def test_step_response_is_rate_limited(self):
        # Jump 0 -> 0.7 with 0.6 m/s^2 at 20 Hz: first step may not exceed 0.03 plus filter share.
        out = smooth_cmd((0.7, 0.0, 0.0), (0.0, 0.0, 0.0), (0.6, 0.4, 1.5), 0.35, 0.05)
        self.assertLess(out[0], 0.05)
        self.assertGreater(out[0], 0.0)

    def test_converges_to_target(self):
        cur = (0.0, 0.0, 0.0)
        for _ in range(200):
            cur = smooth_cmd((0.35, 0.0, 0.6), cur, (0.6, 0.4, 1.5), 0.35, 0.05)
        self.assertAlmostEqual(cur[0], 0.35, places=3)
        self.assertAlmostEqual(cur[2], 0.6, places=3)

    def test_zero_command_is_immediate(self):
        self.assertEqual(
            smooth_cmd((0.0, 0.0, 0.0), (0.3, 0.1, 0.5), (0.6, 0.4, 1.5), 0.35, 0.05),
            (0.0, 0.0, 0.0))

    def test_disable_path_is_pass_through(self):
        self.assertEqual(
            smooth_cmd((0.3, 0.2, 0.1), (0.0, 0.0, 0.0), (0.6, 0.4, 1.5), 0.35, 0.05, enabled=False),
            (0.3, 0.2, 0.1))

    def test_accel_limit_respected(self):
        cur = (0.0, 0.0, 0.0)
        prev = cur
        for _ in range(50):
            cur = smooth_cmd((0.35, 0.0, 0.0), cur, (0.2, 0.4, 1.5), 1.0, 0.05)
            self.assertLessEqual(cur[0] - prev[0], 0.2 * 0.05 + 1e-9)
            prev = cur

    def test_no_overshoot(self):
        cur = (0.0, 0.0, 0.0)
        for _ in range(300):
            cur = smooth_cmd((0.2, 0.0, 0.0), cur, (0.6, 0.4, 1.5), 0.35, 0.05)
            self.assertLessEqual(cur[0], 0.2 + 1e-6)


if __name__ == '__main__':
    unittest.main()
