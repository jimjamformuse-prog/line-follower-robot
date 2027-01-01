import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from line_follower import PIDController, Robot, Track, sensor_error, simulate


class TestPIDController(unittest.TestCase):
    def test_proportional_only(self):
        pid = PIDController(kp=2.0, ki=0.0, kd=0.0)
        self.assertAlmostEqual(pid.update(0.5, 0.1), 1.0)

    def test_integral_accumulates_and_clamps(self):
        pid = PIDController(kp=0.0, ki=1.0, kd=0.0, integral_limit=0.3)
        for _ in range(100):
            output = pid.update(1.0, 0.1)
        self.assertAlmostEqual(output, 0.3)

    def test_derivative_responds_to_change(self):
        pid = PIDController(kp=0.0, ki=0.0, kd=1.0)
        self.assertEqual(pid.update(0.0, 0.1), 0.0)
        self.assertAlmostEqual(pid.update(0.1, 0.1), 1.0)

    def test_reset(self):
        pid = PIDController(kp=1.0, ki=1.0, kd=1.0)
        pid.update(1.0, 0.1)
        pid.reset()
        self.assertAlmostEqual(pid.update(0.0, 0.1), 0.0)

    def test_bad_dt(self):
        with self.assertRaises(ValueError):
            PIDController(1, 0, 0).update(0.1, 0.0)


class TestTrackAndSensor(unittest.TestCase):
    def test_line_at_zero(self):
        self.assertAlmostEqual(Track().line_y(0.0), 0.0)

    def test_sensor_error_sign(self):
        track = Track(amplitude=0.0)  # straight line along y=0
        robot = Robot(x=0.0, y=0.2, heading=0.0)  # robot left of line
        self.assertLess(sensor_error(robot, track), 0)  # steer right
        robot.y = -0.2
        self.assertGreater(sensor_error(robot, track), 0)  # steer left

    def test_sensor_quantised(self):
        track = Track(amplitude=0.0)
        robot = Robot(x=0.0, y=0.137, heading=0.0)
        error = sensor_error(robot, track)
        self.assertAlmostEqual(error / 0.02, round(error / 0.02))


class TestSimulation(unittest.TestCase):
    def test_tuned_pid_completes_track(self):
        result = simulate(PIDController(kp=2.2, ki=0.05, kd=0.35))
        self.assertTrue(result.completed)
        self.assertGreaterEqual(result.final_x, 30.0)
        self.assertLess(result.rms_error, 0.15)

    def test_no_control_loses_line(self):
        result = simulate(PIDController(kp=0.0, ki=0.0, kd=0.0))
        self.assertFalse(result.completed)

    def test_pid_beats_p_only(self):
        p_only = simulate(PIDController(kp=1.2, ki=0.0, kd=0.0))
        pid = simulate(PIDController(kp=2.2, ki=0.05, kd=0.35))
        self.assertLess(pid.rms_error, p_only.rms_error)


if __name__ == "__main__":
    unittest.main()
