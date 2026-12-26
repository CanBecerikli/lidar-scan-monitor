"""Tests that need no sensor. Run: python -m unittest"""
import csv
import io
import unittest

from lidar_monitor import monitor, nearest


class SensorError(Exception):
    pass


class FakeLidar:
    """Fails once in the middle, as the real sensor does after a corrupt packet."""

    def __init__(self):
        self.calls = 0

    def iter_scans(self, max_buf_meas=500):
        self.calls += 1
        yield [(15, 10.0, 900.0), (15, 20.0, 0.0), (15, 30.0, 450.0)]
        if self.calls == 1:
            raise SensorError("Descriptor length mismatch")


class LidarMonitorTest(unittest.TestCase):
    def test_nearest_ignores_zero_distance(self):
        self.assertEqual(nearest([(15, 5.0, 0.0), (15, 90.0, 700.0)]), (90.0, 700.0))

    def test_nearest_of_empty_scan(self):
        self.assertIsNone(nearest([(15, 5.0, 0.0)]))

    def test_keeps_reading_after_a_corrupt_packet(self):
        out = io.StringIO()
        lidar = FakeLidar()
        turns = monitor(lidar, SensorError, csv.writer(out), max_turns=2)
        self.assertEqual(turns, 2)
        self.assertEqual(lidar.calls, 2)
        self.assertEqual(len(out.getvalue().splitlines()), 6)


if __name__ == "__main__":
    unittest.main()
