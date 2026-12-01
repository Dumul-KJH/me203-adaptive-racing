import unittest
from racing.interfaces import ControlCommand, RangeSample, RangeStatus, SensorData, TrackState, STOP_REQUEST
from racing.control.controller import RacingController
from racing.perception.pipeline import process


class ContractTest(unittest.TestCase):
    def test_range_valid(self):
        r = RangeSample(1, RangeStatus.OK, .2)
        self.assertTrue(r.fresh(1.1, .2))
        self.assertFalse(r.fresh(2, .2))
        self.assertFalse(r.fresh(.9, .2))

    def test_invalid_range(self):
        for value in (None, 0, -1, float('inf'), float('nan')):
            with self.assertRaises(ValueError):
                RangeSample(1, RangeStatus.OK, value)
        with self.assertRaises(ValueError):
            RangeSample(1, RangeStatus.TIMEOUT, 0.5)
        self.assertFalse(RangeSample(1, RangeStatus.MISSING).fresh(1, 1))

    def test_track(self):
        t = TrackState(1, True, centerline=((.2, 0.),), confidence=.5)
        self.assertTrue(t.fresh(1.1, .2))
        self.assertFalse(t.fresh(1.3, .2))
        with self.assertRaises(ValueError):
            TrackState(1, True)
        with self.assertRaises(ValueError):
            TrackState(1, False, centerline=((.2, 0.),))

    def test_controls(self):
        for pwm in (-2, 2, float('nan')):
            with self.assertRaises(ValueError):
                ControlCommand(pwm, 0)
        with self.assertRaises(ValueError):
            ControlCommand(0, float('inf'))

    def test_stubs_non_driving(self):
        invalid = RangeSample(1, RangeStatus.MISSING)
        t = process(None, 1)
        self.assertFalse(t.valid)
        self.assertEqual(RacingController().step(SensorData(invalid, invalid, invalid), t, 1), STOP_REQUEST)
