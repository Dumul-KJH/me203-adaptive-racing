import unittest

from racing.field.first_corner_trial import FirstCornerTrial
from racing.field.supervisor import SupervisorParams,SupervisedController,SupervisorStop
from racing.interfaces import RangeSample,RangeStatus,SensorData,TrackState
from racing.simulation.integrated_benchmark import field_hypothesis
from racing.field.experiment import main

LEFT=((.30,.045),(.35,.075),(.40,.12),(.45,.17))
RIGHT=tuple((x,-y) for x,y in LEFT)


class Recorder:
    def __init__(self):self.events=[]
    def event(self,name,detail):self.events.append((name,detail));return True


class TrialTests(unittest.TestCase):
    def setUp(self):
        self.p=field_hypothesis()
        self.rec=Recorder()
        self.trial=FirstCornerTrial(self.p,self.rec)
        self.supervisor=SupervisedController(self.trial,SupervisorParams(.2,.3962))

    def tick(self,t,points=LEFT,front=.8,left=.15,valid=True,stamp=None,record=True):
        def r(v):return RangeSample(t,RangeStatus.OK,v)
        sensors=SensorData(r(left),r(front),r(.15))
        track=TrackState(t if stamp is None else stamp,True,centerline=points,
                         corner_distance_m=.25,curvature_inv_m=1.,confidence=.9) if valid else TrackState(t)
        self.trial.observe_raw(sensors,t)
        out=self.supervisor.step(sensors,track,t)
        if record:self.trial.mapped(t,min(30.,max(25.,100*out.motor_pwm)) if out.motor_pwm>0 else 0.,out.steering_rad)
        return out

    def activate(self):
        for i in range(8):
            out=self.tick(1.+i*.04)
        self.assertTrue(self.trial.intervened)
        self.assertGreater(out.steering_rad,0.)
        return out

    def test_bounded_motion_under_supervisor(self):
        self.activate()
        out=self.tick(1.32,RIGHT)
        self.assertGreater(out.steering_rad,0.)
        self.assertLessEqual(out.motor_pwm,.30)
        self.assertLessEqual(abs(out.steering_rad),self.p.vehicle.max_steering_rad)

    def test_front_stop_and_no_restart(self):
        self.activate()
        with self.assertRaises(SupervisorStop):self.tick(1.32,front=.19)
        with self.assertRaises(SupervisorStop):self.tick(1.36)

    def test_near_wall_stops_instead_of_forcing_turn(self):
        self.activate()
        with self.assertRaises(SupervisorStop):self.tick(1.32,left=.09)

    def test_camera_loss_and_missing_mapping(self):
        self.activate()
        with self.assertRaises(SupervisorStop):self.tick(1.32,valid=False)
        self.supervisor.reset()
        self.tick(2.,record=False)
        with self.assertRaises(SupervisorStop):self.tick(2.04)

    def test_independent_supervisor_can_reject_clearance(self):
        self.supervisor=SupervisedController(self.trial,SupervisorParams(.4,.3962))
        self.tick(1.,front=.35)
        out=self.tick(1.04,front=.35)
        self.assertEqual(out.motor_pwm,0.)

    def test_cli_rejects_unbounded_or_conflicting_trial_before_hardware(self):
        for argv in (["--first-corner-trial"],
                     ["--first-corner-trial","--resume","--profile","slow-08","--camera-control",
                      "--camera-fixed-pitch","--camera-lookahead-m","0.55","--camera-side-near-m","0.10",
                      "--record-video","--max-run-s","60"],
                     ["--first-corner-trial","--pc-fake"]):
            with self.assertRaises(SystemExit) as cm:main(argv)
            self.assertEqual(cm.exception.code,2)


if __name__=="__main__":unittest.main()
