import unittest
from racing.simulation.course_path_guard import CoursePathGuard,PathConfig,branches

LEFT=[(.30,.045),(.35,.075),(.40,.12),(.45,.17)]
RIGHT=[(x,-y) for x,y in LEFT]
STRAIGHT=[(.30,0.),(.35,0.),(.40,0.),(.45,0.)]


class GuardTests(unittest.TestCase):
    def guard(self,known=True):
        return CoursePathGuard(.18,.55,.318,.20,.10,known_start=known)

    def tick(self,g,t,points=LEFT,corner=.25,curvature=1.,frame=None,pwm=.25,steer=-.15,near=0,front=.8,side_status="ok",wheel=.25):
        frame=t if frame is None else frame
        ranges={"left":(t,side_status,.15 if side_status=="ok" else None),
                "right":(t,"ok",.15),"front":(t,"ok",front)}
        r=g.step(t,frame,points,corner,curvature,ranges,pwm,steer,near)
        g.record_applied(t,25. if pwm else 0.,wheel)
        return r

    def activate(self,g):
        self.tick(g,0.)
        self.tick(g,.04)
        r=self.tick(g,.08)
        self.assertTrue(r["active"])
        return r

    def test_disconnected_opposing_branches(self):
        pts=LEFT+[(.55,-.21),(.60,-.24),(.65,-.25)]
        b=branches(pts,.18,.55)
        self.assertEqual({q["sign"] for q in b},{-1,1})

    def test_known_start_and_distinct_frame_required(self):
        g=self.guard()
        self.tick(g,0.)
        self.tick(g,.04,frame=0.)
        r=self.tick(g,.08,frame=0.)
        self.assertFalse(r["active"])
        self.assertFalse(self.tick(g,.12)["active"])
        self.assertTrue(self.tick(g,.16)["active"])
        g=self.guard(False)
        for t in (0.,.04,.08):
            r=self.tick(g,t)
            self.assertEqual(r["steering_rad"],-.15)
            self.assertIsNone(r["expected_corner"])

    def test_bounded_hold_and_no_override_stop(self):
        g=self.guard()
        r=self.activate(g)
        self.assertGreater(r["steering_rad"],0)
        r=self.tick(g,.12,RIGHT)
        self.assertEqual(r["reason"],"brief_hold")
        r=self.tick(g,.16,RIGHT,pwm=0.)
        self.assertEqual(r["motor_pwm"],0.)
        self.tick(g,.20,RIGHT)
        r=self.tick(g,.24,RIGHT)
        self.assertEqual(r["reason"],"ambiguous_path")
        self.assertEqual(r["motor_pwm"],0.)

    def test_safety_priority(self):
        g=self.guard()
        self.activate(g)
        self.assertEqual(self.tick(g,.12,near=1)["steering_rad"],-.15)
        self.assertEqual(self.tick(g,.16,front=.19)["motor_pwm"],0.)
        self.assertEqual(self.tick(g,.20,side_status="timeout")["motor_pwm"],0.)

    def test_missing_mapping_loses_hypothesis(self):
        g=self.guard()
        self.activate(g)
        r=g.step(.12,.12,LEFT,.25,1.,{n:(.12,"ok",.8 if n=="front" else .15) for n in ("left","front","right")},.25,.2)
        self.assertEqual(r["reason"],"compatible_branch")
        r=g.step(.16,.16,LEFT,.25,1.,{n:(.16,"ok",.8 if n=="front" else .15) for n in ("left","front","right")},.25,.2)
        self.assertIsNone(r["expected_corner"])

    def test_s_transition_requires_motion_and_exit_evidence(self):
        g=self.guard()
        g.index=3  # explicit synthetic starting hypothesis at C4
        self.activate(g)
        for i in range(3,76):
            t=i*.04
            self.tick(g,t,wheel=.30)
        self.assertGreaterEqual(g.yaw,.85)
        r=self.tick(g,3.04,RIGHT,wheel=.30)
        self.assertEqual(r["expected_corner"],4)
        r=self.tick(g,3.08,RIGHT,wheel=.30)
        self.assertEqual(r["reason"],"exit_candidate")
        self.assertEqual(r["expected_corner"],5)
        self.assertEqual(r["expected_direction"],-1)
        self.assertFalse(r["physical_position_verified"])

    def test_invalid_config(self):
        with self.assertRaises(ValueError):
            PathConfig(hold_s=2.)


if __name__=="__main__":unittest.main()
