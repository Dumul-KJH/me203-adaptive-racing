import unittest
from dataclasses import replace
from racing.field.course_prior import CoursePrior,DIRECTIONS
from racing.field.target_tune import Tuning


def turn(p, direction, at):
    p.observe(at,direction,True,False,None)


def exit_turn(p, at):
    for i in range(3):
        stamp=at+i*.1
        p.observe(stamp,0,True,True,(stamp-.03,stamp))


class CoursePriorTests(unittest.TestCase):
    def test_full_sequence_and_wrap(self):
        p=CoursePrior(1)
        for i,d in enumerate(DIRECTIONS):
            self.assertEqual(p.corner,i+1)
            self.assertTrue(p.allows(d))
            self.assertFalse(p.allows(-d))
            at=2.*i
            turn(p,d,at)
            exit_turn(p,at+.4)
        self.assertEqual(p.corner,1)

    def test_no_count_on_duplicate_or_bad_exit(self):
        p=CoursePrior(1)
        turn(p,1,1.)
        for _ in range(8):
            p.observe(1.4,0,True,True,(1.35,1.4))
        self.assertEqual(p.corner,1)
        p.observe(1.5,0,True,False,None)
        p.observe(1.6,0,True,True,(1.57,1.6))
        p.observe(1.7,0,True,True,(1.67,1.7))
        self.assertEqual(p.corner,1)
        p.observe(1.8,0,True,True,(1.77,1.8))
        self.assertEqual(p.corner,2)

    def test_mismatch_and_right_anchor(self):
        p=CoursePrior(3)
        turn(p,-1,1.)
        self.assertEqual(p.expected,0)
        self.assertFalse(p.allows(1))
        self.assertFalse(p.allows(-1))
        exit_turn(p,1.4)
        self.assertEqual(p.corner,6)
        turn(p,1,2.)
        exit_turn(p,2.4)
        self.assertEqual(p.corner,1)

    def test_stop_mid_turn_loses_sync(self):
        p=CoursePrior(1)
        turn(p,1,1.)
        p.observe(1.1,0,False,False,None)
        exit_turn(p,1.4)
        self.assertEqual(p.corner,0)
        turn(p,1,2.)
        exit_turn(p,2.4)
        self.assertEqual(p.corner,0)
        turn(p,-1,3.)
        exit_turn(p,3.4)
        self.assertEqual(p.corner,6)

    def test_adjacent_s_transition_without_exit(self):
        p=CoursePrior(4)
        turn(p,1,1.)
        turn(p,-1,1.4)
        self.assertEqual(p.corner,0)
        exit_turn(p,1.8)
        self.assertEqual(p.corner,6)

    def test_tuning_opt_in(self):
        self.assertEqual(Tuning().validate().course_prior_start,0)
        self.assertEqual(replace(Tuning(),image_corner=True,course_prior_start=1).validate().course_prior_start,1)
        for opts in (dict(course_prior_start=1),dict(course_prior_start=7),
                     dict(course_prior_start=True)):
            with self.assertRaises(ValueError):
                replace(Tuning(),**opts).validate()


if __name__=="__main__":
    unittest.main()
