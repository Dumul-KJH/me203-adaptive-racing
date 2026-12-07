import unittest, csv, json, os, tarfile, io
from dataclasses import dataclass
from types import SimpleNamespace as S
from racing.field.segment_hybrid import pick_command, returned_pair

@dataclass(frozen=True)
class Cmd:
    motor_pwm: float
    steering_rad: float

def p(state='TRACKING',reason='shadow_guard_pass',d=.5,a=.14):
    return S(state=state,reason=reason,guarded=Cmd(d,a))

class TestHybrid(unittest.TestCase):
    def test_localization_stop_does_not_stop_valid_local_controller(self):
        b=Cmd(.30,.30)
        for reason in ('localization_uncertain','localization_recovery_expired','localization_lost'):
            self.assertEqual(pick_command(b,p('STOP',reason,d=0),S(),{'localized':False})[0],b)
    def test_no_override_baseline_stop(self):
        b=Cmd(0.,.22)
        self.assertEqual(pick_command(b,p(),S(),{'localized':True})[0],b)
    def test_map_correction_is_bounded(self):
        b=Cmd(.4,.10)
        c,why=pick_command(b,p(d=.8,a=.18),S(),{'localized':True})
        self.assertEqual(why,'hybrid_raceline');self.assertEqual(c.motor_pwm,.4)
        self.assertAlmostEqual(c.steering_rad,.128)
    def test_opposite_turn_and_near_wall_prefer_baseline(self):
        b=Cmd(.30,.20)
        self.assertEqual(pick_command(b,p(a=-.20),S(turn_dir=1),{'localized':True})[0],b)
        self.assertEqual(pick_command(b,p(a=.22),S(near_wall=1),{'localized':True})[0],b)
    def test_disagreement_or_missing_pose_does_not_modify_baseline(self):
        b=Cmd(.5,.15)
        self.assertEqual(pick_command(b,p(a=.35),S(),{'localized':True})[0],b)
        self.assertEqual(pick_command(b,p(a=.16),S(),{})[0],b)
    def test_recorded_baseline_commands_are_preserved_on_map_failure(self):
        path=os.environ.get('ME203_V6_ARCHIVE')
        if not path: self.skipTest('optional actual V6 archive')
        with tarfile.open(path) as t:
            name=next(n for n in t.getnames() if n.endswith('/control.csv'))
            rows=list(csv.DictReader(io.TextIOWrapper(t.extractfile(name))))
        for row in rows:
            b=Cmd(float(row['motor_pwm']),float(row['steering_rad']))
            d=json.loads(row['detail'])
            out,_=pick_command(b,p('STOP','localization_uncertain',d=0),S(**d),{'localized':False})
            self.assertEqual(out,b)
        self.assertGreater(len(rows),2000)
        print('Recorded V6 commands preserved:',len(rows))

if __name__=='__main__': unittest.main()
