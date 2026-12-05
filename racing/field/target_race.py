"""Opt-in target-speed controller. Uses measured duty rows, not guessed PWM/speed.

C6 yaw is an integral of applied commands, NOT odometry or map localization.
The map-derived speed goals are hypotheses; the independent supervisor remains.
"""
import math
from racing.field.side_turn_v4 import SideTurnV4


class DutyCurve:
    def __init__(self, rows, cap_pct):
        self.rows = sorted((float(r['duty_pct']), float(r['speed_mps']))
                           for r in rows if r.get('speed_mps') and r.get('coast_stop_m')
                           and 0 < r['duty_pct'] <= cap_pct and
                           math.isfinite(r['coast_stop_m']) and r['coast_stop_m']>0)
        if (not self.rows or self.rows[-1][0] != cap_pct or
                any(not math.isfinite(d+v) or v <= 0 for d,v in self.rows) or
                any(a[0]>=b[0] or a[1]>=b[1] for a,b in zip(self.rows,self.rows[1:]))):
            raise ValueError('target mode needs monotonic measured speed/coast rows including the exact cap')
        self.rows.insert(0, (0.,0.))

    def speed(self, duty):
        for (a,x),(b,y) in zip(self.rows,self.rows[1:]):
            if duty <= b:
                return x+(y-x)*max(0.,duty-a)/(b-a)
        return self.rows[-1][1]

    def command(self, speed):
        for (a,x),(b,y) in zip(self.rows,self.rows[1:]):
            if speed <= y:
                return (a+(b-a)*max(0.,speed-x)/(y-x))/100.
        return self.rows[-1][0]/100.


def planned_speed(curvature, corner_distance):
    """Model-only targets: 1.8 m/s straight, 1.3 m/s corner, a_lat=3."""
    corner_cap=min(1.3, math.sqrt(3./max(abs(curvature),1e-9)))
    if corner_distance is None:
        return corner_cap
    return min(1.8, math.sqrt(corner_cap**2+2*1.5*max(0.,corner_distance-.25)))


class TargetRace(SideTurnV4):
    def __init__(self, params, rows, cap_pct):
        self.curve=DutyCurve(rows,cap_pct)
        super().__init__(params,cap_pct/100.)

    def reset(self):
        super().reset()
        self._applied=None
        self._yaw=0.
        self._vision=None
        self._pace_pairs=0
        self._pace_stamp=None
        self._pace_mode=''

    def mapped(self, now, duty, wheel):
        previous=self._applied
        if self._c6_since is not None and previous is not None:
            t,d,w=previous
            dt=now-max(t,self._c6_since)
            if 0 < dt <= .25 and d>0 and w is not None:
                self._yaw+=self.curve.speed(d)*math.tan(w)*dt/self.p.vehicle.wheelbase_m
        self._applied=(now,duty,wheel)

    def step(self,sensors,track,now_s):
        self._vision=track
        self._pace_mode=''
        out=super().step(sensors,track,now_s)
        if self._pace_mode and out.motor_pwm>0:
            self.debug.mode=self._pace_mode
        return out

    def _ultrasonic_only_steer(self,now_s,front,left,right,offset,opening,us_steer):
        old=self._c6_since
        self._turn_feedforward=None
        steer=super()._ultrasonic_only_steer(now_s,front,left,right,offset,opening,us_steer)
        if self._c6_mode=='C6_PREPARE' and self._left_frames<2 and self._normal(left,right):
            self._c6_prepare_until=-1.
            self._c6_mode=''
            self._assist=False
            return us_steer
        if old is None and self._c6_since is not None:
            self._yaw=0.
        # A momentary pair of normal side distances is not proof of a completed turn.
        if old is not None and self._c6_since is None and self._yaw<getattr(self, 'c6_exit_yaw', .9):
            self._c6_since=old
            self._c6_exit_count=0
            self._c6_exit_pair=None
            self._c6_mode='C6_RECENTER'
            self._assist=True
        if self._c6_since is not None and self._yaw>1.95:
            return None
        # On the actual V4 trace camera curvature became positive only AFTER
        # the first left opening. Use that fresh corroboration during the turn,
        # not a predicted map position or a timeout alone.
        v=self._vision
        camera_left=(self._left_frames>=2 and self._cam_angle is not None and self._cam_angle>.065 and
                     v is not None and v.confidence>=.6 and
                     v.corner_distance_m is not None and v.corner_distance_m<=.45)
        if (self._c6_since is not None and now_s-self._c6_since<=5. and self._yaw<1.45
                and camera_left and left is not None and right is not None
                and left>=.10 and right>=.08 and front is not None
                and front>self.p.speed.front_stop_m+.05 and steer is not None):
            self._turn_dir=1
            self._turn_feedforward=.85*self.p.vehicle.max_steering_rad
            self._c6_mode='C6_CAMERA_HOLD'
            self._assist=True
            self._slow_until=now_s+.35
            return max(steer,self._turn_feedforward)
        return steer

    def _target_pwm(self,sensors,track,dbg,front,steer):
        target=super()._target_pwm(sensors,track,dbg,front,steer)
        if target is None or not self._armed:
            self._pace_pairs=0
            return target
        v=self._vision
        l=sensors.left.distance_m if dbg.left_ok else None
        r=sensors.right.distance_m if dbg.right_ok else None
        angle=self._camera_steer(v) if v is not None and self._camera_ok(v,self._prev_now) else None
        cam_ok=angle is not None and v.confidence>=.4
        clear=front is not None and front>=max(.65,self.p.speed.front_stop_m+.15)
        straight=(clear and cam_ok and abs(angle)<.12 and
                  v.corner_distance_m is not None and v.corner_distance_m>=.6 and
                  abs(v.curvature_inv_m or 0.)<.8 and self._normal(l,r) and
                  min(l,r)>=.10 and abs(l-r)<=.06 and abs(steer)<.12 and
                  not dbg.near_wall and not self._candidate and not self._turn_dir and
                  not self._uncertain and not self._assist and self._c6_since is None and
                  self._prev_now>=self._slow_until)
        stamp=(sensors.left.captured_at_s,sensors.right.captured_at_s)
        if not straight:
            self._pace_pairs=0
            self._pace_stamp=None
        elif self._pace_stamp is None or all(a>b for a,b in zip(stamp,self._pace_stamp)):
            self._pace_pairs+=1
            self._pace_stamp=stamp
        if self._pace_pairs>=3:
            self._pace_mode='TARGET_STRAIGHT'
            return self.curve.command(planned_speed(v.curvature_inv_m or 0.,v.corner_distance_m))
        # Only an independently confirmed ordinary turn may use the model
        # corner pace. C6/uncertain or conflicting evidence stays at fallback.
        if (clear and self._c6_since is None and self._turn_dir and not self._assist
                and not dbg.near_wall and l is not None and r is not None and min(l,r)>=.08
                and cam_ok and v.confidence>=.6 and self._turn_dir*angle>.12):
            k=max(abs(math.tan(steer)/self.p.vehicle.wheelbase_m),abs(v.curvature_inv_m or 0.))
            self._pace_mode='TARGET_CURVE'
            return self.curve.command(planned_speed(k,None))
        return min(target,.30)
