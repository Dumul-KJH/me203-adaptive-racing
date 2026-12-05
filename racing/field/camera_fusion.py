"""Opt-in field-only camera/sonar fusion. No hardware or safety authority."""
import math

from racing.interfaces import RangeSample, RangeStatus, SensorData
from racing.fusion.camera_model import CameraPose
from racing.fusion.perception import WallPerception


def calibration_snapshot(sensors, captured, max_age=.10, max_skew=.075):
    """Immutable raw samples from the prior control tick; never wait for sonar."""
    if sensors is None:
        return None
    def usable(s):
        return s.fresh(captured,max_age)
    missing=RangeSample(captured,RangeStatus.MISSING)
    l,f,r=(sensors.left,sensors.front,sensors.right)
    pair=(usable(l) and usable(r)
          and abs(l.captured_at_s-r.captured_at_s)<=max_skew
          and min(l.distance_m,r.distance_m)>=.10)
    return SensorData(l if pair else missing, f if usable(f) else missing,
                      r if pair else missing)


class GuardedWallPerception(WallPerception):
    """Constrain pose updates to compatible observations near resting pose.

    A consistent central wall cluster is an association heuristic, not a
    guarantee of obstacle identity. Raw sonar remains independent of this fit.
    """
    def reset(self):
        super().reset()
        self._front_used=None
        self._side_used=None

    def _front_wall_pitch(self,pixels,sensors,now_s):
        p=self.p
        if (sensors is None or p.front_sensor_ahead_of_lens_m is None
                or not sensors.front.fresh(now_s,p.front_pitch_max_age_s)
                or sensors.front.captured_at_s==self._front_used):
            return None
        target=sensors.front.distance_m+p.front_sensor_ahead_of_lens_m
        pose=CameraPose(self.pitch,self.roll,self.height)
        ranges=[]
        for u,v in pixels:
            g=self.cam.ground_from_pixel(u,v,pose)
            if g is not None and abs(math.atan2(g[1],g[0]))<=p.front_cone_rad:
                ranges.append(math.hypot(*g))
        # Require multiple nearby projected points, not a single shadow/edge,
        # and an already plausible range match before fitting pitch.
        if (len(ranges)<3 or max(ranges)-min(ranges)>.12
                or abs(min(ranges)-target)>.12):
            return None
        result=super()._front_wall_pitch(pixels,sensors,now_s)
        if result is not None:
            self._front_used=sensors.front.captured_at_s
        return result

    def _ultrasonic_walls(self,sensors,now_s):
        result=super()._ultrasonic_walls(sensors,now_s)
        if result is None:
            return None
        pair=(sensors.left.captured_at_s,sensors.right.captured_at_s)
        if (self._side_used is not None
                and not all(a>b for a,b in zip(pair,self._side_used))):
            return None
        self._side_used=pair
        return result


def camera_lead_command(track,left,right,front,angle,steer,us_steer,normal,
                        stop,entry,max_steer):
    """Use camera path steering only on observed, clear ordinary geometry.

    Preserve existing committed-turn/C6 policy at the caller. A missing,
    ambiguous or opposed path never replaces the baseline steering.
    """
    if (not normal or track is None or not track.valid or track.confidence<.6
            or len(track.centerline)<3
            or any(v is None for v in (left,right,front,angle,steer,us_steer,
                                       track.curvature_inv_m))
            or min(left,right)<.11 or front<=stop+.10):
        return None
    k=track.curvature_inv_m
    if (k==0. and track.corner_distance_m is None
            and len(track.left_boundary)>=2 and len(track.right_boundary)>=2
            and track.heading_error_rad is not None and abs(track.heading_error_rad)<=.20
            and track.lateral_error_m is not None
            and abs(track.lateral_error_m-(left-right)/2)<=.07
            and abs(angle)<=.28 and abs(steer)<=.25 and front>=.60):
        # Camera sets heading and the near wall distances supply lateral feedback.
        result=.65*angle+.35*us_steer
        return "straight",max(-.18,min(.18,result))
    if (track.corner_distance_m is None or not .15<=track.corner_distance_m<=.60
            or front>entry or abs(angle)<.10 or abs(k)<.8):
        return None
    direction=1 if angle>0 else -1
    if direction*k<=0 or direction*(left-right)<-.025 or direction*steer<-.08:
        return None
    amount=min(.75*max_steer,max(.10,abs(angle)))
    return ("left" if direction>0 else "right"),direction*max(direction*steer,amount)
