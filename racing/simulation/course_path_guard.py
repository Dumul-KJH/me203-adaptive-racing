"""Offline course-aware branch selection. Hints are not pose or free-space proof."""
from dataclasses import dataclass
import math
from statistics import median

ORDER=(1,1,1,1,-1,1)

@dataclass(frozen=True)
class PathConfig:
    gap_m: float=.16
    min_span_m: float=.035
    angle_rad: float=.08
    approach_m: float=.40
    hold_s: float=.15
    confirm_frames: int=2
    exit_yaw_rad: float=.85
    timeout_s: float=6.
    def __post_init__(self):
        if not (.08<=self.gap_m<=.20 and .02<=self.min_span_m<=.10 and .04<=self.angle_rad<=.16
                and .25<=self.approach_m<=.60 and 0<=self.hold_s<=.20
                and type(self.confirm_frames) is int and 2<=self.confirm_frames<=4
                and .65<=self.exit_yaw_rad<=1.2 and 3<=self.timeout_s<=8):
            raise ValueError('invalid path config')


def branches(points,wheelbase,lookahead,cfg=PathConfig()):
    """Split at geometric jumps; never connect or extrapolate disconnected points."""
    out=[]; chain=[]
    def finish():
        if len(chain)<2:return
        span=chain[-1][0]-chain[0][0]
        if span<cfg.min_span_m:return
        angles=[q[1] for q in sorted(chain,key=lambda q:abs(q[0]-lookahead))[:3]]
        angle=median(angles)
        sign=1 if angle>=cfg.angle_rad else -1 if angle<=-cfg.angle_rad else 0
        support=sum(1 for q in chain if sign*q[1]>=cfg.angle_rad) if sign else 0
        if sign and support<2:return
        out.append(dict(angle=angle,sign=sign,count=len(chain),span=span,
                        points=tuple(q[2] for q in chain)))
    for x,y in points:
        r=math.hypot(x,y)
        if not all(math.isfinite(v) for v in (x,y,r)) or x<=0 or r<lookahead*.5 or r>.85:
            finish();chain=[];continue
        a=math.atan2(2*wheelbase*y,r*r)
        if chain and (r<=chain[-1][0] or math.dist((x,y),chain[-1][2])>cfg.gap_m
                or (a*chain[-1][1]<0 and min(abs(a),abs(chain[-1][1]))>=cfg.angle_rad)):
            finish();chain=[]
        chain.append((r,a,(x,y)))
    finish()
    return out


class CoursePathGuard:
    """Known-start course hypothesis. Outputs advisory steering only, never actuates.

    The sequence advances on command-estimated motion plus distinct fresh
    corridor observations. Loss of the hypothesis disables further edits.
    The original supervised stop and side-wall guard always take priority.
    """
    def __init__(self,wheelbase,lookahead,max_steer,front_stop,side_near,*,known_start=False,cfg=PathConfig()):
        if not all(math.isfinite(v) and v>0 for v in (wheelbase,lookahead,max_steer,front_stop,side_near)):
            raise ValueError('invalid vehicle parameters')
        self.wheelbase=wheelbase;self.lookahead=lookahead;self.max_steer=max_steer
        self.front_stop=front_stop;self.side_near=side_near;self.cfg=cfg
        self.index=0;self.lost=not known_start;self.cycles=0
        self.last_now=None;self.last_frame=None;self.last_support=None;self.last_angle=None
        self.started=None;self.confirm=0;self.yaw=0.;self.exit_count=0;self.exit_stamps=None
        self.applied=None

    def record_applied(self,t,duty,wheel):
        if (self.last_now is None or not all(math.isfinite(v) for v in (t,duty,wheel))
                or not self.last_now<=t<=self.last_now+.25 or not 0<=duty<=30 or abs(wheel)>.38
                or (self.applied is not None and self.applied[0]>=self.last_now)):
            raise ValueError('invalid mapped motion history')
        self.applied=(t,duty,wheel)

    def step(self,now,frame,points,corner,curvature,ranges,baseline_pwm,baseline_steer,near_wall=0):
        """ranges maps name -> (capture time, status, metres); no timeout-as-opening."""
        if not math.isfinite(now) or (self.last_now is not None and now<=self.last_now):
            raise ValueError('invalid observation time')
        d=ORDER[self.index]
        if self.last_now is not None and (self.applied is None or self.applied[0]<self.last_now):
            self.lost=True
        if self.last_now is not None and self.applied is not None:
            at,duty,wheel=self.applied
            if not 0<=now-at<=.25:
                self.lost=True
            elif self.started is not None:
                self.yaw=max(0.,self.yaw+d*.317*duty/30*math.tan(wheel)/self.wheelbase*(now-max(at,self.last_now)))
        self.last_now=now
        fresh=math.isfinite(frame) and 0<=now-frame<=.15
        distinct=fresh and (self.last_frame is None or frame>self.last_frame)
        if distinct:self.last_frame=frame
        candidates=branches(points,self.wheelbase,self.lookahead,self.cfg) if fresh else []
        compatible=[b for b in candidates if b['sign']==d]
        best=max(compatible,key=lambda b:(b['count'],b['span']),default=None)
        def value(n):
            t,status,v=ranges[n]
            return v if status=='ok' and v is not None and .02<=v<=1 and 0<=now-t<=.15 else None
        l,f,r=(value(n) for n in ('left','front','right'))
        def result(reason,pwm=baseline_pwm,steer=baseline_steer):
            return dict(reason=reason,motor_pwm=pwm,steering_rad=steer,
                        expected_corner=None if self.lost else self.index+1,
                        expected_direction=None if self.lost else ORDER[self.index],
                        active=self.started is not None and not self.lost,command_yaw_rad=self.yaw,
                        compatible_branches=len(compatible),branches=len(candidates),
                        sequence_cycles=self.cycles,physical_position_verified=False,usable_for_control=False)
        if self.lost:return result('unknown_course')
        if self.started is not None and now-self.started>self.cfg.timeout_s:
            self.lost=True
            return result('turn_timeout',0.)
        if baseline_pwm<=0:
            self.confirm=0
            return result('baseline_stop')
        if near_wall:
            self.confirm=0
            return result('near_wall_priority')
        # A moving, fresh, safe baseline is a prerequisite, not a clearance certificate.
        if f is None or f<=self.front_stop or not fresh or l is None or r is None:
            self.confirm=0
            return result('insufficient_observation',0.) if self.started is not None else result('baseline')
        if min(l,r)<=self.side_near:
            self.confirm=0
            return result('side_priority')
        approach=(corner is not None and math.isfinite(corner) and 0<=corner<=self.cfg.approach_m)
        moving=self.applied is not None and self.applied[1]>0
        if self.started is None:
            if distinct:
                self.confirm=self.confirm+1 if moving and approach and best is not None else 0
            if self.confirm<self.cfg.confirm_frames or best is None or not approach:
                return result('baseline')
            self.started=now;self.yaw=0.;self.exit_count=0;self.exit_stamps=None
        # Release only on a new corridor observation, or the expected opposite
        # S-bend branch after enough command-estimated rotation. No timed replay.
        next_d=ORDER[(self.index+1)%len(ORDER)]
        straight=(curvature is not None and abs(curvature)<.5 and abs(l-r)<.12 and f>=.60
                  and any(b['sign']==0 for b in candidates) and not approach)
        opposite=(next_d!=d and approach and best is None and any(b['sign']==next_d for b in candidates))
        if distinct:
            stamps=tuple(ranges[n][0] for n in ('left','front','right'))
            if self.yaw>=self.cfg.exit_yaw_rad and (straight or opposite):
                if self.exit_stamps is None or all(a>b for a,b in zip(stamps,self.exit_stamps)):
                    self.exit_count+=1;self.exit_stamps=stamps
            else:self.exit_count=0;self.exit_stamps=None
        if self.exit_count>=self.cfg.confirm_frames:
            self.index=(self.index+1)%len(ORDER);self.cycles+=int(self.index==0)
            self.started=None;self.confirm=0;self.last_angle=None;self.last_support=None
            return result('exit_candidate')
        if best is not None:
            if distinct:self.last_support=frame;self.last_angle=best['angle']
            return result('compatible_branch',min(baseline_pwm,.30),d*min(self.max_steer,abs(best['angle'])))
        # Short hold only while fresh ranges remain clear. Repeated frames do
        # not extend the timer. Never hold through a confirmed next S direction.
        if self.last_support is not None and now-self.last_support<=self.cfg.hold_s and not opposite:
            return result('brief_hold',min(baseline_pwm,.30),d*min(self.max_steer,abs(self.last_angle)))
        return result('ambiguous_path',0.)
