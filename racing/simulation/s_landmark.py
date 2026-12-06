"""Offline S-bend landmark hypothesis from command and range history.

No actual yaw or travelled distance measurement. An L/R range imbalance can
also be caused by drift. This is not position confirmation or a motor command.
Thresholds are exploratory, fitted to existing partial runs.
"""
import math


class SLandmark:
    def __init__(self):
        self.now=None
        self.cmd=None
        self.ranges={}
        self.pair_used={}
        self.state='seek_left'
        self.left=self.right=self.travel=0.
        self.left_pairs=self.right_pairs=self.exit_pairs=0
        self.started=None
        self.candidate_at=None
        self.post_travel=0.

    def reset(self):
        self.state='seek_left'
        self.left=self.right=self.travel=0.
        self.left_pairs=self.right_pairs=self.exit_pairs=0
        self.started=None
        self.candidate_at=None
        self.post_travel=0.
        self.pair_used={n:s[0] for n,s in self.ranges.items()}

    def advance(self,t):
        if not math.isfinite(t) or (self.now is not None and t<self.now):
            raise ValueError('invalid event time')
        if self.now is not None and self.cmd is not None:
            stamp,duty,steer=self.cmd
            # Integrate only the command already in force, never a future row.
            if t-stamp>.25:
                self.reset()
                self.cmd=None
            else:
                ds=.317*duty/30*(t-self.now)
                dyaw=ds*math.tan(steer)/.18
                if self.state=='post_s_candidate':
                    self.post_travel+=ds
                elif self.started is not None:
                    self.travel+=ds
                    if self.state=='seek_left':
                        self.left=max(0.,self.left+dyaw)
                    else:
                        self.right=max(0.,self.right-dyaw)
        self.now=t
        if self.state!='post_s_candidate' and self.started is not None and (t-self.started>14 or self.travel>3.5):
            self.reset()
        if self.candidate_at is not None and (t-self.candidate_at>12 or self.post_travel>2.2):
            self.reset()

    def command(self,t,duty,steer):
        self.advance(t)
        if not all(math.isfinite(v) for v in (duty,steer)) or not 0<=duty<=30 or abs(steer)>.38:
            self.reset();self.cmd=None
            return
        self.cmd=(t,duty,steer)
        if self.state=='seek_left' and self.started is None and duty>0 and steer>.10:
            self.started=t
            self.travel=self.left=0.

    def observe(self,t,name,captured,status,distance):
        self.advance(t)
        if name not in ('left','front','right') or not math.isfinite(captured) or captured>t:
            raise ValueError('invalid range observation')
        if name in self.ranges and captured<=self.ranges[name][0]:
            return
        value=distance if status=='ok' and distance is not None and .02<=distance<=1. else None
        self.ranges[name]=(captured,value)
        if value is None or t-captured>.15:
            self.left_pairs=self.exit_pairs=0
            if self.right_pairs<2:self.right_pairs=0
            return
        if self.cmd is None or self.cmd[1]<=0 or self.started is None or self.state=='post_s_candidate':
            return
        if not all(n in self.ranges and self.ranges[n][1] is not None and
                   t-self.ranges[n][0]<=.15 for n in ('left','right','front')):
            return
        if not all(self.ranges[n][0]>self.pair_used.get(n,-math.inf) for n in ('left','right')):
            return
        self.pair_used={n:self.ranges[n][0] for n in ('left','right')}
        l,r,f=(self.ranges[n][1] for n in ('left','right','front'))
        if f<=.30:
            self.reset();return
        steer=self.cmd[2]
        if self.state=='seek_left':
            self.left_pairs=self.left_pairs+1 if l-r>=.10 and steer>.10 else 0
            if self.left>=.45 and self.left_pairs>=2:
                self.state='seek_right';self.right=0.
        else:
            if r-l>=.10 and steer<-.10:
                self.right_pairs+=1
            elif self.right_pairs<2:
                self.right_pairs=0
            if self.right>=.75 and self.right_pairs>=2:
                self.exit_pairs=self.exit_pairs+1 if abs(l-r)<=.12 and steer>=-.06 else 0
                if self.exit_pairs>=2:
                    self.state='post_s_candidate';self.candidate_at=t;self.post_travel=0.

    def report(self):
        return dict(state=self.state,post_s_candidate=self.state=='post_s_candidate',
                    left_command_yaw=self.left,right_command_yaw=self.right,
                    left_pairs=self.left_pairs,right_pairs=self.right_pairs,
                    exit_pairs=self.exit_pairs,candidate_at=self.candidate_at,
                    physical_position_verified=False,usable_for_control=False)
