"""Offline topological hints from visual bearing shifts and range trends.

Neither image displacement nor a steering command proves a physical turn.
Known start and direction are hypotheses. Never authorize an actuator here.
"""
from dataclasses import dataclass
import math
from statistics import median


@dataclass(frozen=True)
class Turn:
    direction: int
    start: float
    end: float
    shift: float


class TurnDetector:
    """Group coherent image-bearing shifts; thresholds fitted on one hand lap."""
    def __init__(self):
        self.last=None
        self.block=self.span=self.shift=self.quiet=0.
        self.sign=0
        self.start=self.last_active=0.
        self.bad=0

    def feed(self,t,dt,shift,quality):
        if (not all(math.isfinite(v) for v in (t,dt,shift)) or not .02<=dt<=.4
                or not quality or (self.last is not None and abs(t-self.last-dt)>.05)):
            self.block=self.span=self.shift=self.quiet=0.
            self.sign=0
            self.last=t
            self.bad+=1
            return None
        self.last=t
        self.block+=shift
        self.span+=dt
        if self.span<.5:
            return None
        span,delta=self.span,self.block
        self.span=self.block=0.
        sign=1 if delta/span>.045 else -1 if delta/span<-.045 else 0
        if self.sign and sign!=self.sign:
            self.quiet+=span
            if self.quiet<.95 and (sign==0 or abs(delta)<.06):
                return None
            event=Turn(self.sign,self.start,self.last_active,self.shift) if .65<=abs(self.shift)<=3.6 else None
            self.sign=sign
            self.shift=delta if sign else 0.
            self.start=t-span
            self.last_active=t
            self.quiet=0.
            return event
        if sign:
            if not self.sign:
                self.start=t-span
                self.sign=sign
            self.shift+=delta
            self.last_active=t
            self.quiet=0.
        return None


class Topology:
    ORDER=(1,1,1,1,-1,1)

    def __init__(self,known_start=False):
        self.index=0
        self.cycles=0
        self.lost=not known_start
        self.end=-math.inf

    def accept(self,event):
        if self.lost or event is None:
            return False
        if (not all(math.isfinite(v) for v in (event.start,event.end,event.shift))
                or event.start<self.end or event.end<=event.start
                or event.direction!=self.ORDER[self.index]
                or not .65<=event.direction*event.shift<=3.6):
            self.lost=True
            return False
        self.end=event.end
        self.index+=1
        if self.index==len(self.ORDER):
            self.index=0
            self.cycles+=1
        return True

    @property
    def post_s_candidate(self):
        return not self.lost and self.index==5

    def report(self):
        return dict(next_corner=None if self.lost else self.index+1,
                    expected_direction=None if self.lost else self.ORDER[self.index],
                    post_s_candidate=self.post_s_candidate,sequence_cycles=self.cycles,
                    lost=self.lost,physical_position_verified=False,usable_for_control=False)


class ApproachCue:
    """Independent advisory cues, conditional on a post-S position hypothesis.

    New, distinct, in-range OK reads only; invalid reads mask earlier ones.
    Front approach and left opening require two recent reads and a baseline.
    Never infer free space or an opening from TIMEOUT/absent camera walls.
    """
    def __init__(self):
        self.history={n:[] for n in ('left','front','right')}
        self.last_capture={}
        self.last_now=-math.inf

    def feed(self,now,sensor,captured,status,distance,post_s):
        if (sensor not in self.history or not all(math.isfinite(v) for v in (now,captured))
                or now<self.last_now or captured>now):
            raise ValueError('invalid observation chronology')
        self.last_now=now
        if captured>self.last_capture.get(sensor,-math.inf):
            self.last_capture[sensor]=captured
            value=distance if (status=='ok' and distance is not None and
                    .02<=distance<=1. and now-captured<=.15) else None
            self.history[sensor].append((now,value))
        for n,rows in self.history.items():
            self.history[n]=[(t,v) for t,v in rows if now-t<=2.5]
        def trend(name,delta,limit=None):
            rows=self.history[name]
            recent=[v for t,v in rows[-2:] if now-t<=.3 and v is not None]
            older=[v for t,v in rows[:-2] if v is not None and .3<=now-t<=2.5]
            if len(recent)!=2 or len(older)<3:
                return False
            base=median(older)
            return all(v-base>=delta if limit is None else v<=limit and base-v>=delta for v in recent)
        prepare=bool(post_s and trend('front',.12,.65))
        opening=bool(post_s and trend('left',.05))
        return dict(prepare=prepare,left_opening=opening,corroborated=prepare and opening,
                    usable_for_control=False)
