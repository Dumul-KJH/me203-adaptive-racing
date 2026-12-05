"""Image-space wall-shape cues: no inverse projection or absolute range."""
from collections import deque
from dataclasses import dataclass, fields
from statistics import median

from racing.interfaces import TrackState


@dataclass(frozen=True)
class ImageCue:
    direction: int = 0
    bilateral: bool = False
    left_span: int = 0
    right_span: int = 0
    center_row: float = 0.


@dataclass(frozen=True)
class ImageTrackState(TrackState):
    image_cue: ImageCue = ImageCue()
    perception_mode: str = ""


def with_image_cue(track, cue, perception_mode=""):
    return ImageTrackState(**{f.name:getattr(track,f.name) for f in fields(TrackState)},
                           image_cue=cue,perception_mode=perception_mode)


class ImageCornerTracker:
    def __init__(self):
        self.history=deque()
        self.last=None
        self.direction=0
        self.count=0
        self.bilateral_count=0

    def update(self, columns, width, height, stamp):
        # Normalize to the current 320x240 / 6-pixel sampling convention.
        points=[(320*u/width,240*v/height) for u,v in columns if v is not None]
        if self.last is not None and (stamp<=self.last or stamp-self.last>.18):
            self.history.clear()
            self.count=self.direction=self.bilateral_count=0
        self.last=stamp
        while self.history and stamp-self.history[0][0]>1.5:
            self.history.popleft()
        l=[y for x,y in points if x<125]
        r=[y for x,y in points if x>195]
        m=[y for x,y in points if 125<=x<=195]
        if len(l)<16 or len(r)<16 or len(m)<8:
            self.history.clear()
            self.count=self.direction=self.bilateral_count=0
            return ImageCue()
        center=median(m)
        ls=sum(y>=center+2 for y in l)
        rs=sum(y>=center+2 for y in r)
        flat=max(m)-min(m)<=5
        both=(flat and min(ls,rs)>=7 and median(l[:4])-center>=3
              and median(r[-4:])-center>=3
              and median(l[:4])-median(l[-4:])>=3
              and median(r[-4:])-median(r[:4])>=3)
        direction=0
        if self.history and flat:
            ref_l=max(a for _,a,_,_ in self.history)
            ref_r=max(b for _,_,b,_ in self.history)
            ref_y=min(y for _,_,_,y in self.history)
            if min(ref_l,ref_r)>=9 and center>=ref_y+2:
                if ls<=.45*ref_l and rs>=max(5,.5*ref_r) and rs>=ls+3:
                    direction=1
                elif rs<=.45*ref_r and ls>=max(5,.5*ref_l) and ls>=rs+3:
                    direction=-1
        if direction and direction==self.direction:
            self.count+=1
        else:
            self.direction=direction
            self.count=1 if direction else 0
        self.bilateral_count=self.bilateral_count+1 if both and not direction else 0
        if both and not direction:
            self.history.append((stamp,ls,rs,center))
        return ImageCue(direction if self.count>=2 else 0,
                        self.bilateral_count>=2,ls,rs,center)


class ImageTurnMemory:
    """Do not accept an opposite visual turn before confirmed corridor recovery."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.direction=0
        self.at=float("-inf")
        self.confirmed=False
        self.exiting=False
        self.exit_stamp=None
        self.exit_count=0

    def observe_turn(self, direction, now):
        if direction:
            self.direction=direction
            self.at=now
            self.confirmed=True
            self.exiting=False
            self.exit_stamp=None
            self.exit_count=0
        elif now-self.at>6.0 and self.direction:
            self.reset()

    def entry(self, cue, now):
        direction=cue.direction
        if self.confirmed or (direction and self.direction and direction!=self.direction):
            return 0
        if direction:
            self.direction=direction
            self.at=now
            self.exiting=False
            return direction
        if self.direction and now-self.at<=.30:
            inner,outer=(cue.left_span,cue.right_span) if self.direction>0 else (cue.right_span,cue.left_span)
            if inner<=5 and outer>=5 and outer-inner>=3:
                return self.direction
        return 0

    def exit(self, eligible, stamp):
        if not eligible or stamp is None or not (self.confirmed or self.exiting):
            self.exit_stamp=None
            self.exit_count=0
            self.exiting=False
            return False
        if self.exit_stamp is None or stamp>self.exit_stamp:
            self.exit_stamp=stamp
            self.exit_count=min(2,self.exit_count+1)
        elif stamp<self.exit_stamp:
            self.exit_stamp=None
            self.exit_count=0
            self.exiting=False
            return False
        if self.exit_count>=2:
            self.direction=0
            self.confirmed=False
            self.exiting=True
        return self.exiting


class ImageEntryHandoff:
    """Bounded steering continuity, separate from the corner direction memory.

    Start only on the old strong geometry; continue with current weaker
    but compatible geometry. Never hold through a stale or opposite cue,
    a near wall, or a committed sonar turn.
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self.direction=0
        self.started=None
        self.last_cue=None
        self.last_frame=None

    def update(self, cue, stamp, now, proposed, start_ok, continue_ok):
        if self.direction:
            direction=self.direction
            if (not continue_ok or cue is None or cue.bilateral
                    or cue.direction not in (0,direction)
                    or now-self.started>.65 or now-self.last_cue>.22
                    or stamp is None or stamp<self.last_frame):
                return 0
            if cue.direction==direction and stamp>self.last_frame:
                self.last_cue=now
            self.last_frame=stamp
            inner,outer=(cue.left_span,cue.right_span) if direction>0 else (cue.right_span,cue.left_span)
            if cue.direction==direction or (outer>=5 and outer-inner>=3):
                return direction
            return 0
        if start_ok and proposed and cue is not None and cue.direction==proposed and stamp is not None:
            self.direction=proposed
            self.started=self.last_cue=now
            self.last_frame=stamp
            return proposed
        return 0

    def pending(self,now):
        return bool(self.direction and now-self.started<=.65)


def entry_clearance(direction,left,right,front,stop,entry,near,normal,steer,continuing):
    """No alteration of the downstream raw near-wall / stop protection."""
    if (direction not in (-1,1) or not normal
            or any(v is None for v in (left,right,front,steer))
            or not stop+.10<front<=entry):
        return False
    inner,outer=(left,right) if direction>0 else (right,left)
    if min(inner,outer)<max(.10 if continuing else .12,near+.02):
        return False
    return (inner-outer>=(-.045 if continuing else -.025)
            and (continuing or direction*steer>=-.08))
