"""Bounded image-shape-led corner steering experiment, not localization."""
import math


class CameraCornerControl:
    """One bounded visual turn attempt per known corner.

    Fresh directional image evidence authorizes the turn; side echoes
    veto or correct it. A confirmed sonar turn retains its steering authority.
    No motion is authorized by the map or a timer alone.
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self.started=None
        self.last_directional=None
        self.last_frame=None
        self.direction=0
        self.finished=False
        self.stage="approach"

    def abort(self):
        if self.started is not None:
            self.finished=True
            self.stage="finished"

    def interrupt(self, committed, progressive):
        # Before a sonar-confirmed turn, a new fresh image observation may
        # start another attempt. Never preserve a stale visual command.
        if progressive and not committed:
            self.reset()
        else:
            self.abort()

    def update(self,*,expected,cue,stamp,now,left,right,front,normal,stop,entry,near,
               baseline,us_steer,max_steer,sonar_direction,
               entry_steer_frac=0.,outside_target=0.,nominal_side_sum=.30):
        if self.finished or expected not in (-1,1):
            return None
        continuing=self.started is not None
        progressive=entry_steer_frac>0
        if progressive:
            self.stage="recover" if continuing else "approach"
        if continuing and (expected!=self.direction or now-self.started>1.8):
            self.abort()
            return None
        if cue is not None and cue.bilateral and continuing:
            if progressive and not sonar_direction and normal:
                # A provisional visual turn may be interrupted by a
                # corridor-like frame, not necessarily by actual exit.
                self.reset()
                self.stage="recover"
            else:
                self.abort()
            return None
        if (cue is None or stamp is None or not 0<=now-stamp<=.15
                or cue.direction not in (0,expected)
                or (self.last_frame is not None and stamp<self.last_frame)
                or sonar_direction not in (0,expected)
                or any(x is None or not math.isfinite(x) for x in
                       (left,right,front,baseline))
                or front<=stop+.10 or (not continuing and front>entry)):
            return None
        inner,outer=(left,right) if expected>0 else (right,left)
        min_gap=max(.10 if continuing else .12,near+.02)
        compatible=normal or (inner-outer>=.035 and inner<=.65)
        clearance=(min(inner,outer)>=min_gap)
        if not continuing and outside_target>0 and normal:
            # A known outside approach can legitimately have 11 cm on
            # the outside, while the inside must still have 12 cm.
            clearance=(inner>=max(.12,near+.02)
                       and outer>=max(.11,near+.025))
        if (not clearance or not compatible
                or (not continuing and not normal and not sonar_direction)
                or inner-outer<(-.045 if continuing else -.025)
                or expected*baseline<(-.15 if continuing else -.08)):
            return None
        a,b=(cue.left_span,cue.right_span) if expected>0 else (cue.right_span,cue.left_span)
        directional=cue.direction==expected
        shape=b>=5 and b-a>=3
        if not shape:
            return None
        if not continuing:
            if not directional:
                return None
            if progressive and not sonar_direction:
                self.stage="prepare"
                # Seeing the bend does not locate the tangent. Require
                # current opening beyond the outside offset, or a nearer
                # front echo with ample inside clearance. This is a
                # conservative heuristic, not a measured corner distance.
                opening=approach_opening(inner,outer,nominal_side_sum,outside_target)
                nearer=(front<=.65 and inner>=max(.12,nominal_side_sum/2+outside_target-.025))
                if not (opening or nearer):
                    return None
            self.started=now
            self.direction=expected
        if directional and (self.last_frame is None or stamp>self.last_frame):
            self.last_directional=stamp
        if self.last_directional is None or now-self.last_directional>.22:
            return None
        self.last_frame=stamp
        self.stage="turn" if sonar_direction else "entry"
        # Image asymmetry sets curvature demand, not metric IPM estimates.
        # Small sonar correction preserves clearance; retain a stronger
        # same-direction baseline (including confirmed ultrasonic turns).
        strength=max(0.,min(1.,(b-a)/max(b,1)))
        fraction=.65+.30*strength
        correction=0. if us_steer is None else max(-.08,min(.08,
                    .20*expected*us_steer/max_steer))
        if entry_steer_frac>0 and not sonar_direction:
            # Camera announces the corner. It does not locate its tangent.
            # Require widening as well as asymmetry beyond the planned offset
            # before increasing steering. Outside bias alone is not an opening.
            width_gain=max(0.,left+right-nominal_side_sum-.02)
            asym_gain=max(0.,inner-outer-2*abs(outside_target)-.025)
            progress=min(1.,width_gain/.08,asym_gain/.10)
            early=entry_steer_frac+(fraction-entry_steer_frac)*progress
            inside_factor=max(0.,min(1.,(inner-.11)/.05))
            amount=max(0.,min(1.,early*inside_factor+correction))*max_steer
            limit=min(1.,early+.04)*max_steer
            return expected*min(limit,max(amount,expected*baseline))
        amount=max(.55,min(1.,fraction+correction))*max_steer
        return expected*min(max_steer,max(amount,expected*baseline))


def approach_opening(inner,outer,nominal_side_sum,outside_target):
    return (inner+outer>=nominal_side_sum+.025
            and inner-outer>=2*abs(outside_target)+.025)


def recover_outside_allowed(direction,left,right,normal,nominal_side_sum,outside_target):
    """Return to outside target only on an independently normal corridor.

    A genuine opening must not be treated as lateral displacement.
    """
    if direction not in (-1,1) or not normal or left is None or right is None:
        return False
    inner,outer=(left,right) if direction>0 else (right,left)
    return not approach_opening(inner,outer,nominal_side_sum,outside_target)


def outside_line(direction,requested,left,right,baseline,kp,max_steer,near):
    """Signed target (positive to right) and bounded steering correction.

    Keep at least 11 cm nominal outside clearance, or more if near-wall
    settings require it. Echo distances are not swept-body clearance.
    """
    if (direction not in (-1,1) or requested<=0
            or any(v is None or not math.isfinite(v) for v in (left,right,baseline))
            or min(left,right)<max(.105,near+.025)):
        return 0.,baseline
    magnitude=min(requested,max(0.,(left+right)/2-max(.11,near+.025)))
    target=direction*magnitude
    correction=max(-.35*max_steer,min(.35*max_steer,kp*target))
    return target,baseline-correction
