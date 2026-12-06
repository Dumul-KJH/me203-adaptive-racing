"""Measured-profile rolling local S-connector trajectory planner.

The camera supplies sparse rear-axle-frame centreline observations, not a
global map. A small precomputed lattice fits feasible trajectories to the
observed horizon. No synthetic OPENING arc or unobserved C5 map is trusted.
Curvature bounds are kinematic, not a swept-body collision certificate.
"""
import math
from dataclasses import dataclass
from statistics import median


@dataclass(frozen=True)
class SPath:
    points: tuple
    steering: float
    near_curvature: float
    far_curvature: float
    error_m: float


class SPlanner:
    def __init__(self, wheelbase, maximum, lookahead):
        self.wheelbase=wheelbase
        self.maximum=maximum
        self.lookahead=lookahead
        self.limit=math.tan(maximum)/wheelbase
        self.candidates=[]
        # Continuous curvature ramp: both ordinary arcs and opposite-sign
        # S arcs. Curvature cannot exceed the measured steering envelope.
        for a in range(-4,5):
            for b in range(-4,5):
                k0,k1=a*self.limit/4,b*self.limit/4
                x=y=theta=0.
                points=[]
                for i in range(1,17):
                    s=(i-.5)*.05
                    u=min(1.,max(0.,(s-.20)/.40))
                    k=k0+(k1-k0)*u*u*(3.-2.*u)
                    theta_mid=theta+.025*k
                    x+=.05*math.cos(theta_mid)
                    y+=.05*math.sin(theta_mid)
                    theta+=.05*k
                    points.append((x,y))
                self.candidates.append((k0,k1,tuple(points)))

    @staticmethod
    def _side_cost(path, left, right):
        # Raw side clearances projected by the controller over 150 ms.
        # Score short-horizon lateral motion toward a close wall more
        # strongly than motion away. This is not a body collision check.
        y=path[min(2,len(path)-1)][1]
        cost=0.
        for gap,into in ((left,y),(right,-y)):
            if gap is not None:
                remaining=gap-max(0.,into)
                if into>0. and remaining<.05:
                    return math.inf
                if into>0.:
                    cost+=.009*max(0.,min(1.,(.13-remaining)/.08))*(into/.025)
        return cost

    def opening_probe(self, direction, left, right):
        # A deliberately short directional exploration, not a fit to
        # synthetic OPENING points. The caller certifies fresh evidence,
        # keeps the guard active, and limits the probe to one brief window.
        if direction not in (-1,1) or min(left,right)<.10:
            return None
        best=None
        for k0,k1,path in self.candidates:
            if not (.40*self.limit<=direction*k0<=.65*self.limit
                    and .40*self.limit<=direction*k1<=.75*self.limit):
                continue
            steer=math.atan(self.wheelbase*k0)
            if abs(steer)>self.maximum*.65:
                continue
            cost=self._side_cost(path,left,right)+.001*abs(k1-k0)
            if math.isfinite(cost) and (best is None or cost<best[0]):
                best=(cost,steer)
        return None if best is None else best[1]

    def preview_steering(self, k0, k1, steer, extent, left, right):
        # Anticipate a tightening bend only within the observed horizon.
        # A sign-changing S ramp must not preview across the reversal.
        # The old fit's far curvature at 0.60 m is not evidence if that
        # distance is outside the visible path.
        if k0*k1<0. or abs(k1)<=abs(k0) or k1*steer<0.:
            return steer
        inner=left if k1>0. else right
        if inner is None or inner<.12:
            return steer
        u=max(0.,min(1.,(extent-.20)/.40))
        weight=.60*u
        target=math.atan(self.wheelbase*((1.-weight)*k0+weight*k1))
        if abs(target)>abs(steer):
            return max(-self.maximum,min(self.maximum,target))
        return steer

    def _command_side_cost(self, steer, left, right):
        # Score the actual commanded constant-curvature short arc, too:
        # preview steering is not necessarily the nominal lattice tangent.
        k=math.tan(steer)/self.wheelbase
        pts=tuple((s,0.) if abs(k)<1e-8 else
                  (math.sin(k*s)/k,(1.-math.cos(k*s))/k)
                  for s in (.05,.10,.15))
        return self._side_cost(pts,left,right)

    def plan(self, observations, previous=0., direction=0, *,
             left=None, right=None, observed_direction=0,
             preview=False, allowed_sign=0, turn_only=False):
        pts=tuple((x,y) for x,y in observations
                  if math.isfinite(x) and math.isfinite(y) and x>0.
                  and .15<=math.hypot(x,y)<=.85)
        if len(pts)<3 or min(math.hypot(x,y) for x,y in pts)>.58:
            return None
        extent=max(math.hypot(x,y) for x,y in pts)
        if extent<.75*self.lookahead:
            return None
        # Use only the observed local range, not a guessed complete S.
        count=min(16,max(6,math.ceil(extent/.05)))
        best=None
        for k0,k1,full in self.candidates:
            # C6 is a single known-direction bend, not an S connector.
            # Constrain both curvature knots only for that opt-in fit.
            if turn_only and (direction not in (-1,1)
                              or direction*k0<0. or direction*k1<0.):
                continue
            path=full[:count]
            errors=[min((x-a)**2+(y-b)**2 for a,b in path) for x,y in pts]
            med=median(errors)
            if med>.095**2 or sum(e<=.11**2 for e in errors)<(len(pts)+1)//2:
                continue
            x,y=path[min(len(path)-1,max(0,round(self.lookahead/.05)-1))]
            steer=math.atan2(2*self.wheelbase*y,x*x+y*y)
            steer=max(-self.maximum,min(self.maximum,steer))
            if preview:
                steer=self.preview_steering(k0,k1,steer,extent,left,right)
            # During a pending reversal, search for another geometrically
            # supported candidate instead of forcing the previous angle.
            if allowed_sign and allowed_sign*steer<0.:
                continue
            # Preserve the stronger continuity prior in degraded sensing.
            smooth=.0005 if preview else .002
            cost=sum(min(e,.14**2) for e in errors)/len(errors)+smooth*(steer-previous)**2
            if direction and direction*steer<0:
                cost+=.003
            cost+=max(self._side_cost(path,left,right),
                      self._command_side_cost(steer,left,right)) if preview else self._side_cost(path,left,right)
            # The image tracker already confirms its direction over
            # distinct frames. Penalize near-straight and opposite fits
            # only with adequate side clearance. Still allow a safer
            # straight/away candidate when the inside wall is close.
            if observed_direction in (-1,1):
                inner=left if observed_direction>0 else right
                if inner is not None and inner>=.08:
                    weight=min(1.,max(0.,(inner-.08)/.04))
                    cost+=.012*weight*max(0.,min(2.,(.12-observed_direction*steer)/.12))
            if math.isfinite(cost) and (best is None or cost<best[0]):
                best=(cost,SPath(path,steer,k0,k1,math.sqrt(med)))
        return best[1] if best else None
