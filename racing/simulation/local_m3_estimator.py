"""M3 OFFLINE local bounded-cell ensemble. No hardware or global localization.
Cells are sampled boxes, not a certified continuous reachable-set enclosure.
Capture-time updates use saved propagated states, never current-time ray fits.
Truth is never an input to this estimator.
"""
from collections import deque
import itertools,math,time
from functools import lru_cache
import numpy as np
from racing.simulation.local_corner_geometry import predict, MOUNTS
from racing.simulation.c2_temporal import rays
from racing.simulation.local_clearance_compare import advance


@lru_cache(maxsize=1)
def _initial_cells():
    # x,y,h,R,W,speed scale,steering lag,wheel state,velocity state,direction
    return np.array([[x,y,h,r,w,scale,lag,0.,0.,direction]
        for x,y,h in itertools.product((-.70,-.625,-.55,-.475,-.40),(-.04,0,.04),(-.08,0,.08))
        for r,w in ((.36,.42),(.38,.45),(.40,.48))
        for scale,lag in itertools.product((.8,1.,1.2),(.04,.15)) for direction in (1.,-1.)])


def initial_cells():
    # Each estimator owns its state; the immutable template is built once.
    return _initial_cells().copy()

def expected(cells):
    out=np.empty((len(cells),3))
    for direction in (1,-1):
        ix=cells[:,9]==direction
        if ix.any():out[ix]=predict(cells[ix,:5],direction)
    return out


def sensor_predictions(cells,sensor):
    """Same central and +/-5 degree rays, only for the observed sensor.

    Broadcast the direction and beam axis instead of repeating all three
    mounts and both direction subsets. Keep every hypothesis and bound.
    """
    mx,my,yaw=MOUNTS[sensor]
    x,y,h,r,w=cells[:,:5].T
    direction=cells[:,9]
    ox=x+mx*np.cos(h)-my*np.sin(h)
    oy=y+mx*np.sin(h)+my*np.cos(h)
    angles=direction*(h+yaw+np.array([0.,math.radians(-5.),math.radians(5.)])[:,None])
    distance=rays(ox,direction*oy,angles,r,w)
    return np.where((distance>.02)&(distance<=1.),distance,np.nan)


def association(cells,sensor,values=None):
    if values is None:values=expected(cells)[:,sensor]
    mx,my,yaw=MOUNTS[sensor]
    h=cells[:,2];x=cells[:,0]+mx*np.cos(h)-my*np.sin(h)+values*np.cos(h+yaw)
    y=cells[:,9]*(cells[:,1]+mx*np.sin(h)+my*np.cos(h)+values*np.sin(h+yaw))
    # 0 no return, 1 incoming tangent, 2 arc, 3 outgoing tangent.
    return np.where(~np.isfinite(values),0,np.where(x<=0,1,np.where(y>=cells[:,3],3,2)))


class LocalEstimator:
    def __init__(self,window=.5,prior='none',expected_direction=1):
        self.cells=initial_cells();self.active=np.ones(len(self.cells),bool);self.window=window
        self.prior=prior;self.expected_direction=expected_direction;self.direction_released=False
        self.now=0.;self.snapshots=deque([(0.,self.cells.copy())]);self.events=deque();self.last={}
        self.observed=0;self.outliers=0;self.conflicts=0;self.duplicates=0;self.stale=0
        self.latency_ms=[];self.last_residual=np.zeros(len(self.cells));self.association_labels=None
        self.radii=np.array([.039,.021,.041]);self.travel=0.;self.latest_valid=0.;self.veto=''
        self.weights=np.ones(len(self.cells))/len(self.cells)
        self.recompute()

    def propagate(self,now,pwm,wheel):
        dt=now-self.now
        if dt<0:raise ValueError('clock regression')
        if dt>0:
            target=np.interp(pwm,[0,25,30,80,100],[0,.26,.317,1.10,1.45])*self.cells[:,5]
            self.cells[:,8]+=np.clip(target-self.cells[:,8],-3*dt,2*dt)
            self.cells[:,7]+=np.clip((wheel-self.cells[:,7])*np.minimum(1.,dt/self.cells[:,6]),-6*dt,6*dt)
            ds=self.cells[:,8]*dt;dh=ds*np.tan(self.cells[:,7])/.18
            self.cells[:,0]+=ds*np.cos(self.cells[:,2]+dh/2);self.cells[:,1]+=ds*np.sin(self.cells[:,2]+dh/2);self.cells[:,2]+=dh
            self.travel+=float(np.max(ds));self.now=now;self.snapshots.append((now,self.cells.copy()))
            while len(self.snapshots)>2 and self.snapshots[1][0]<now-.95:self.snapshots.popleft()
        self.recompute()

    def capture_states(self,stamp):
        if stamp<self.snapshots[0][0]-1e-9 or stamp>self.now+1e-9:return None
        snaps=list(self.snapshots)
        for (a,p),(b,q) in zip(snaps,snaps[1:]):
            if a-1e-9<=stamp<=b+1e-9:
                alpha=0 if b==a else (stamp-a)/(b-a);return p+alpha*(q-p)
        return snaps[-1][1]

    def update(self,sensor,stamp,status,value=None):
        begin=time.perf_counter()
        if stamp<=self.last.get(sensor,-math.inf):self.duplicates+=1;return 'duplicate'
        captured=self.capture_states(stamp)
        if captured is None:self.stale+=1;return 'outside_capture_buffer'
        self.last[sensor]=stamp
        if status!='ok' or value is None or not math.isfinite(value) or not .02<value<=1.:
            self.recompute();return 'unavailable'
        vals=sensor_predictions(captured,sensor)
        pred=vals[0]
        residual=abs(pred-value)
        # Identical three-ray envelope; only the observed mount is computed.
        finite=np.isfinite(vals)
        lo=np.min(np.where(finite,vals,np.inf),axis=0);hi=np.max(np.where(finite,vals,-np.inf),axis=0)
        error=np.maximum(np.maximum(lo-value,value-hi),0.)
        # 4cm longitudinal, 2cm lateral, .04rad cell extents; broad ray allowance.
        tolerance=.045+.02*self.travel
        penalty=np.minimum(6.,error/tolerance);penalty[~np.isfinite(penalty)]=6.
        self.events.append((stamp,penalty,sensor));self.last_residual=residual;self.observed+=1
        self.association_labels=association(captured,sensor,pred)
        self.latest_valid=self.now
        self.recompute()
        self.latency_ms.append((time.perf_counter()-begin)*1000)
        return 'accepted'

    def recompute(self):
        span=.18 if self.window==0 else self.window
        # Snapshot means latest fresh echo per sensor, not a 1ms capture window.
        # Capture can precede delivery; zero-duration pruning discarded all data.
        while self.events and self.events[0][0]<self.now-span:self.events.popleft()
        if self.window==0:
            latest={event[2]:event for event in self.events}
            self.events=deque(sorted(latest.values(),key=lambda x:x[0]))
        if self.events:
            penalties=np.array([e[1] for e in self.events]);bad=(penalties>1.).sum(axis=0)
            # One isolated echo mismatch cannot permanently delete the true cell.
            active=(bad<=1) & (penalties.mean(axis=0)<1.5)
            if not active.any():active=np.ones(len(self.cells),bool);self.conflicts+=1;self.veto='model_inconsistent'
            else:self.veto=''
            weights=np.exp(-np.minimum(40.,np.minimum(penalties,3.).sum(axis=0)))
        else:active=np.ones(len(self.cells),bool);weights=np.ones(len(self.cells));self.veto='observation_missing'
        if self.prior=='known' and not self.direction_released:
            expected_mask=self.cells[:,9]==self.expected_direction
            # Contradictory real evidence releases even a wrong declared direction.
            if len(self.events)>=3 and active[~expected_mask].any() and not active[expected_mask].any():
                self.direction_released=True;self.conflicts+=1
            else:active &= expected_mask
        if self.prior=='prior':weights*=np.where(self.cells[:,9]==self.expected_direction,4.,1.)
        weights*=active
        if not weights.sum():active=np.ones(len(self.cells),bool);weights=active.astype(float);self.veto='prior_conflict';self.direction_released=True
        self.active=active;self.weights=weights/weights.sum()

    def support(self):return self.cells[self.active]

    def representative(self):
        # Weighted mean is ONLY the pose-first diagnostic; support remains available.
        return np.sum(self.cells*self.weights[:,None],axis=0)

    def ranges(self):
        s=self.support();return np.column_stack((s[:,:8].min(axis=0),s[:,:8].max(axis=0)))

    def loss_reason(self,truth,direction=1):
        """Evaluation-only attribution; no claim of unique physical root cause."""
        s=self.cells;rad=self.radii+np.array([.01,.01,.015])*self.travel
        geom=(abs(s[:,3]-truth[3])<=.020001)&(abs(s[:,4]-truth[4])<=.030001)
        if not geom.any():return 'geometry_mismatch'
        joint=(abs(s[:,:3]-truth[:3])<=rad).all(axis=1)&geom&(s[:,9]==direction)
        if joint[self.active].any():return 'included'
        if joint.any():return 'hypothesis_pruning_or_observation_model'
        return 'initial_grid_coverage' if self.now<.10 else 'motion_propagation_or_cell_discretization'

    def contains(self,truth,direction=1):
        """Evaluation only, sampled cell-box inclusion; not exact continuous coverage."""
        s=self.support();rad=self.radii+np.array([.01,.01,.015])*self.travel
        ok=(abs(s[:,:3]-truth[:3])<=rad).all(axis=1)
        ok&=(abs(s[:,3]-truth[3])<=.020001)&(abs(s[:,4]-truth[4])<=.030001)&(s[:,9]==direction)
        return bool(ok.any())
