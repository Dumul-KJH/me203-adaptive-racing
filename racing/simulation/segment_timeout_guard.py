"""Simulation-only model clearance for unavailable front echoes.

No TIMEOUT is converted to a distance. Model clearance assumes a static
nominal track, correct posterior and provisional braking envelope. It
cannot detect unexpected obstacles; this is NOT a real-world safety proof.
"""
import math
import numpy as np
from scipy.spatial import cKDTree

from racing.simulation.measured_track import samples
from racing.simulation.segment_closed_loop import DISKS, DISK_RADIUS
from racing.simulation.segment_raceline import WHEELBASE, speed


class MapTimeoutGuard:
    def __init__(self,model,dimensions):
        self.model=model
        self.width=dimensions.width
        self.cloud=cKDTree(np.asarray([p[:2] for p in samples(dimensions,.005)]))

    def check(self,pf,steer,previous_steer,duty,v_est,accepted_side,preview_s=0.):
        # Require side evidence independent of the absent front echo.
        if pf is None or pf.lost or accepted_side<1:
            return False,"no_side_localization"
        mean=pf.w@pf.p
        std=np.sqrt(pf.w@((pf.p-mean)**2))
        if std[0]>.35 or std[1]>.055 or std[2]>.28:
            return False,"posterior_wide"
        # Stratified weighted posterior samples, plus mean. Model-based
        # check, not a formal bound over every possible state.
        c=np.cumsum(pf.w);c[-1]=1.
        ids=np.searchsorted(c,(np.arange(32)+.5)/32)
        poses=np.vstack((pf.p[ids],mean))
        pos,yaw=self.model.pose(poses)
        # Travel under 140ms observation delay plus provisional braking.
        # Upper speed uses recent nominal duty and estimated speed margin.
        v=max(speed(duty),v_est)*1.15
        travel=v*(.14+preview_s)+v*v/(2*3.)+.025
        n=max(1,math.ceil(travel/.025))
        ds=travel/n
        # Cover held previous steering and the rate-limited new command.
        for goal in (previous_steer,steer):
            xy=pos.copy(); h=yaw.copy(); a=previous_steer
            for i in range(n+1):
                disks=xy[:,None,:]+DISKS[None,:,None]*np.stack((np.cos(h),np.sin(h)),axis=1)[:,None,:]
                gap=self.width/2-DISK_RADIUS-self.cloud.query(disks.reshape(-1,2))[0].reshape(len(poses),-1).max(axis=1)
                if np.quantile(gap,.05)<.025:
                    return False,"predicted_braking_gap"
                if i<n:
                    a+=float(np.clip(goal-a,-6*ds/max(v,.10),6*ds/max(v,.10)))
                    dh=ds*math.tan(a)/WHEELBASE
                    xy+=ds*np.stack((np.cos(h+dh/2),np.sin(h+dh/2)),axis=1)
                    h+=dh
        return True,"nominal_map_braking_clear"
