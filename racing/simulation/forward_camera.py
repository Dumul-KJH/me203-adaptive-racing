"""Alternative synthetic camera observation model, not pixel-level perception.

Check the forward lens position rather than the rear axle. Skip unseen near
points, retain only the first contiguous visible run, never fill an occlusion.
This fixes a structural limitation of the original geometry surrogate. Real
image calibration and detection error are still not simulated.
"""
import math
from racing.interfaces import TrackState
from racing.simulation.geometry import world,local,ray_hit
from racing.simulation.sensors import SensorRig,in_window


class ForwardCameraRig(SensorRig):
    def _camera(self,t,vehicle,track,cfg,rng):
        if rng.random()<cfg["invalid_probability"] or in_window(t,cfg["invalid_windows"]):
            return TrackState(t)
        s,_=track.project((vehicle.x,vehicle.y))
        origin=world((.21,.005),vehicle.pose)  # approximate existing lens mount
        points=[]
        noise_x,noise_y=rng.gauss(0.,cfg["noise_std_m"]),rng.gauss(0.,cfg["noise_std_m"])
        spacing=cfg["sample_spacing_m"]
        for i in range(1,math.ceil((cfg["range_m"]+.21)/spacing)+1):
            ahead=i*spacing
            if not track.closed and s+ahead>track.length:
                break
            point=track.at(s+ahead)
            x,y=local(point,vehicle.pose)
            lx,ly=x-.21,y-.005
            distance=math.hypot(lx,ly)
            visible=lx>0 and abs(math.atan2(ly,lx))<=cfg["fov_rad"]/2 and distance<=cfg["range_m"]
            if visible:
                direction=((point[0]-origin[0])/distance,(point[1]-origin[1])/distance)
                hit=ray_hit(origin,direction,track.walls,distance)
                visible=hit is None or hit[0]>=distance-1e-8
            if visible:
                points.append((x+noise_x,y+noise_y))
            elif points:
                break
        return TrackState(t,True,centerline=tuple(points),confidence=1.) if points else TrackState(t)
