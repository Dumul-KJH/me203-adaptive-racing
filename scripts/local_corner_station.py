"""Prepare or collect stationary sonar observations; motor/servo never opened.
Default prints a plan, no GPIO. Real collection requires explicit --collect,
--measurements and surveyed --pose. Run manually only with stationary car.
"""
import argparse,csv,json,math,time
from pathlib import Path

STATIONS=[dict(id='approach60',pose=[-.60,0,0],reason='first front cue / incoming-wall association'),
          dict(id='approach20',pose=[-.20,0,0],reason='side echo transition / turn-in ambiguity'),
          dict(id='approach20_yaw',pose=[-.20,0,.05],reason='separate heading from lateral ambiguity'),
          dict(id='inside',pose=[.20,.15,.80],reason='arc association and wide returns'),
          dict(id='exit',pose=[.38,.65,math.pi/2],reason='exit tangent / wide echo recovery')]


def collect(hw,station,pose,triplets=10):
    if hw.car is not None or hw.camera is not None:raise RuntimeError('sensor-only hardware required')
    rows=[]
    for i in range(triplets*3):
        name=('left','front','right')[i%3];q=hw.sonar.read(name)
        rows.append(dict(sensor=name,captured_at_s=q.captured_at_s,status=q.status.value,distance_m=q.distance_m))
        hw.sleep(.032)
    return dict(station=station,surveyed_pose=pose,pose_convention='rear axle; tangent origin, x forward/y left/yaw left radians',samples=rows,motor_opened=False,physical_completion_verified=False)

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--collect',action='store_true');ap.add_argument('--pc-fake',action='store_true');ap.add_argument('--station',choices=[s['id'] for s in STATIONS]);ap.add_argument('--pose',nargs=3,type=float);ap.add_argument('--measurements',type=Path);ap.add_argument('--out',type=Path);a=ap.parse_args()
    if not a.collect:
        print(json.dumps(dict(stations=STATIONS,excluded_redundant=['approach40','tangent'],note='Optional stationary association calibration only; not a mandatory shadow test or per-corner prerequisite for future automated V2. Nominal poses, camera unused, ten triplets each.'),indent=2));raise SystemExit(0)
    if not a.station or not a.out:ap.error('--station and --out required')
    if a.out.exists():ap.error('output exists; choose new file')
    if not a.pc_fake and (not a.measurements or a.pose is None):ap.error('real collection requires actual measurements and surveyed --pose')
    import sys
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
    from racing.field.hardware import open_hardware
    from racing.fusion.params import HardwareParams
    hwparams=HardwareParams()
    if not a.pc_fake:
        data=json.loads(a.measurements.read_text())
        if not data['checks']['sensor_wiring_verified']:ap.error('sensor wiring not verified')
        for name,pins in hwparams.ultrasonic_pins(True).items():
            if tuple(data['ultrasonic']['wiring'][name])!=pins:ap.error('wiring mismatch: '+name)
    hw=open_hardware(a.pc_fake,dry=True,motor=False,camera=False,sensors=('left','front','right'),hw=hwparams,max_range_m=1.)
    try:result=collect(hw,a.station,a.pose)
    finally:hw.close()
    a.out.parent.mkdir(parents=True,exist_ok=True);a.out.write_text(json.dumps(result,indent=2))
