"""Short straight-line PWM probe and explicit external-video measurement entry."""
import argparse
import math
import time
from pathlib import Path


def main(argv=None):
    ap=argparse.ArgumentParser(description=__doc__)
    sub=ap.add_subparsers(dest='cmd',required=True)
    p=sub.add_parser('run')
    p.add_argument('--duty',type=float,required=True)
    p.add_argument('--seconds',type=float,default=1.)
    p=sub.add_parser('record')
    p.add_argument('--duty',type=float,required=True)
    p.add_argument('--speed-mps',type=float,required=True)
    p.add_argument('--coast-m',type=float,required=True)
    p.add_argument('--measurements',type=Path,default=Path('config/field_measurements.json'))
    args=ap.parse_args(argv)
    if not 10<=args.duty<=100:
        ap.error('duty must be in [10,100]')
    if args.cmd=='run':
        if not 0<args.seconds<=1.5:
            ap.error('seconds must be in (0,1.5]')
        input('Clear straight floor, motor/driver rating checked, operator at Ctrl+C. Enter to run: ')
        from racing.course.line_tracing_low_mount import Car
        car=Car(dry=False)
        try:
            car.steer(0)
            time.sleep(.3)
            print('START',flush=True)
            t=time.monotonic()
            car.drive(args.duty)
            time.sleep(args.seconds)
        finally:
            try:
                car.drive(0)
                cut=time.monotonic()
                print('CUT: motor command 0',flush=True)
            finally:
                car.close()
        print(f'duty={args.duty:g}% elapsed={cut-t:.3f}s (command duration)')
        return 0
    if not all(math.isfinite(v) and v>0 for v in (args.speed_mps,args.coast_m)):
        ap.error('enter measured positive pre-cut speed and post-cut coast, not total travel')
    from racing.field.experiment import Store
    store=Store(args.measurements,'target_probe external video / operator measurement')
    data=store.load()
    rows=data['motor'].get('speed_table') or []
    if any(r['duty_pct']==args.duty for r in rows):
        ap.error('row already exists; do not overwrite existing measurement')
    rows.append(dict(duty_pct=args.duty,speed_mps=args.speed_mps,coast_stop_m=args.coast_m,
                     runs=1,source='operator measured pre-cut speed and post-cut coast from external video'))
    data['motor']['speed_table']=sorted(rows,key=lambda r:r['duty_pct'])
    store.save(data,'external video speed/coast at specified duty')
    print('Recorded measured row; existing calibration checks unchanged.')
    return 0


if __name__=='__main__':
    raise SystemExit(main())
