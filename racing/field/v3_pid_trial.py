"""Tunable course-memory PID trial. Standalone; no camera or pose estimation.
Default is a 100/80 target, not a demonstrated safe physical speed.
"""
import argparse,json,math
from dataclasses import asdict
from pathlib import Path
from racing.field.v2_trial import resolve,preflight,run,digest,NAMES
from racing.field.v3_pid_control import CoursePID,PIDTune,FRONT_TERMINAL_CAP_M,STRAIGHT_FRONT_TERMINAL_CAP_M,race_front_terminal_m,SIDE_AVOID_M,SIDE_TERMINAL_M,WALL_UNCERTAIN_CAP_PCT,SIDE_AVOID_CAP_PCT,APPROACH_CAP_PCT
from racing.field.hardware import open_hardware
from racing.field.recorder import RunRecorder,new_run_dir


def main(argv=None):
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--drive',action='store_true');ap.add_argument('--preflight',action='store_true');ap.add_argument('--pc-fake',action='store_true')
    ap.add_argument('--accept-estimated',action='store_true');ap.add_argument('--evidence',type=Path)
    ap.add_argument('--entry',type=int,default=50);ap.add_argument('--straight',type=int,default=100);ap.add_argument('--corner',type=int,default=80)
    ap.add_argument('--measurements',type=Path,default=Path('config/field_measurements.json'));ap.add_argument('--seconds',type=float,default=120.);ap.add_argument('--label',default='PID-01');ap.add_argument('--tune',type=Path)
    for name in ('kp','ki','kd','turn_frac','exit_frac','turn_lead','steer_rate','outer_ref','accel','front_margin'):
        ap.add_argument('--'+name.replace('_','-'),type=float)
    args=ap.parse_args(argv)
    if not math.isfinite(args.seconds) or not 1<=args.seconds<=120:ap.error('seconds must be 1..120')
    if args.pc_fake and args.drive:ap.error('PC fake is motor OFF')
    args.profile='V2-MAX' if args.straight>80 or args.corner>60 else 'V2-FAST' if args.straight>60 or args.corner>50 or args.entry>30 else 'V2-FIRST'
    try:
        opts=json.loads(args.tune.read_text()) if args.tune else {}
        if not isinstance(opts,dict):raise ValueError('tune must be JSON object')
        for k in asdict(PIDTune()):
            if getattr(args,k,None) is not None:opts[k]=getattr(args,k)
        tune=PIDTune(**opts);settings=resolve(args,allow_entry100=True)
    except (ValueError,KeyError,TypeError,OSError) as exc:ap.error(str(exc))
    p,hwparams,sp,smap,pace,entry,raw=settings
    if not args.pc_fake:
        from racing.course import line_tracing_low_mount as line
        if (line.SERVO_CENTER!=smap.servo.center_deg or line.STEER_RANGE!=smap.servo.range_deg or line.STEER_DIR!=smap.servo.direction):ap.error('hardware servo constants differ from measured steering map')
    factory=lambda p,sp,pace,entry:CoursePID(p,sp,pace,entry,tune)
    # Motor-off PID arithmetic probe, not a moving path test.
    def check(z,now):
        # Fresh stationary start may be narrow; verify PID arithmetic separately
        # without sending a normal-corridor motion request on the narrow entry.
        if all(s.fresh(now,.18) for s in (z.left,z.right)):
            from racing.field.v3_pid_control import Feedback
            Feedback().step('pair',z.left.distance_m-z.right.distance_m,(z.left.captured_at_s,z.right.captured_at_s),tune,p.vehicle.max_steering_rad)
    hw=None
    try:
        hw=open_hardware(args.pc_fake,dry=True,motor=False,sensors=NAMES,camera=False,max_range_m=1.,hw=hwparams)
        if hw.fake:hw.world.front_m=.95
        result=preflight(hw,p,sp,smap,pace,entry,probe=check)
        result['entry_target_pct']=entry;result['entry_boost_mode']='verified_launch' if entry in (80,100) else 'legacy_entry';result['pid_probe_max_ms']=result.pop('estimator_max_ms');result['race_front_terminal_cap_m']=FRONT_TERMINAL_CAP_M;result['race_front_terminal_by_pwm_m']={str(d):race_front_terminal_m(pace,d) for d in range(30,101,10)};result['race_straight_front_terminal_cap_m']=STRAIGHT_FRONT_TERMINAL_CAP_M;result['race_straight_front_terminal_by_pwm_m']={str(d):race_front_terminal_m(pace,d,straight=True) for d in range(30,101,10)};result['race_side_avoid_m']=SIDE_AVOID_M;result['race_side_terminal_m']=SIDE_TERMINAL_M;result['race_pwm_caps']={'wall_uncertain':WALL_UNCERTAIN_CAP_PCT,'side_avoid':SIDE_AVOID_CAP_PCT,'approach':APPROACH_CAP_PCT,'fresh_timeout':'last_real_budget','unverified_front':30};result['coast_calibration_m']={'30':pace.coast30_user_m,'80_provisional':pace.coast80_user_m,'100':pace.coast100_user_m};print('PREFLIGHT:',json.dumps(result),flush=True)
    finally:
        if hw is not None:hw.close()
    if args.preflight:return 0
    if args.drive:
        print('EXPERIMENTAL: race terminal thresholds proportionally scaled to 9 cm on confirmed straight and 15 cm otherwise at PWM 100; predictive braking budget unchanged; not a validated high-speed stopping distance.',flush=True)
        print('V3 PID target caps:',entry,pace.straight_pct,pace.corner_pct,'tune:',json.dumps(asdict(tune)),flush=True)
        if input('Clear track; type GO to start: ').strip()!='GO':return 1
    folder=new_run_dir(Path('logs/field'),'v3pid-'+args.label);hw=rec=None;result={'end_reason':'exception'}
    try:
        hw=open_hardware(args.pc_fake,dry=not args.drive,motor=args.drive,sensors=NAMES,camera=False,max_range_m=1.,hw=hwparams)
        if hw.fake:hw.world.front_m=.95
        rec=RunRecorder(folder,metadata=dict(tool='v3_pid_trial',profile=args.profile,dry=not args.drive,entry_cap=entry,entry_boost_mode='verified_launch' if entry in (80,100) else 'legacy_entry',race_front_terminal_cap_m=FRONT_TERMINAL_CAP_M,race_front_terminal_by_pwm_m={str(d):race_front_terminal_m(pace,d) for d in range(30,101,10)},race_straight_front_terminal_cap_m=STRAIGHT_FRONT_TERMINAL_CAP_M,race_straight_front_terminal_by_pwm_m={str(d):race_front_terminal_m(pace,d,straight=True) for d in range(30,101,10)},race_side_avoid_m=SIDE_AVOID_M,race_side_terminal_m=SIDE_TERMINAL_M,race_pwm_caps=dict(wall_uncertain=WALL_UNCERTAIN_CAP_PCT,side_avoid=SIDE_AVOID_CAP_PCT,approach=APPROACH_CAP_PCT,fresh_timeout='last_real_budget',unverified_front=30),pace=asdict(pace),tune=asdict(tune),measurements_sha256=digest(raw),measurements=raw,physical_completion_verified=False),clock=hw.clock,video=False)
        print('LOG:',folder,flush=True);result=run(hw,rec,p,hwparams,sp,smap,pace,entry,args.seconds,controller_factory=factory,controller_name='v3pid')
    finally:
        try:
            if hw is not None:hw.close()
        finally:
            if rec is not None:rec.close(result)
    print('END:',json.dumps(result),'LOG:',folder,flush=True)
    return 0 if result['end_reason'] in ('time_limit','ctrl-c') else 2

if __name__=='__main__':raise SystemExit(main())
