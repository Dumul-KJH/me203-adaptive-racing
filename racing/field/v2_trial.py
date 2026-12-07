"""Raspberry Pi V2: preflight, D1 entry, M3 pose-first racing. No racing camera.
Profiles are experimental caps, not verified physical speeds or completion.
"""
import argparse,hashlib,json,math,time,threading
from dataclasses import asdict,replace
from pathlib import Path
from racing.interfaces import RangeSample,RangeStatus,SensorData
from racing.field.angled_race import resolve_m1,AngledTuning
from racing.field.angled_pace import V23PacePlan,corrected_copy
from racing.field.hardware import open_hardware,Hardware
from racing.field.hooks import RecordingCarProxy,RecordingSonar,sensor_columns,servo_duty_fn
from racing.field.recorder import RunRecorder,new_run_dir
from racing.field.race_session import CommandAdapter
from racing.field.supervisor import SupervisorStop
from racing.field.v2_control import V2Control,PROFILES

NAMES=('left','front','right')

class OutputWatchdog:
    def __init__(self,car,timeout=.15):
        self.car=car;self.timeout=timeout;self.lock=threading.Lock();self.at=time.monotonic();self.tripped=False;self.done=threading.Event()
        self.thread=threading.Thread(target=self._watch,daemon=True)
    def _watch(self):
        while not self.done.wait(.01):
            with self.lock:
                if time.monotonic()-self.at>self.timeout:
                    self.tripped=True;self.car.drive(0);return
    def start(self):self.thread.start()
    def apply(self,steer,duty):
        with self.lock:
            if self.tripped:raise SupervisorStop('V2_WATCHDOG')
            if duty<=0:self.car.drive(0)
            self.car.steer(steer)
            if duty>0:self.car.drive(duty)
            self.at=time.monotonic()
    def close(self):
        self.done.set();self.thread.join(timeout=.3);self.car.drive(0)


def digest(data):return hashlib.sha256(json.dumps(data,sort_keys=True).encode()).hexdigest()

def resolve(args, *, allow_entry100=False):
    caps=list(PROFILES[args.profile])
    for i,key in enumerate(('entry','straight','corner')):
        if getattr(args,key) is not None:caps[i]=getattr(args,key)
    entry,straight,corner=caps
    if not (entry in ((30,50,60,80,100) if allow_entry100 else (30,50,60,80)) and 30<=straight<=100 and 25<=corner<=min(80,straight) and entry<=straight):raise ValueError('invalid duty caps')
    raw=json.loads(args.measurements.read_text())
    if raw.get('v2_synthetic_fixture') and not args.pc_fake:raise ValueError('synthetic fixture is PC fake only')
    data=corrected_copy(raw)
    p,hw,sp,smap=resolve_m1(data,AngledTuning())
    row=next(r for r in data['motor']['speed_table'] if r['duty_pct']==30)
    pace=V23PacePlan(straight_pct=straight,corner_pct=corner,speed30_mps=row['speed_mps'],cycle_s=data['ultrasonic']['cycle_period_s'],read_p95_s=data['ultrasonic']['read_ms_p95']/1000.,early_turn_enabled=1,age_prediction=1,approach_horizon_s=.30 if args.profile=='V2-MAX' or straight>80 or corner>60 else .18)
    # The largest reserve must fit inside the measured reliable range.
    if pace.budget(straight)[1]+.15>=data['ultrasonic']['max_range_m']:raise ValueError('profile braking reserve exceeds usable sonar range')
    if straight>30 and args.drive and not args.accept_estimated:raise ValueError('high caps require --accept-estimated (speed/coast estimates unverified)')
    if args.drive:
        needed='V2-FAST' if straight>80 or corner>60 or args.profile=='V2-MAX' else 'V2-FIRST' if straight>60 or corner>50 or entry>30 or args.profile=='V2-FAST' else None
        if needed:
            if args.evidence is None:raise ValueError(needed+' completed-run evidence required before profile upgrade')
            evidence=json.loads((args.evidence/'operator_completion.json').read_text())
            if evidence.get('profile')!=needed or evidence.get('laps',0)<3 or evidence.get('measurements_sha256')!=digest(raw):raise ValueError('completed-run evidence does not match predecessor profile/current measurement file')
    return p,replace(hw,max_duty=straight),sp,smap,pace,entry,raw

def record_completion(folder,laps):
    config=json.loads((folder/'config.json').read_text());summary=json.loads((folder/'summary.json').read_text())
    if config.get('tool')!='v2_trial' or config.get('dry') or summary.get('end_reason') not in ('time_limit','ctrl-c'):raise ValueError('only a closed real V2 run without terminal safety failure may be confirmed')
    if not 3<=laps<=10:raise ValueError('laps must be 3..10')
    out=folder/'operator_completion.json'
    if out.exists():raise ValueError('completion record already exists')
    out.write_text(json.dumps(dict(profile=config['profile'],laps=laps,measurements_sha256=config['measurements_sha256'],operator_reported=True,automatically_verified=False),indent=2))
    return out

class PreflightSensorError(ValueError):
    """Retryable sensor-only check; never authorizes motor output."""


def _preflight_once(hw,p,sp,smap,pace,entry,seconds,require_start_pair,probe=None):
    if hw.car is not None:raise ValueError('preflight must not open a motor/servo')
    z={n:RangeSample(hw.clock(),RangeStatus.MISSING) for n in NAMES};stamps={};valid={n:0 for n in NAMES};reads={n:0 for n in NAMES};max_ms=0.;i=0
    controller=V2Control(p,sp,pace,entry) if probe is None else None
    # Mapping validation has no servo/motor call.
    for angle in (-.25,0.,.25):
        servo,_=smap.to_car_steer(angle,p.vehicle.max_steering_rad,False);wheel,_=smap.wheel_angle(servo)
        if wheel is None or abs(wheel-angle)>.025:raise ValueError('steering mapping round trip failed')
    reserve=pace.budget(max(30.,pace.straight_pct))[1]+.02
    def snapshot(now):
        return {n:dict(status=z[n].status.value,distance_m=z[n].distance_m,age_s=round(now-z[n].captured_at_s,4),reads=reads[n],valid=valid[n]) for n in NAMES}
    def reject(reason,now):
        raise PreflightSensorError(reason+'; '+json.dumps(snapshot(now),allow_nan=False))
    def read(n):
        sample=hw.sonar.read(n);now=hw.clock();old=stamps.get(n,-math.inf)
        if sample.captured_at_s>now or sample.captured_at_s<old:raise ValueError('preflight echo clock invalid')
        stamps[n]=sample.captured_at_s;z[n]=sample
        if sample.captured_at_s>old:
            reads[n]+=1
            if sample.fresh(now,.18):valid[n]+=1
        if sample.status in (RangeStatus.INVALID,RangeStatus.MISSING):reject('preflight sensor fault: '+n,now)
        # A real near return cannot be averaged away, even during motor-off warmup.
        if require_start_pair and sample.status==RangeStatus.OK:
            if n in ('left','right') and sample.distance_m<.024:reject('preflight near side: '+n,now)
            if n=='front' and sample.distance_m<=reserve:reject('preflight front clearance insufficient for profile reserve',now)
        return sample,now
    def check(now):
        if not all(reads[n]>=2 and 0<=now-z[n].captured_at_s<=.18 for n in NAMES):reject('preflight sensor stream not fresh/distinct',now)
        if require_start_pair:
            if not all(valid[n]>=2 and z[n].fresh(now,.18) for n in NAMES):reject('preflight requires distinct current genuine echoes from all sensors',now)
            if any(not .024<=z[n].distance_m<=.30 for n in ('left','right')):reject('preflight starting-pose pair not ready',now)
            if abs(z['left'].captured_at_s-z['right'].captured_at_s)>.10:reject('preflight starting-pose pair timing not ready',now)
            if z['front'].distance_m<=reserve:reject('preflight front clearance insufficient for profile reserve',now)
    # Start the observation window AFTER expensive controller setup.
    start=hw.clock()
    while hw.clock()-start<seconds:
        read(NAMES[i%3]);i+=1
    now=hw.clock();check(now)
    # Exercise M3 hot path with real inputs, motor OFF. No fabricated clearance.
    if probe is not None:
        for k in range(6):
            read(NAMES[k%3]);begin=time.perf_counter()
            probe(SensorData(*(z[n] for n in NAMES)),hw.clock())
            max_ms=max(max_ms,(time.perf_counter()-begin)*1000.)
    else:
        controller._seed(now,0.,0.)
        for k in range(6):
            n=NAMES[k%3];q,t=read(n);e=controller.est
            begin=time.perf_counter();e.propagate(t,0.,0.);e.update(k%3,q.captured_at_s,q.status.value,q.distance_m)
            from racing.simulation.local_clearance_compare import pp
            pp(e.representative(),controller.q,controller.tree,controller.arc)
            max_ms=max(max_ms,(time.perf_counter()-begin)*1000.)
    if max_ms>32.:raise ValueError(f'preflight estimator exceeds 32ms budget on this machine: max={max_ms:.2f}ms')
    now=hw.clock();check(now)
    return dict(passed=True,motor_opened=hw.car is not None,profile_reserve_m=pace.budget(pace.straight_pct)[1],estimator_max_ms=max_ms,echo_counts=valid,race_start_checked=require_start_pair,latest=snapshot(now))


def preflight(hw,p,sp,smap,pace,entry,seconds=2.,require_start_pair=True,probe=None):
    # Bounded stationary recheck, NOT an override. Discard the failed window
    # and require an entirely new passing window; persistent faults block GO.
    failures=[]
    for attempt in range(1,4):
        try:
            result=_preflight_once(hw,p,sp,smap,pace,entry,seconds,require_start_pair) if probe is None else _preflight_once(hw,p,sp,smap,pace,entry,seconds,require_start_pair,probe)
            return dict(result,attempts=attempt,previous_sensor_failures=failures)
        except PreflightSensorError as exc:
            failures.append(str(exc))
            print(f'PREFLIGHT_RECHECK {attempt}/3: {exc}',flush=True)
            if attempt==3:raise PreflightSensorError('preflight failed after 3 attempts; motor unopened; '+str(exc)) from exc


def run(hw,rec,p,hwparams,sp,smap,pace,entry,seconds,controller_factory=None,controller_name="v2"):
    c=(controller_factory or V2Control)(p,sp,pace,entry);adapter=CommandAdapter(smap,hwparams,rec,False)
    car=RecordingCarProxy(hw.car,rec,servo_duty_fn(hw.fake)) if hw.car is not None else None
    watchdog=OutputWatchdog(car) if car is not None and not car.dry and not hw.fake else None
    if watchdog is not None:watchdog.start()
    sonar=RecordingSonar(hw.sonar,rec);now=hw.clock();samples={n:RangeSample(now,RangeStatus.MISSING) for n in NAMES}
    start=now;previous_duty=previous_wheel=0.;step=0;end='time_limit';last=None;rec.set_phase('RACE')
    try:
        while hw.clock()-start<seconds:
            n=NAMES[step%3];samples[n]=sonar.read(n);now=hw.clock();z=SensorData(*(samples[n] for n in NAMES))
            if last is not None and not 0<now-last<=.15:raise SupervisorStop('V2_LOOP_GAP')
            last=now;begin=time.perf_counter();cmd=c.step(z,now,previous_duty,previous_wheel);elapsed=(time.perf_counter()-begin)*1000.
            if elapsed>50. or hw.clock()-now>.05:
                rec.event('v2_compute_overrun',dict(elapsed_ms=elapsed,wall_ms=(hw.clock()-now)*1000,debug=c.debug))
                raise SupervisorStop('V2_COMPUTE_OVERRUN')
            if not 0<=cmd.motor_pwm<=hwparams.max_duty/100. or not math.isfinite(cmd.steering_rad):raise SupervisorStop('V2_COMMAND_INVALID')
            steer,duty=adapter(cmd,p.vehicle.max_steering_rad);wheel,_=smap.wheel_angle(steer)
            if wheel is None or not math.isfinite(wheel):raise SupervisorStop('V2_MAPPING_INVALID')
            if watchdog is not None:watchdog.apply(steer,duty)
            elif car is not None:
                if duty<=0:car.drive(0)
                car.steer(steer)
                if duty>0:car.drive(duty)
            previous_duty=duty if car is not None and not car.dry else 0.;previous_wheel=wheel if car is not None and not car.dry else 0.
            rec.log('control',controller=controller_name,step=step,now_s=now,mode=c.debug.get('state','ENTRY'),stop_reason=c.debug.get('safety_reason',''),motor_pwm=cmd.motor_pwm,steering_rad=cmd.steering_rad,compute_ms=elapsed,detail=json.dumps(dict(**c.debug,applied_duty=previous_duty,mapped_wheel_rad=previous_wheel),allow_nan=False),**sensor_columns(z))
            step+=1
    except SupervisorStop as exc:
        end=exc.reason;rec.event(controller_name+'_terminal',dict(reason=end,previous_duty=previous_duty,**sensor_columns(z),**({'debug':c.debug} if controller_name!='v2' else {})))
    except KeyboardInterrupt:end='ctrl-c'
    except BaseException as exc:
        end='exception:'+type(exc).__name__;rec.event('v2_exception',repr(exc));raise
    finally:
        if watchdog is not None:watchdog.close()
        if car is not None:car.drive(0)
        rec.event('field_end',dict(reason=end,steps=step))
    return dict(end_reason=end,steps=step)

def session(args,settings,car=None):
    p,hwparams,sp,smap,pace,entry,raw=settings;folder=new_run_dir(Path('logs/field'),'v2-'+args.label);hw=rec=None;result={'end_reason':'exception'}
    try:
        hw=open_hardware(args.pc_fake,dry=not args.drive,motor=car is None and args.drive,sensors=NAMES,camera=False,max_range_m=1.,hw=hwparams)
        if hw.fake:hw.world.front_m=.95
        if car is not None:hw.car=car
        rec=RunRecorder(folder,metadata=dict(tool='v2_trial',profile=args.profile,dry=not args.drive,entry_cap=entry,pace=asdict(pace),measurements_sha256=digest(raw),measurements=raw,from_line=args.from_line,physical_completion_verified=False),clock=hw.clock,video=False)
        print('LOG:',folder,flush=True);result=run(hw,rec,p,hwparams,sp,smap,pace,entry,args.seconds)
    finally:
        try:
            if hw is not None:
                if car is not None:
                    car.drive(0);hw.car=None
                hw.close()
        finally:
            if rec is not None:rec.close(result)
    print('END:',json.dumps(result),'LOG:',folder,flush=True);return result

def make_on_green(args,settings):
    def on_green(car,dry):
        if bool(dry)!=bool(not args.drive):raise RuntimeError('line/race dry mismatch')
        car.drive(0)
        return session(args,settings,car=car)
    return on_green

def main(argv=None):
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--profile',choices=PROFILES,default='V2-FIRST')
    ap.add_argument('--entry',type=int);ap.add_argument('--straight',type=int);ap.add_argument('--corner',type=int)
    ap.add_argument('--measurements',type=Path,default=Path('config/field_measurements.json'));ap.add_argument('--seconds',type=float,default=120.)
    ap.add_argument('--label',default='first');ap.add_argument('--drive',action='store_true');ap.add_argument('--preflight',action='store_true');ap.add_argument('--pc-fake',action='store_true');ap.add_argument('--accept-estimated',action='store_true');ap.add_argument('--from-line',action='store_true');ap.add_argument('--evidence',type=Path)
    ap.add_argument('--record-completion',type=Path);ap.add_argument('--laps',type=int,default=3)
    args=ap.parse_args(argv)
    if args.record_completion:
        print(record_completion(args.record_completion,args.laps));return 0
    if not math.isfinite(args.seconds) or not 1<=args.seconds<=120:ap.error('seconds must be 1..120')
    if args.pc_fake and (args.drive or args.from_line):ap.error('PC fake is motor OFF, standalone only')
    try:settings=resolve(args)
    except (ValueError,KeyError,TypeError,FileNotFoundError) as exc:ap.error(str(exc))
    p,hwparams,sp,smap,pace,entry,_=settings
    if not args.pc_fake:
        from racing.course import line_tracing_low_mount as line
        if (line.SERVO_CENTER!=smap.servo.center_deg or line.STEER_RANGE!=smap.servo.range_deg or line.STEER_DIR!=smap.servo.direction):
            ap.error('hardware servo constants differ from measured steering map; align calibration before output')
    hw=None
    try:
        hw=open_hardware(args.pc_fake,dry=True,motor=False,sensors=NAMES,camera=False,max_range_m=1.,hw=hwparams)
        if hw.fake:hw.world.front_m=.95
        result=preflight(hw,p,sp,smap,pace,entry,require_start_pair=not args.from_line)
        print('PREFLIGHT:',json.dumps(result),flush=True)
    finally:
        if hw is not None:hw.close()
    if args.preflight:return 0
    if args.drive:
        print('Profile:',args.profile,'caps:',entry,pace.straight_pct,pace.corner_pct)
        if input('Clear track; type GO to start: ').strip()!='GO':return 1
    if args.from_line:
        from racing.course import line_tracing_low_mount as line
        servo=smap.servo
        line.main(argv=['--drive' if args.drive else '--dry','--servo-center',str(servo.center_deg),'--steer-range',str(servo.range_deg)],on_green=make_on_green(args,settings))
        return 0
    result=session(args,settings)
    return 0 if result['end_reason'] in ('time_limit','ctrl-c') else 2

if __name__=='__main__':raise SystemExit(main())
