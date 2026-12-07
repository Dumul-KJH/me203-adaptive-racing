# V3 Course-Memory PID trial (experimental)

Standalone three-sonar race, no racing camera, no global pose/particle filter.
The V3 default targets are entry 50%, straight 100%, corner 80%; the target is
not an assertion of physical safety. The existing steering map, independent
front/side gates, 0.5 s actual-duty history, watchdog, and Ctrl-C cleanup are
reused. All output remains bounded by existing actuator caps. Initial motor-off
preflight checks real sensors/mapping and PID arithmetic (not moving performance).

The D1 narrow entrance and sonar turn detector are reused. After entrance,
independent PID/FF commands replace its 25–30% nominal pace. A valid paired
corridor uses PD (I defaults to 0); new distinct pairs drive derivative/integral.
A turn uses the observed direction, per-corner FF, and bounded outer-wall PID;
returning inner echoes taper FF. Memory hints C1–C4 left, C5 right, C6 left;
observed right turn resynchronizes C5. A memory hint alone never starts a turn.
An optional lead horizon projects genuine widening inner range with fresh
outer/front evidence. Index is advisory, not a verified lap or position.
Unknown outer geometry is capped at 80% only when the detector permits motion; a
fresh timeout may reuse a still-fresh real front echo without an arbitrary 30% cap. This is not a certified collision-free path tracker.

Authoritative correction: [COAST_CALIBRATION.md](COAST_CALIBRATION.md).
30% coast 0.37 mm (0.00037 m), 100% reported 3.7 mm (0.0037 m),
80% provisional 3.7 mm (not measured);
actual high-duty speed/deceleration bounds remain unverified. Measure on a
clear controlled area first. Only use the normal start pose, empty track,
and operator ready to cut motor power. First test below full output at the
previously tested FAST caps or lower, stopping immediately on unstable motion.
Do not interpret a previous V2 completion record as proof for V3.

```bash
cd ~/Desktop/me203-v2
# preserve existing local work; switch only with clean working tree
git fetch origin
git switch -c feat/v3-course-planning --track origin/feat/v3-course-planning
python3 scripts/verify_v2_bundle.py
FIRST=logs/field/20261207_214310_v2-V21-FIRST-01
FAST=logs/field/20261207_215755_v2-V22-FAST-01
OPENBLAS_NUM_THREADS=1 python3 -m racing.field.v3_pid_trial \
  --entry 50 --straight 80 --corner 60 --drive --accept-estimated \
  --measurements "$MEAS" --evidence "$FIRST" --seconds 8 --label PID-CHECK
# only after satisfactory lower-cap and measured high-duty stopping tests:
OPENBLAS_NUM_THREADS=1 python3 -m racing.field.v3_pid_trial \
  --entry 50 --straight 100 --corner 80 --drive --accept-estimated \
  --measurements "$MEAS" --evidence "$FAST" --seconds 120 --label PID-MAX
```
The evidence paths are existing operator-reported V2 completions for this
measurement digest. The V3 CLI requires the same evidence and estimates flag
for high caps as V2. CLI overrides tune JSON values; `--turn-lead` is the
inner-ray lookahead horizon in seconds. The nominal straight/arc caps are
independent of Kp/Ki/Kd. `--front-margin` has a 0.04 m lower bound and cannot
change the raw emergency gate. `--steer-rate` is in rad/s, at most 6.
Example tune JSON (`--tune /path/to/file.json`):

```json
{"kp":2.0,"ki":0.0,"kd":0.15,"turn_frac":0.8,"exit_frac":0.4,
 "turn_lead":0.15,"corner_overrides":{"C2":{"turn_frac":0.75},"C6":{"exit_frac":0.35}}}
```

Tune one parameter at a time. At first use common defaults; use per-corner
settings only when observed sequence is consistent. The log contains state,
corner hint, expected/observed direction, preview, PID/FF, target PWM, front cap,
requested and mapped output, front bound and safety threshold. Use the printed
run path for tar archive. No automated lap timing. Keep the V2.2 fallback
branch intact. Fixed-observation replay and synthetic tests cannot prove
physical completion or stability.

### Experimental proportional race terminal threshold (operator request)

Normal V3 PID race uses `cap * budget(recent PWM) / budget(100)`
where cap is 0.09 m on positively classified STRAIGHT, and 0.15 m for
all other phases (including approach, arc, exit, near and uncertain),
for the terminal raw clearance gate, with the existing 30% PWM budget
floor. The normal detector uses the scaled 30% floor; the entry detector
keeps its original parameters. At 30/40/50/60/70/80/90/100% the nominal
terminal thresholds are 5.02/5.90/7.36/8.81/10.27/11.75/13.37/15.00 cm. The independent predictive PWM limiter keeps
the full dynamic budget plus its margin, and the velocity/echo-age bound
is unchanged. Narrow-entry and motor-off preflight checks are unchanged;
`profile_reserve_m` is still the full planning reserve, not the terminal cap.
`race_front_terminal_cap_m` reports the 100% reference, and
`race_front_terminal_by_pwm_m` reports the proportional table.
Normal race side avoidance is 6 cm (70% PWM ceiling and away-steer), and the
raw side terminal threshold is 3 cm, symmetric left/right. Both fresh
side echoes below 6 cm cause a terminal stop. The detector uses the
same 6/3 cm normal-race thresholds after entrance handoff; paired/exit
geometry evidence is unchanged. `race_side_avoid_m` and
`race_side_terminal_m` report these values. Entry protection is unchanged.
These are experimental ray-distance thresholds, not verified body clearance.
Neither 9 cm nor 15 cm is a validated stopping distance at high speed: latency alone
can exceed it. This is an experimental change; verify lower-cap behavior
and measured high-duty stopping in a clear area before high-cap use.

Preflight/config `race_straight_front_terminal_cap_m` and
`race_straight_front_terminal_by_pwm_m` report the separate straight curve
(3.01/3.54/4.42/5.29/6.16/7.05/8.02/9.00 cm at 30..100%). The existing
`race_front_terminal_cap_m` and table remain the non-straight curve.
Control logs report `straight_terminal`, `front_limiter_reason`,
`side_closing_limited` and `accel_limited`. Nominal caps: wall uncertainty
80%, approach min(corner target, 80%), side avoidance 70%. A rapid measured
side closing trend predicting contact within the sensing-delay budget retains
a 25% override. A fresh front TIMEOUT may use the last real return only if
still fresh (<= 180 ms), with its original timestamp and full predictive
braking budget. No fabricated clearance; unverified/old front remains capped
at 30% or stops through the independent gate. Sensor faults, stale stop,
no-wall stops, both-near stop, entry protection and watchdog remain unchanged.
Preflight/config `race_pwm_caps` reports these policies. These are experimental
changes, not demonstrated safe physical speeds.

### Opt-in V3 launch target

`--entry 80 --straight 80` or `--entry 100 --straight 100` enables V3-only verified launch pacing after
external racing release and the existing initial sonar readiness gate.
V3 entry 30/50/60 and V2 defaults remain unchanged. The fixed 30/50%
entry ceiling is replaced by the selected 80% or 100% target with a 150 percentage-point/s
ramp above the baseline moving duty. Boost requires a fresh real front
echo, sufficient full stopping budget plus 30 cm approach reserve, and
fresh paired walls (each 6–30 cm, capture skew <= 100 ms) or verified
open-side/right-wall geometry. No separate left/right distance-difference
gate is applied to launch pacing; the existing steering-angle check remains.
The existing entry contact/fault/zero-command and recent-duty stop gates
remain; uncertain geometry, front timeout, and near approaches cannot
authorize full launch. At a corner/approach the target falls to the corner
cap. `entry_target_pct`, `entry_boost_mode`, and `entry_pwm_reason` expose
configuration and entry pacing. This is a target, not a safe-speed claim.
Do not use full launch after a collision until lower-cap checks and
measured high-speed braking/steering tests establish clearance.

### C5 opening preview (field log 20261208_002213)
After a genuine paired corridor at C5, a real right opening above 35 cm
with fresh left/front clearance permits bounded right pre-steer, and a
45% PWM ceiling during the preview and observed right turn. A brief right
TIMEOUT can retain the real opening timestamp, not manufacture an opening.
The original detector owns the actual turn latch; contact/fault/stop gates
remain unchanged. This is a log-driven hypothesis, not a physical validation.

### Approach continuity (field log 20261208_002958)
A genuine lead cue latches a temporary approach speed state. If the cue
drops before an observed turn, cap at min(corner target, 45%) rather than
reaccelerating. Preserve mild directional steering only with current outer
closure evidence and no close inner return; normal near/stop gates retain
priority. Release on an observed turn or after 0.70 s and three distinct
stable paired returns with clear front. Unresolved cues stop at 1.20 s.
`approach_hold` and `approach_hold_dir` report the state. These timings are
provisional and require lower-speed physical verification.
