# Target field tuning (post-repair pilot)

Use `python3 -m racing.field.target_tune prepare` once, then edit
`config/target_tune.local.json` and run
`python3 -m racing.field.target_tune run --cap 80 --seconds 8`.
The original measurements remain untouched. The pilot copy explicitly marks
speed/coast estimates as unverified and excludes the old gear-slip curve.
The supervisor, physical steering limits, side contact and sensor/loop fault
stops remain active. This is a bounded practice mode, not a validated race.
No standalone map localization is claimed.

Change one field at a time with the motor off. Begin on a centred straight;
use clear track and Ctrl+C for a collision or unexpected behavior. A higher
profile cap enlarges the fixed front-stop envelope; if this stops at corners,
do not lower the envelope. Brake/turn earlier or use the lower cap.

| Parameter | If this happens | Change |
|---|---|---|
| straight_pct | straight overshoot / contact near entry | -5 to -10 |
| curve_pct | outside wall in confirmed turn | -5 to -10 |
| approach_pct | runs wide before turn / oscillates on entry | -5 |
| c6_pct | C6 fails during turn | -5 |
| center_kp | slow correction on straight / oscillation | +0.3 / -0.3 |
| center_kd | oscillation on straight / noisy rapid correction | +0.05 / -0.05 |
| lookahead_m | twitchy steering / insufficient curve anticipation | +0.05 / inspect camera geometry |
| steer_rate | steering response slow / abrupt | +1 / -1 |
| accel_pwm_s | abrupt launch or oscillation on acceleration | -0.5 |
| entry_m | camera and side evidence present but steering too late | +0.05 |
| entry_diff_m | corroborated cue too late / false turn | -0.01 / +0.01 |
| entry_fraction | front/outside wall / inside wall on entry | +0.05 / -0.05 |
| straight_distance_m | accelerates too early near turn | +0.05 |
| straight_angle_rad | straight boost too readily engages | -0.02 |
| straight_pairs | false straight boost | +1 |
| c6_exit_yaw | C6 resets early / holds too long | +0.1 / -0.1 |

The fallback is capped at 30% independent of the editable setting. Steering
and speed changes are bounded by validation. Actual duty/mode are recorded.
The V5 camera/side-turn policy remains an experiment; no performance guarantee.
If a repeated failure persists after two targeted edits, save the run archive.

## Pace stability update

Existing local JSON works unchanged; optional `straight_hold_s` (default 0.18, 0..0.25 s) retains straight boost briefly through small camera/steering threshold fluctuations ONLY with fresh clear corridor evidence. `cruise_pct` (default 40, 25..55) is bounded by approach and straight duty and applies only to a centred corridor. Confirmed turns, near walls, stale/missing sensors, and supervisor stops cancel boost immediately. A confirmed side-opening turn with a neutral camera may use at most approach duty if both wall gaps are at least 0.12 m and the opening difference is at least 0.20 m. C6 and near-wall limits unchanged. Do not increase curve duty while the car is already close to a wall.

## Opt-in corner flow

Set `corner_flow_pct` above 30 (suggested 45) to enable a bounded corner pace and recovery using fresh left/right echoes, a confirmed turn, current steering and non-opposing camera guidance. `corner_flow_s` (0..0.60 s, default 0.45) limits recovery eligibility; time alone never authorizes speed. With a small side gap, the target is interpolated toward 30%; near-wall and stop protections remain. C6 and uncertain/missing sensor fallback remain unchanged. Straight 100% uses the target-100 profile; this has a larger front-stop envelope and requires a clear closed test track. The speed/coast rows are estimates only. Do not lower stop thresholds if this profile stops; use 80% or verify coast and improve the path. New parameters default to the prior behavior (30%). No map localization is added.

## Exit acceleration

Optional `exit_pct` (default 30, disabled; suggested 60) and `exit_window_s` (default 1.8, range 0.5..2.0 s). TARGET_EXIT permits graduated acceleration during recentering after a recent observed turn, only with fresh distinct side pairs showing recovering outer gap, normal corridor width, non-opposing correction, clear front, and straight-looking camera evidence. Near-wall, contradictory, stale or missing observations do not authorize acceleration. The independent supervisor and steering policy are unchanged. C6 is excluded. Keep existing local entry tuning. Do not change multiple parameters after the first comparison.

## Side echo confirmation

The stationary pre-S log at 3865.153623 / 3865.185693 s contained consecutive opposite-side short echoes (right 0.0747 m, left 0.0687 m), each recovered on the next sample. For the target tuning mode only, a fresh sudden drop from at least 0.12 m by at least 0.05 m to 0.03..0.08 m is checked against the next distinct echo. During confirmation the motor command is zero; previous sample timestamps are retained for steering, and actual contact (<0.03 m) is never filtered. The outer supervisor receives raw measurements, and the dry-run gate is unchanged. Persistent close walls are accepted on the next sample. This is a narrow hypothesis for the observed transient, not general proof of sensor health.

## Baseline race and transition pace

Optional `transition_pct` (default 30 = disabled, suggested 45, range 30..55) allows a moderate, clearance-scaled target during observed corner recovery before full straight alignment. It is capped at approach duty and uses the same improving distinct side-pair evidence as TARGET_EXIT; current camera, front clearance and non-opposing steering are required. Near-wall protection, raw-sensor supervisor, steering policy and physical limits are unchanged. TARGET_TRANSITION is a pace mode, not localization. The target runner now accepts at most 90 seconds for supervised baseline timing. Start at the official line, use an external stopwatch/video, count crossings, stop with Ctrl+C after crossing the third time and enter operator laps and collisions. No automatic finish-line detection is claimed. Stop on contact or erratic motion; never bypass the dry or independent stop gates. Speed/coast remain unverified estimates.

## Front pace margins (not stopping distance)

The opt-in `front_pace_margin_m` (default 0.15, range 0.10..0.20) and `front_flow_margin_m` (default 0.10, range 0.075..0.15, no larger than pace margin) tune only the additional front clearance for ordinary pace and corner flow eligibility. The resolved front stop distance, supervisor age-adjusted front bound, near-wall guard, acceleration/deceleration limits, raw sensor fault protections and dry gate are unchanged. For an initial comparison use 0.10 and 0.075, with the existing local configuration and a short supervised run. These are trial settings, not verified stopping distances. A FRONT_STOP or SUP_FRONT_CLEARANCE is still a stop; do not tune around it. Measure speed and coast before revising the physical stop model.

## Optional preview and straight recentering

`preview_recenter: true` (default false) enables a provisional C6 steering preview after an observed right turn, with two fresh agreeing camera frames and moderate left widening, before the existing 0.75 m C6 preparation window. It is not a map position estimate and cannot commit a turn or override the supervisor. TARGET_RECENTER permits clearance-scaled moderate pace on a current straight-looking corridor without perfect centering or recent-turn history; full-speed eligibility remains unchanged. No stop-distance threshold or contact guard is lowered. The 2026-12-05 long trial ended before C6 with front echoes around 0.60..0.63 m, so success of preview depends on actual earlier camera evidence, not established by the console trace. Test a bounded run spanning S and C6 before repeating the full baseline. Preserve the previous config for comparison.

## C6 recovery pace after the first successful post-S trial

Optional `c6_recenter_pct` (default 30 = disabled, 30..50, enabled value at most approach and exit duty) permits clearance-scaled moderate pace in C6_RECENTER only on a fresh, straight-looking, normal-width two-sided corridor. It does not change C6 state release, turn steering, hard front stop, independent supervisor, or near-wall protection. The operator's 18-second trial with the separate tight calibration had no reported contacts and no front-stop modes; C6_RECENTER occupied 66 control steps. This is not proof of repeatable clearance or of the estimated speed/coast model. Use a separate tune file and test briefly before timing three laps. Avoid raising pace on close-wall sections. For ordinary recovery, existing corner_flow_pct and corner_flow_s remain independently tunable, with the same geometry and clearance limit.

## Direct acceleration on explicit camera straights

Optional `direct_straight: true` (default false) recognizes the real WallPerception STRAIGHT representation: two fitted wall boundaries, heading, curvature zero, corner_distance_m=None. Historically the high-speed gate required a non-None corner distance, excluding this representation. BEND/OPENING without a distance do not qualify. TARGET_DIRECT_STRAIGHT requests the configured straight duty on two distinct consecutive camera frames with fresh normal-width side echoes, at least 0.11 m side clearance, bounded heading/steering correction, front >= max(0.60 m, current hard-stop plus pace margin), and no active turn/assist/C6 or uncertainty. It does not require the old turn cooldown or a centered corridor. Every tick rechecks evidence; sensor/vision loss resets the gate. Existing motor slew and independent supervisor remain unchanged. The console-only trial does not prove which camera representation caused each slow segment. Test opt-in separately; retain the previous config.

## Predictive entry and open-path exit (opt-in)

`predictive_corner: true` (default false) allows a provisional proportional steering bias before the historical inner-side 0.19 m/delta threshold when a normal two-sided corridor has at least 0.12 m side echoes, clear front, two distinct agreeing camera frames, compatible side difference and bend curvature. It does not commit a turn, override C6, or modify hard stops. With direct_straight enabled, the existing two-frame straight pace gate also accepts a distant next bend (>=0.55 m), low measured curvature and nearly straight forward camera path, with the same clear front/side/steering checks and no active turn, assist or uncertainty. No time-only acceleration, no changed actuator limits. Test on one ordinary corner and compare the exact logs before full laps. These thresholds are engineering hypotheses, not validated track geometry.

## Camera-led sonar fusion trial (opt-in)

`camera_sonar_fusion: true` (default false) uses the existing camera pipeline and current perpendicular side sonar and forward sonar, with no mount change. The control loop publishes immutable raw snapshots to the sole camera thread; samples older than 0.10 s, future samples and side pairs with skew over 0.075 s are excluded from pose calibration. Use the configured front sensor x minus lens x (0.051 m in the checked-in geometry), not bumper length. GuardedWallPerception uses bounded pose correction (pitch ±0.8 deg from rest, roll ±1 deg, height 90–110%, slow updates), and only fits a front range when multiple central projected points already agree approximately with the sonar echo. Association is heuristic, not certified. Every fifth frame logs pose/source/sonar data via camera_sonar_fusion event. The new camera-led steering proposal uses two distinct frames, actual path curvature for early ordinary turn steering and fitted straight heading plus side offset for ordinary straight steering. Existing committed turns and C6 retain their policy; near-wall and supervisor checks remain downstream. This is an incremental field trial, not the full map-based controller, and not a proven faster lap. Dry start gate recognizes existing direct-straight and new fused-straight mode labels without reducing the existing minimum count. Preserve old config; test ordinary corner in a clear track first. No physical or full-lap validation is implied.

## Image-space corner cue pilot

`image_corner: true` (default false) tracks shrinking side-wall boundary spans in raw prepared-image coordinates, not metric IPM curvature. The same extractor is used once per frame. A directional cue needs two distinct frames and a recent bilateral reference; direction memory suppresses contradictory visual cues until an independently observed ultrasonic turn has ended with two fresh bilateral image/normal-corridor checks, or the bounded history expires. During an ordinary entry, a current image cue with normal side distances, front clearance, and compatible steering can request a limited 65%-lock preview and configured approach pace. An ordinary ambiguous image falls back to the existing ultrasonic steering instead of letting unstable metric camera angles steer the car; existing C6 logic, sonar echo check, raw supervisor and actuator limits are preserved. Image exit requests straight pace only with current bilateral evidence and a confirmed turn history. Events log every image cue with original capture time. The image cue is a track-specific heuristic, not localization, and the full map predictor is not wired. Offline historical first-left footage was used to select the span heuristic; no right-corner or closed-loop performance claim is made. Keep the previous configuration and test first on one normal corner with clear track.

## Image entry continuity

After a strong image cue starts a provisional entry, a separate bounded handoff may preserve steering when both sides remain at least 0.10 m (and at least 0.02 m above the existing near-wall threshold), normal-width geometry remains and the current image cue is compatible. Initial threshold stays 0.12 m; current contradictory/stale/missing cue, near wall, missing range, front margin or invalid corridor veto the preview. No near-wall or independent supervisor threshold changes. Maximum preview 0.65 s, weak cue continuation at most 0.22 s since last distinct directional frame. It is not a committed turn, and sonar candidate/turn/C6 takes over immediately. Pending preview without eligible steering caps pace; TARGET_IMAGE_HOLD and TARGET_IMAGE_WAIT make interruptions visible. A collision was reported in the previous 100%-cap trial; verify the change with a separate reduced straight-duty tune on an empty track before restoring high pace. Console logs alone do not establish the exact initial cancellation cause.

## Course direction prior (opt-in)

Set `course_prior_start: 1` in a copy of the image-corner tuning file ONLY when starting in the straight leading to C1; select 2..6 only if the operator knows that next corner. Zero disables the prior. Sequence from measured_track: L,L,L,L,R,L. Unexpected image directions cannot enter image steering/direction memory; a contradictory frame vetoes image hold. Existing independent supervisor, raw ultrasonic steering, C6 and pace policies are unchanged. After the supervisor, a moving confirmed sonar turn is observed; three distinct fresh normal-corridor side pairs, forward clearance and low steering after at least 0.25 s confirm exit. Dry run never advances. Wrong order, stop mid-turn or timeout lose synchronization and disable image preview until the unique confirmed right turn exits, then C6 is expected. If C4 and C5 have no verified intervening corridor, the right turn can still re-anchor after exit, but early C5 assistance may be missed. This is heuristic phase tracking, not localization; false/repeated sonar turns can still miscount. course_prior events log timestamp, corner, expected, active, reason and rejected visual direction. Test the first left turn at the existing reduced straight pace; no full-lap or speed improvement claim. Do not change racing-line offset in this trial.

## Camera-led corner trial (C3 and S)

`camera_corner_control: true` requires image_corner and a known course_prior_start. It replaces the short image entry handoff with a bounded visual steering demand during ordinary turns. Current image span asymmetry sets a 65–95% nominal steering fraction, small side-sonar correction is bounded and a stronger same-direction sonar command is retained. Fresh compatible image evidence, front clearance, both side echoes and current width/opening compatibility are required. No blind steering on a timer; max attempt 1.8 s, weak cue only within 0.22 s of a distinct directional frame. Bilateral evidence ends the attempt; unknown route, missing/inconsistent cues or unsafe range fall back to the previous sensor policy. Existing C6 and independent supervisor remain unchanged. Pace while selected is at most 45% with sufficient clearance, otherwise no more than baseline/30%; this is an initial test setting, not a speed improvement claim. Camera selection and supervised commands are logged in camera_corner_control events. Start before C3 with course_prior_start=3; C4→C5 may have no verified exit corridor, so C5 camera preview is not guaranteed; existing sonar S policy remains available and right exit re-anchors C6. Test on empty track, stop after S, inspect logs before full laps. No racing-line changes.

## Outside approach and progressive camera steering

Optional `race_line_offset_m: 0.04` requests at most 4 cm toward the outside before the known next corner. The target shrinks with measured corridor width to preserve at least 11 cm nominal outer clearance; no bias in C5, an active/uncertain turn, or C6 recovery. This is a side-echo target, not a verified optimal racing line. `camera_entry_steer_frac: 0.25` starts with a bounded steering fraction and increases it as compatible side-width and opening asymmetry grow, preserving established sonar turn authority. For a normal outside approach, the entry gate permits 11 cm outer clearance while maintaining 12 cm inner clearance. No hard stop, near-wall guard, duty limits, or fallback speed changes. Both settings default to zero (previous behavior). Camera events include requested angle and outside target. Compare identical C3-to-S trials at existing pace and vary one parameter at a time. Tests are added but must be run before field use.

## Progressive-entry recovery and transient course pause

The existing nonzero camera_entry_steer_frac opts into the staged approach. A fresh compatible directional cue initially prepares the corner without steering when the front/side approach evidence is not yet sufficient. With fresh safe geometry, either width/opening growth beyond the requested outside target or a front echo <=0.65 m with adequate inside clearance permits initial steering. This threshold is a hypothesis, not a measured tangent. If visual steering drops out while sonar still describes a normal approach corridor, the outside target is eligible again even after an earlier visual attempt. Real opening, candidate/confirmed turn, near-wall, C5 or C6 recovery disables this bias. No speed or supervisor thresholds changed. A short inner NO_GUIDANCE or SIDE_ECHO_CHECK stop (up to 0.25 s since last moving command) may preserve the course hypothesis only; exit evidence is cleared, fresh observations are required after resume, and no camera override while paused. Any supervisor stop, latch, other stop, or longer pause during a confirmed turn loses sync as before. Events include the image steering stage. Compare same C2 start using existing .04/.25 tune. Not verified on hardware.

## Priority controller (separate opt-in experiment)

`config/target_tune.priority.json` selects a new single-policy controller. Copy it to a local tune. Old TargetRace/V2/V4 behavior is untouched when priority_control=false. The independent supervisor, hardware limits and hard front stop are unchanged. Raw close echoes have priority; an isolated sudden close echo still uses SideEchoCheck (motor zero until next distinct echo). A three-distinct-sample side median and pair-time derivative limit straight-line jitter. Straight/PREPARE share a rightward target up to 4 cm with nominal near+3 cm clearance, disabled at C5. Camera direction is a short-lived hypothesis filtered by known course order, not localization. A matching camera cue plus N distinct front echoes <= turn_start_m starts a turn. Initial/full wheel-angle fractions and ramp seconds are directly editable; no per-frame image angle overrides. Two distinct widened side echoes are a separately labelled ultrasonic fallback. Current side feedback may trim or override the turn; missing/unsafe geometry remains slow/stopped. Exit needs prior opening, moving command and distinct normal pairs. C4->C5 may transition on confirmed opposite opening; full S/C6 behavior is not yet field validated. Turn timeout stops the controller rather than counting an unseen corner. A priority_control event records each decision, including phase, direction source, raw-range-derived values and final supervised command. Front echo is not guaranteed tangent distance. Start from a known C2 approach with empty track. Run unit tests and dry checks first; do not proceed past dry failure. Change one local value at a time with motor off. Keep existing speed targets initially (80/50/60); actual safety overrides may reduce speed. No map-based route estimation in this stage. These defaults are hypotheses, not verified optimum values.

## Repeat tuning dry check

Priority controller dry start evidence is at least 10 total PRIORITY_STRAIGHT/PRIORITY_PREPARE steps with a normal max_run_s end. Legacy mode checks are unchanged. Default dry run remains 3 seconds. For repeat parameter tuning only, append `--quick-check` to the target_tune run command for a 1.5-second motor/servo-off dry run; priority_control must be true. All sensor, camera, stationary steering, start-mode, preflight and live supervisor checks remain in force, as does explicit GO. A quick-check failure blocks practice; use the default check to diagnose. Do not use quick check as a substitute for full validation after controller or hardware changes.

## Priority exit recovery and turn pace

The priority example tune now requests 60% entry / 70% confirmed corner (straight 80%, fallback 30% unchanged). Local copies must be edited explicitly. Turn trigger and angle profile unchanged. Observe two distinct raw opening echoes even during side recovery. Normal corridor exit no longer requires centring or a 10 cm minimum on both sides; the existing near-wall threshold, raw supervisor, front clearance and valid-width checks still apply. RECOVER uses straight PD before completion, restores the right target except at the C4->C5 connector, and requires the configured count of distinct safe pairs before advancing. If opening was missed, a camera-started turn can use two fresh bilateral frames in a normal corridor plus command-derived signed rotation >= 0.95 rad (estimated duty curve and mapped wheel angle; not measured yaw, no map/pose). No timer-only exit. Timeout remains unchanged and is checked even during near recovery. Logs include evidence, count and rotation estimate. Higher pace is an experiment hypothesis, not validated: do not test higher pace until the exit logic works without side-contact events at the previous settings; preserve all safety limits. 
