# Two-pass field workflow and local geometry experiment — no new live controller

User wants a first exploratory lap/course attempt, then an offline review
and a second faster/more stable attempt. Same-day geometry is useful
calibration evidence, not a mandatory training set or an exact exam map.
No modification/external input while the official vehicle is moving; use
PC review during practice, not official trials unless explicitly permitted.

## Local geometry diagnostic
8,000 synthetic C2 relative-pose/width/radius/pitch/roll/height templates,
not reference photos. Direct steering consensus from current image edge
shape and both side echoes, no integrated global pose. A broad consensus
spread falls back to bounded lateral feedback; near side correction does
not reduce an already-away request. This is only an offline hypothesis.
Uses prior C2 simulator and existing simplified simulated front guard.

    OPENBLAS_NUM_THREADS=1 python -m racing.simulation.c2_randomized --near-start --seeds 7 19 42 --speeds .35 .55 --modes local_geometry local_geometry_diagnostic

Executed 12 cases, same environment seeds as previous near-start study.
| mode | speed m/s | completed | time limit | sampled body-margin violation |
|---|---:|---:|---:|---:|
|local_geometry|.35|0|3|0|
|local_geometry|.55|0|3|0|
|local_geometry_diagnostic|.35|3|0|0|
|local_geometry_diagnostic|.55|1|0|2|

Guarded cases minimum sampled gap >=7.04 cm but none finished; strict
front missing policy is a major limitation of this simulated guard and
differs from the real supervisor. Diagnostic at .35 m/s completed in
7.88/7.52/5.88 s with min sampled gaps 3.96/7.26/5.61 cm. At .55 m/s,
seeds 7 and 42 violated model margin (-.32/- .13 cm), seed 19 completed.
Never remove live safety to make this benchmark pass. No actual-image
validation, full course, independently held-out scenarios, or Pi timing.
HOLD local geometry and all prior experimental filters for live deployment.

## First pass
V2.1 backup c9cf22db3606ab9c4389e6400e7434e381b6bb56 remains unchanged.
Verified exact source equality of side_turn_v2.py, fusion/controller.py and
field/supervisor.py between backup and parent 2df688e. Current runner and
profiles differ; not an assertion of bitwise-equivalent hardware behavior.
Prior operator-reported two laps is not a verified three-lap completion.
Use only the previously measured and rechecked low-speed profile; do not
reuse estimates or pre-repair speed/coast evidence without verification.

    ME203_SIDE_TURN=2 python3 -m racing.field.experiment --resume --profile slow-10 --record-video --video-every 2 --dry-seconds 5 --max-run-s 120 --measurements config/field_measurements.json

The V2 route is ultrasonic control with recorded camera video, not the new
camera path controller. Do not pass --camera-control. The existing gate
must pass; if the current motor/steering/braking checks are missing, stop
and obtain required measurements. Profile slow-10 previously had a 30%
cap; inspect actual gate, do not assume it is still 30. Start in clear
straight corridor before first corner, with track operator approval.
End after three laps or safety issue in practice; record operator count
and contacts. Do not infer laps from mode names.

## Offline review and second pass
    python3 -m racing.field.test_day_review path/to/first_run
    python3 -m racing.field.test_day_review path/to/first_run path/to/second_run

With independently measured official-style times for two complete,
contact-free runs on the same layout, add --same-layout --official-seconds
FIRST SECOND. Otherwise no time-improvement claim. The tool distinguishes
command-log elapsed from actual lap times and 'straight_like'/'corner_like'
from mapped segment IDs. V2 has no camera pose in control rows; straight
width candidate may be unavailable even when video exists. Review actual
logs offline; use the original audit for camera-supported width only.
No auto-tuning or automatic speed increase. The stored measurement flag
does not prove current measurements. Missing/stopped/incomplete logs HOLD.
After an observed three-lap success, review candidate only, then validate
again with the actual safety gate. If insufficient test time, retain last
verified configuration; no guarantee of major time savings.

Executed six focused unit tests in existing offline source workspace.
Actual 20261206_010030_race1 (pure-pursuit-c2) review: command span
6.690703 s, straight_like 3.401977 s, corner_like .064223 s,
wall_approach .770989 s, stopped 2.324747 s, other_moving .128767 s.
Dominant stop PRIORITY_NEAR_RIGHT 1.970967 s, minimum fresh side .038990 m.
HOLD_SPEED_REVIEW_FAILURE. Also ran comparison with stable-straight-corner
archive: incomplete/unknown lap observations, no valid time comparison.
Full current repository suite not run; no field hardware action.
