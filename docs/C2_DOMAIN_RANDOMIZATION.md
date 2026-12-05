# C2 domain randomization — offline HOLD

User constraints: all walls and floor reassembled with small deviations; Monday shared track time limited; no on-site training, photo matching, or repeated calibration as a requirement. Keep V2.1 backup and stable straight/live supervisor unchanged. No live deployment of this experimental filter.

## Reproduce (PC NumPy/SciPy)
    OPENBLAS_NUM_THREADS=1 python -m racing.simulation.c2_randomized --seeds 7 19 42 --speeds .35 .55 .8
    OPENBLAS_NUM_THREADS=1 python -m racing.simulation.c2_randomized --near-start --seeds 7 19 42 --speeds .35 .55

Executed equivalent commands locally (separate mode batches), NumPy 2.3.5, SciPy 1.17.0. Source FNV1a fe93ac29, SHA256 751e9a342c43c5760964a90af462405f4a6838cbcce16034c2044573ed9c5371. Existing c2_temporal.py FNV1a b43dfbaf. 45 farther-start and 30 nearer-start cases; same 3 seeds, not 75 independent environmental samples. One additional nominal diagnostic run was performed before final harness revisions; not included below.

Polygonal wall ray truth versus analytic map filter. No raw pixel segmentation/texture or true sonar beam/echo physics. Width .42-.48m, radius .34-.42m, speed scale .7-1.3, lag .04-.15s, yaw ±10deg, lateral ±6cm, pitch ±2deg, roll ±2deg, height 22–28mm, echo Gaussian std 1–3cm, dropout 0–15%, staggered captures and delivery delay. Assumed speed per duty, acceleration, servo dynamics, body geometry. Same fixed nominal 48.5cm peak radius, 18cm curvature ramp, lookahead .30m. 600 particles; expanded state adds roll, height, speed/wheel/lag. Fixed-lag retrospective events processed only after delivery, approximate mean extrapolation. No live hardware, training, or motor control. These are sampled body-envelope margins, not continuous collision certificates. Oracle and ungated modes omit safety guards by design for diagnosis; guarded modes use a simplified experimental guard, not the field supervisor. No test of full course or C4/C5. Actual Pi latency is unmeasured.

| mode | farther complete / 9 | nearer complete / 6 | total complete / 15 | model margin violations | time limit |
|---|---:|---:|---:|---:|---:|
|oracle|9|6|15|0|0|
|filter|7|5|12|3|0|
|adaptive|5|5|10|5|0|
|guarded|0|0|0|0|15|
|adaptive_guarded|0|0|0|0|15|

Farther start min sampled gaps (cm): oracle 8.68, filter -0.82, adaptive -1.08. Nearer: oracle 8.67, filter -0.49, adaptive -0.93. Ungated estimates: farther mean per-run position RMSE 10.51cm and 11.45cm, nearer 7.23cm and 7.20cm. Guarded far start commanded motion in only three ticks across nine runs per guard (strict missing front policy; nominal front hit often outside 1m, not equivalent to current live handling). Near start: 201 and 241 moving ticks across six runs; none finished in 10.04s. No claim that the additional states improve reliability. Synthetic filter error can be worse than physical path feasibility. HOLD for live integration; never disable supervisor merely to pass this benchmark.

## Existing static capture (not training)

20261205_235015_C2.zip / stations.json actually inspected: eight stations, nominal 5cm increments, 4cm right bias, no absolute pose labels. Front median 79.2–88.9cm, despite nominal 35cm cumulative advance. Camera ridge medians 60,61,60,61,62.5,65,64,67.5px, matching direction frames zero in these station summaries. Therefore single front echo is not a verified longitudinal landmark and fixed pixel threshold is not robust. No station data committed or used as a photo database.

## Decisions and next gate

Do not promote map localization to field control based on this experiment. Full-track speed optimization and SAFE/RACE/FAST selection remain pending. Evaluate bounded local wall-geometry/turn-direction control and uncertainty-aware trajectory ensembles without requiring absolute pose or a dense reference database. Validate against actual logs, then synthetic held-out scenarios, full track including S, and real motor-off/low-duty checks. A high camera may improve geometric conditioning if mechanically allowed, but is not assumed. The field fallback is the existing version with prior two-lap evidence, not a verified three-lap solution. No live speed increase before stopping distance/steering/sensor checks. Monday tests should verify already-selected candidates rather than gather a dataset; if new candidate fails, preserve fallback. No full unit suite or Pi run executed for this commit.
