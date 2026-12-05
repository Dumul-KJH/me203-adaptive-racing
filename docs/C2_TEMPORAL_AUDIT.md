# C2 temporal localization audit — OFFLINE ONLY

Adds a separate vectorized particle experiment inspired by the existing
pose_filter.py. Does not replace the existing filter or change live code,
tuning, motor, supervisor, or the S-connector. No field authorization.
1200 particles over pose, speed scale, radius, width and camera pitch.
Approximate local analytic C2 walls, central sonar rays, wall-floor pixel
projection; reject observation when <10% weighted support, robust mixture
otherwise. Capture-order retrospective replay; not live out-of-sequence
filtering. Motion nominal 0.011*duty m/s times uncertain scale, not measured
at current duty. No coast, slip, actuator lag, beam/echo model, continuous
swept body constraints, pitch-roll dynamics, or actual position ground truth.
Start x uniform [-2.5,-.4] m relative to nominal incoming tangent; not measured.
Posterior intervals are particle quantiles, not calibrated confidence bounds.

## Executed offline
Local container ran the same module with NumPy and existing camera_boundary
(FNV1a d8bc3230) and camera_model (ca0cd498), from supplied run
20261206_010030_race1 (pure-pursuit-c2.tar.gz).
208 command/control rows, 209 sonar rows, 108 decoded saved frames.
Synthetic: 3 seeds x 3 cases, 121 ticks each, same-family sensor simulator
and narrower initial x [-1.1,-.7] m. RMSE / max error in cm:
| seed | nominal | geometry | dropout |
| --- | --- | --- | --- |
|42|1.64 / 3.39|1.74 / 3.21|1.05 / 2.28|
|19|1.02 / 2.17|1.15 / 1.97|1.47 / 2.91|
|7|1.33 / 3.60|1.66 / 3.35|2.26 / 4.87|

All nine had zero narrow_candidate ticks; these are not localization acceptance
passes. Dropout assertions passed. Replay seed 42: accepted 271, mismatch 44,
unavailable 2, narrow 43/208. Seed 19: accepted 270, mismatch 45, unavailable 2,
narrow 30/208. Narrow is an experimental diagnostic requiring recent camera and
both sides plus marginal central-90% widths <=8 cm x, <=5 cm y, <=.15 rad yaw;
never live authorization and not a guarantee of accuracy.

| relative command time s | seed 42 x90 cm | seed 19 x90 cm |
| --- | --- | --- |
|2.809|[-99.1,-72.3]|[-107.3,-38.1]|
|3.461|[-60.1,-34.7]|[-88.0,-26.3]|
|3.789|[-49.0,-10.3]|[-22.4,-9.9]|
|3.949|[-37.5,-1.9]|[-17.6,-6.5]|
|4.368|[7.3,16.7]|[-1.5,8.5]|

Neither seed narrow at the listed times. At observed path entry near 3.789 s,
posterior range varies considerably; do not connect to steering. Particle
collapse / wrong-map association can produce narrow but wrong distributions.
Next: obtain known stationary C2 poses, actual low-duty travel and servo
response, quantify geometry and repeat replay against independent truth.
Use measured initial pose and explicit uncertainty, reject ambiguity; only then
motor-off shadow and safety-gated low-speed control. No actual racing required
for current code.

## Reproduce
On a PC with NumPy and OpenCV:
    python -m racing.simulation.c2_temporal --seed 42
    python -m racing.simulation.c2_temporal --run /path/to/run --seed 42
Repeat seeds 19, 7 (synthetic), 19 (replay). JSON output includes per-command
trace. Actual sensor recordings are not committed.
