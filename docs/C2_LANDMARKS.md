# C2 known-pose station capture and held-out landmark audit

Offline/sensor-only; no autonomous driving, no pose-filter or control authority.
Reuses corner_calibrate, CameraLogger, RunRecorder and reference_match.
New --known-poses mode records explicitly operator-measured rear-axle pose
and sample time interval. It never derives ground truth from sonar, image row,
elapsed time or PWM. Old incremental calibration remains unchanged.

## Coordinates and measurement

C2 local incoming centreline tangent (start of circular bend) is (0,0).
Incoming direction is +x; left is +y; yaw is left-positive from incoming
direction. All typed values are cm, cm, degrees. Use a ruler/tape and
straightedge, with marks outside the driving surface, and reference the rear
axle midpoint, not bumper or camera. Record how tangent/centreline were
identified and estimated measurement error. If tangent is ambiguous, record
that offset; do not label inferred map coordinates as exact truth.

Start on the incoming straight and independently reposition the unpowered
car at x=-90,-70,-50,-35,-25,-15 cm, y=0, yaw=0, where physically clear.
Example input: -35 0 0. Wait for MOVE before touching car again.
Do not force the final stations if the bumper/body would intersect a wall.
For separate query capture, repeat these positions independently and use
intermediate positions if feasible; later add measured lateral and yaw
variation and curved/exit stations. No driving is required.
Do not treat repeated frames from one stationary dwell as independent tests.

## Capture on Pi
    python3 -m racing.field.corner_calibrate --corner 2 --known-poses --condition c2-reference-A --hold 1.5 --seconds 300 --out-base logs/field/c2_landmarks
Repeat with --condition c2-query-B. Type q at end. A 0.25 s settling interval
is excluded; station JSON includes pose, absolute sample time range, sample
quality and distinct sonar counts. Record manually measured track width and
tangent uncertainty separately. Do not change measurement config between runs.
Capture uses existing raw MP4/frame log; if video fallback is AVI, the
existing reference_match reader needs adaptation before audit.

## Offline on PC
    python3 -m racing.simulation.c2_landmarks /path/to/reference /path/to/query
Uses median descriptor and sonar ranges per stationary mark, requires at least
three usable stations per run and checks matching measurement hashes.
Scores are visual + sonar; ambiguity rejection compares physically distinct
reference poses (8 cm / .15 rad). Thresholds .60 visual, .04 separation,
.10 m sonar are experimental, not calibrated. Candidate coverage and error
are reported against independent operator labels. Nearest-station output
has finite reference-grid resolution; no continuous localization claim.
No control authorization. Test data still needs to be collected; no accuracy
or stability result claimed. Existing live controller unchanged.
