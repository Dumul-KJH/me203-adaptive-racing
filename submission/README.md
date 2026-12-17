# ME203 Adaptive Racing - Code Submission (side-sonar racer)

This archive holds the three code versions we ran on the field. Each folder is
self-contained: copy it to the Raspberry Pi and run it from inside that folder.

| Folder | Commit | Supply | What it does |
|---|---|---|---|
| `v1_12V_line_and_course/` | `d9a8222` | 12 V | Line tracing + traffic light (stop at red), then side-sonar racing from the green light |
| `v2_13V_course_only/` | `6702a65` | 13 V | Course only: the car waits at the light and races from the first confirmed green |
| `v3_14V_course_only_fast_start/` | `24acb23` | 14 V | Course only v2: like v2 with a faster start on green |

Every folder has its own `README.md` with the exact command, the settings and
what changed against the previous version.

## Code changes for the submission: comments only

We added only comment lines (`#`): a header block at the top of every file and a
short English comment above each function or class that had no docstring.
We checked that the Python syntax tree (`ast.dump`) of every file is identical to
the demonstrated commit, so the program runs exactly as on the field. All code and
comments are in English (ASCII only).

## How the racer works (all versions)

- **Sensors used for racing:** only the two side ultrasonic sensors, pointing
  +60 deg (left) and -60 deg (right) from straight ahead. No front sensor. The
  camera is used only by the line-tracing / traffic-light stage, never for racing.
- **Ping timing:** left and right are pinged alternately (about 10 ms each); the
  controller uses the median of the last 3 readings within 45 ms per side.
- **STRAIGHT mode:** with the +/-60 deg beams, (R - L) / 2 is proportional to the
  lateral position of a point about 0.33 m ahead of the rear axle, so it is used as
  a look-ahead steering target (3 cm right of centre, because most corners are left).
- **Corner entry:** when the inner wall disappears (large reading or TIMEOUT). The
  corner order is known (C1-C6 = L, L, L, L, R, L), so the expected side is checked.
  A false entry is cancelled if the inner wall is seen again before 35 deg of turn.
- **CORNER mode:** feed-forward curvature plus a PD term that holds the outer wall
  distance. If the outer wall is very close (<= 6 cm), full lock is held for 0.15 s.
- **S bend (C4 -> C5, no straight in between):** the controller hands over from C4
  (left) to C5 (right) once the outer side opens after a minimum turn angle.
- **Speed:** separate duties for straights, corner approach, corners and the S bend.
- **Stop:** after the lap limit (`--laps`, default 3) or a safety stop
  (both sensors silent for 0.5 s, or a corner longer than 6 s).

## Files (identical set in every version)

| File | Role |
|---|---|
| `racing/side_sonar/run.py` | Raspberry Pi entry point: options, sensors, motor, logging, start sequence |
| `racing/side_sonar/controller.py` | Hardware-free racing controller (STRAIGHT / CORNER / STOP) |
| `racing/side_sonar/config.py` | All racing parameters: geometry, sensors, servo, course order, tuning |
| `racing/side_sonar/steering.py` | Curvature <-> steer <-> servo angle conversion |
| `racing/course/line_tracing.py` | Team line-tracing + traffic-light stage (camera); hands its Car to the racer on green |
| `racing/course/line_tracing_low_mount.py` | Earlier team line tracer; the racer only uses its `Car` (motor + servo) |
| `racing/fusion/sonar.py` | Ultrasonic sensor driver (RPi.GPIO) |
| `racing/fusion/params.py` | Measured hardware values (ultrasonic GPIO pins, ping interval) |
| `racing/interfaces.py` | Shared data types (`RangeSample`, `RangeStatus`) |
| `racing/**/__init__.py` | Package markers |

Offline tools from the repository (simulator, bench tools, unit tests) are not part
of this submission; only the files the runner imports are included.

## Requirements

Raspberry Pi with Python 3, `RPi.GPIO`, `numpy`, `opencv-python` (cv2) and
`picamera2` (camera only needed for the line / traffic-light stage).
Without `--drive` the runner is dry (sensors and decisions only, no motor output).
Logs are written to `logs/side_sonar/<time>/` inside the folder you run from.

## Field results

| Date | Version | Result |
|---|---|---|
| 12-08 | 12 V line + course (logged with `e867f64`, the commit before v1) | 3 laps: 8.27 / 8.30 / 7.99 s |
| 12-08 | v2, 13 V course only (`6702a65`) | 3 laps: 7.89 / 7.83 / 7.91 s, no wall contact |
| field demo | v3, 14 V course only v2 (`24acb23`) | Completed the course in one field run (best run); no log, so no lap time |

v1 (`d9a8222`) differs from `e867f64` only in the launch right after the line stage
(how far the car turns at the start, ended by the right wall, and right-only first pings).
