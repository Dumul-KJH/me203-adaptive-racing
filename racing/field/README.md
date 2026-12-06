# Field-day tools (A1 measurements, logging, replay)

Field procedure and commands: [docs/FIELD_DAY.md](../../docs/FIELD_DAY.md).
Integrated practice runner (preflight -> measurements -> dry -> practice runs -> analysis):
[docs/EXPERIMENT.md](../../docs/EXPERIMENT.md), `python3 -m racing.field.experiment`.

| Module | Purpose | Reuses |
|---|---|---|
| `drive_test.py` | motor/steering direction, minimum duty, speed, acceleration, PWM-0 stop distance | `line_tracing_low_mount.Car`, `fusion.sonar.UltrasonicReader` |
| `sonar_test.py` | ultrasonic distance / status / timing / cross-talk recorder | `UltrasonicReader`, `fusion.params.HardwareParams` |
| `camera_record.py` | on-board video (+ ultrasonics) without driving | `line_tracing_low_mount.PiCam` |
| `run_logged.py` | full course / racing run with synchronized recording (line stage: detections, `SideSonar`, centring in `finish.csv`) | `fusion.run_course.main` (unchanged) |
| `replay.py` | offline fusion + A2 replay, perception on saved video, frame export | `FusionController`, `WallPerception`, A2 `RacingController` (offline) |
| `measurements.py` | one measurement file -> A2 config, fusion overrides, simulator suite; servo angles from `SERVO_CENTER`, camera sign check (line x + = right, racing y + = left) | `ControllerConfig`, fusion params, `racing.simulation` |
| `recorder.py` | bounded-queue background writer (CSV + video), drop counts | - |
| `hooks.py` | recording subclasses / wrappers and `instrument()` patching | - |
| `hardware.py` | open B's hardware classes, or PC fakes (`--pc-fake`) | - |
| `experiment.py` | integrated runner: sessions / resume, operator-confirmed checks, missing measurements, gate, dry run, practice runs | everything above, `run_course.race` |
| `profiles.py` | steering limit + duty cap per profile; stop distance at the same duty; blockers | `measurements`, fusion params |
| `steering_map.py` | Car.steer <-> servo requested/applied (SERVO_LIMIT) <-> wheel angle per side, measured / interpolated / extrapolated | circle tests |
| `supervisor.py` | wraps B's `FusionController`: side TIMEOUT confirmation, turn evidence, front clearance bound, fault latch, stale / loop delay, contact; only removes motor output | `FusionController` (unchanged) |
| `race_session.py` | one recorded race: B `race()` + supervisor + per-side command adapter (`command.csv`) + background camera | `run_course.race` (unchanged) |
| `analysis.py` | run report: drive time, sensor errors, control P50/P95/P99, saturation, stops, candidates (never applied) | `racing.logging.merge_run` |

No module defines GPIO pins, duty conversion or camera settings, and none
lifts an existing safety gate. `--pc-fake` numbers are not vehicle data.
