# Field-day tools (A1 measurements, logging, replay)

Field procedure and commands: [docs/FIELD_DAY.md](../../docs/FIELD_DAY.md).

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

No module defines GPIO pins, duty conversion or camera settings, and none
lifts an existing safety gate. `--pc-fake` numbers are not vehicle data.
