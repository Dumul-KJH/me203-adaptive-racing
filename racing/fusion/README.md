# Fusion racing controller (B)

Camera + ultrasonic racing controller, plus the Raspberry Pi runner that hands
over from the line-tracing stage on the green light.

## Files
- `params.py`: every measured and tunable value. Search for `[MEASURE]` (must be
  measured on the real car or track) and `[TUNE]` (starting values).
  - `FusionParams`: controller values.
  - `HardwareParams`: GPIO pins, ultrasonic timing, motor duty mapping.
- `controller.py`: `FusionController(params).step(sensors, track, now_s)`.
  Hardware free.
- `sonar.py`: trigger/echo ultrasonic reader for Raspberry Pi GPIO.
- `run_course.py`: line tracing -> green light -> fusion racing on the Pi.
- `sim.py`: 2D PC simulator with an example track (not the real track).
- `steering_circle.py`: drive a slow circle at a fixed servo angle to measure
  `vehicle.max_steering_rad`.

## Before driving the real car
Fill in the `[MEASURE]` values in `params.py`. The runner refuses to start
while any of them is missing:
- `track.width_m` (0.45 m is preliminary, re-measure) and the expected range
  `track.width_min_m` / `track.width_max_m` (0.40-0.50 m for now)
- `vehicle.wheelbase_m`, `vehicle.max_steering_rad`
- `ultrasonic.side_sensor_offset_m`, `ultrasonic.max_range_m`
- `speed.front_stop_m` (include the measured braking distance)
- `HardwareParams.front_pins` (only required without `--dry`)
- `HardwareParams.min_moving_duty`

Also fill in the vehicle dimensions at the top of
`racing/course/line_tracing_low_mount.py` for the line stage.

## On the Raspberry Pi (from the repository root)
```sh
python3 -m racing.fusion.run_course --dry                    # sensors only, motor off
python3 -m racing.fusion.run_course --dry --from-line --show
python3 -m racing.fusion.run_course --from-line              # full run
```
Logs are written to `racing/fusion/logs/` (ignored by git).

Current limits:
- Racing camera perception is not implemented, so the real car runs in
  ultrasonic-only mode for now.
- No lap counting or finish-line detection. The run stops after `--max-run-s`
  or Ctrl+C.
- Steering sign: `ControlCommand` is left positive, `Car.steer(+1)` turns right.
  `run_course.to_car_command` flips the sign once. Check it with `--dry` first.
- Not tested on the real car.

## Simulation
```sh
python3 -m racing.fusion.sim
python3 -m racing.fusion.sim --no-camera
python3 -m racing.fusion.sim --camera-dropout 0.3 --track-width 0.40
python3 -m racing.fusion.sim --track-width 0.40 --track-width-max 0.50   # width varies along the track
```
Simulation results are not real vehicle results. The simulated camera hands
the controller an ideal centreline plus noise; it does not show whether the
real low-mounted camera can detect the walls.
