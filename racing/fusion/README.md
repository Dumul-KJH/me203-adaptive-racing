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
- `camera_model.py`: pinhole camera over a flat floor with pitch, roll and height.
- `boundary.py`: wall-floor boundary per image column (numpy, on the Pi).
- `perception.py`: boundary -> `TrackState`, with shake (suspension) compensation.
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
- `HardwareParams.front_pins`: set to BCM (23, 24) = physical pins 16 / 18 (trigger, echo)
- `HardwareParams.min_moving_duty`
- Racing camera (`PerceptionParams`, the camera is disabled with a warning
  while these are missing): `lens_x_m` (lens forward of the rear axle),
  `height_m`, `tilt_rad`, `vfov_rad`, `lens_y_m`, and
  `front_sensor_ahead_of_lens_m` (front-wall pitch estimate is off without it).
- `BoundaryParams`: check the floor / wall detection on real track images.

Also fill in the vehicle dimensions at the top of
`racing/course/line_tracing_low_mount.py` for the line stage.

## On the Raspberry Pi (from the repository root)
```sh
python3 -m racing.fusion.run_course --dry                    # sensors only, motor off
python3 -m racing.fusion.run_course --dry --from-line --show
python3 -m racing.fusion.run_course --from-line              # full run
python3 -m racing.fusion.run_course --from-line --no-camera  # ultrasonic only
```
Logs are written to `racing/fusion/logs/` (ignored by git). The log has the
camera mode and the estimated pitch / roll / height per step.

## Racing camera and shake compensation
The lens is about 24 mm above the floor, so 1 deg of pitch moves a floor point
50 cm ahead by more than 10 %. The suspension changes the pitch while driving,
so the pose is estimated instead of assumed:
- Pitch on straights: the two wall-floor boundaries meet at the vanishing
  point; its height is the pitch of that frame. Only walls within
  `line_fit_range_m` are used, so a bend farther ahead does not bias it.
- Pitch in bends and corners (no vanishing point): the pitch is solved so
  that the nearest wall straight ahead is at the front ultrasonic distance.
- Roll and lens height: chosen so that the camera's two wall positions match
  the side ultrasonic distances (needs no exact track width). Only while the
  car is nearly parallel to the walls; slowly filtered.
- Without measurements the values return slowly to the resting pose.

Track estimate: `STRAIGHT` (centreline between the two fitted walls, with
lateral and heading error), `BEND` (every visible wall point moved half a
width inwards, averaged by distance; works with only the outer wall in view),
`OPENING` (aim at the widest open direction, last resort).

Current limits:
- The racing camera has only been checked in the simulator with synthetic
  boundaries. `boundary.py` has not seen real track images.
- The ultrasonic sample used for the pitch can be up to one sensor cycle old;
  fast bounce makes this less accurate.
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
python3 -m racing.fusion.sim --perception --bounce-pitch-deg 1.5 --bounce-roll-deg 1 --bounce-height-mm 2
python3 -m racing.fusion.sim --perception --bounce-pitch-deg 1.5 --no-shake-compensation   # comparison
```
Simulation results are not real vehicle results. By default the simulated
camera hands the controller an ideal centreline plus noise. With
`--perception` it renders the wall-floor boundary seen from a bouncing car
and runs `perception.py`; the bounce is an assumed sinusoid and the boundary
is exact plus pixel noise, so this does not show that real images work.
