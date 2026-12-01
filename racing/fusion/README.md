# Fusion racing controller (B)

Camera + ultrasonic racing controller. Hardware free: it only turns sensor
data into a `ControlCommand`. The hardware adapter and the camera perception
that produces `TrackState` are separate.

## Files
- `params.py`: every measured and tunable value. Search for `[MEASURE]` (must be
  measured on the real car or track) and `[TUNE]` (starting values).
- `controller.py`: `FusionController(params).step(sensors, track, now_s)`.
- `sim.py`: 2D PC simulator with an example track (not the real track).

## Before driving the real car
Fill in the `[MEASURE]` values in `params.py`. The controller refuses to start
while any of them is `None`:
- `track.width_m` (0.45 m is preliminary, re-measure)
- `vehicle.wheelbase_m`, `vehicle.max_steering_rad`
- `ultrasonic.side_sensor_offset_m`, `ultrasonic.max_range_m`
- `speed.front_stop_m` (include the measured braking distance)

## Simulation
```sh
python3 -m racing.fusion.sim
python3 -m racing.fusion.sim --no-camera
python3 -m racing.fusion.sim --camera-dropout 0.3 --track-width 0.40
```
Simulation results are not real vehicle results. The simulated camera hands
the controller an ideal centreline plus noise; it does not show whether the
real low-mounted camera can detect the walls.
