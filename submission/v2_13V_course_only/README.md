# v2 - 13 V: course only (start at the green light)

- **Commit:** `6702a65` (2026-12-08), branch `claude/trusting-shannon-703q29`
- **Supply:** 13 V (default of `--battery-v` in this version)

## Command used on the field

Run from inside this folder on the Raspberry Pi:

```bash
python3 -m racing.side_sonar.run --drive --from-green --straight-duty 100 --approach-duty 100 --corner-duty 100 --s-duty 80
```

Place the car at the traffic light, pointing straight ahead. The line stage only watches
the light (no line following) and waits for Enter before it starts.

Duties are given as 12 V values. Corner, S and approach duties are scaled by 12 / 13 so the
motor sees the same mean voltage as at 12 V; the straight duty is kept (the extra voltage is
for the straights). Effective duties (%): straight 100, approach 92.3,
corners C1-C6 = 92.3, 92.3, 92.3, 73.8, 73.8, 92.3.

## Sequence

1. **Wait for green:** `line_tracing --wait-green` with the wheels centred and the motor off.
   GO needs 2 consecutive green frames. The camera is closed, then racing is set up.
2. **Launch (0.5 s):** wheels centred, max duty, no corner detection and no wall holding
   (the area next to the light is open). Left and right are pinged alternately.
3. **Racing:** side-sonar controller for 3 laps, then stop; lap times at the end.

## Changes against v1

- `--from-green` course-only start and a straight launch (`launch_straight`).
- Supply-voltage scaling (`--battery-v`, `with_battery`); the line stage scales its motor
  duty too (`Car.duty_scale`, `SUPPLY_TRIM`).
- S bend: C4 unwinds earlier (`s_unwind_curvature` 1.0 -> 0.7). From 13.5 V the C4 -> C5
  handover also comes earlier (`FAST_SUPPLY_TUNING`; not active at 13 V).

## Field result

12-08, this commit: 3 laps 7.89 / 7.83 / 7.91 s, no wall contact.
