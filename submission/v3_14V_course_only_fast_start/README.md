# v3 - 14 V: course only v2 (fast start)

- **Commit:** `24acb23` (2026-12-08), branch `claude/trusting-shannon-703q29`
- **Supply:** 14 V (default of `--battery-v` in this version)

## Command used on the field

Run from inside this folder on the Raspberry Pi:

```bash
python3 -m racing.side_sonar.run --drive --from-green --straight-duty 100 --approach-duty 100 --corner-duty 100 --s-duty 75
```

Place the car at the traffic light, pointing straight ahead, press Enter and wait for green.
The start-up output should read:

```
supply 14 V: duty straight 100.0 approach 85.7 corners 85.7, 85.7, 85.7, 64.3, 64.3, 85.7
```

Duties are given as 12 V values; corner, S and approach duties are scaled by 12 / 14.

## Sequence

1. **Prepare first:** all slow racing set-up (imports, log files, ultrasonic sensors) is done
   before the light is watched (`prepare()`).
2. **Wait for green:** `line_tracing --wait-green`; GO on the first green frame
   (`WAIT_GREEN_CONFIRM` = 1). The camera is not stopped at GO (it is closed after the race),
   and the motor goes to max duty before the first ping.
3. **Launch (0.5 s):** wheels centred, max duty, no corner detection, alternating pings.
4. **Racing:** side-sonar controller for 3 laps, then stop; lap times at the end.

## Changes against v2

- Fast start (steps 1-2 above).
- 14 V default. From 13.5 V the C4 -> C5 handover comes earlier: the outer wall only has to
  pass 0.15 m (was 0.17) after a 40 deg (was 45) turn in C4.
- S-bend duty 75 instead of 80 on the command line.

## Field result

Completed the course in one field run, our best run. There is no log of this run, so no
lap time was recorded.
