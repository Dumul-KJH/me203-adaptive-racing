# v1 - 12 V: line tracing + traffic light, then racing

- **Commit:** `d9a8222` (2026-12-07), branch `claude/trusting-shannon-703q29`
- **Supply:** 12 V (all duties are used as given; this version has no `--battery-v`)

## Command used on the field

Run from inside this folder on the Raspberry Pi:

```bash
python3 -m racing.side_sonar.run --drive --from-line --curve-follow --recover-line --lens-to-rear-axle-mm 243 --save-every 0 --straight-duty 100 --approach-duty 100 --corner-duty 100 --s-duty 80
```

Options the racer does not know (`--curve-follow --recover-line --lens-to-rear-axle-mm 243
--save-every 0`) are passed on to the line-tracing stage. Without `--drive` nothing moves.
The line stage waits for Enter before it starts.

Effective duties (%): straight 100, approach 100, corners C1-C6 = 100, 100, 100, 80, 80, 100
(`--s-duty` sets C4 and C5, the S bend).

## Sequence

1. **Pre-check:** racing options are validated before the line stage starts.
2. **Line stage** (`racing/course/line_tracing.py`, servo centre 94 deg): follows the tape
   (curve follow, line recovery), stops at the red light with the wheels set along the tape.
3. **GO on green:** the line stage hands its `Car` to the racer at once (motor stopped).
   `RecenteredCar` converts steering to the racer's servo centre (85 deg).
4. **Launch (0.5 s):** max duty, no corner detection. The car first turns by half the tape
   heading from the stop (at most 10 deg); the turn is ended by the right wall reading,
   then that right-wall distance is held. The first 5 pings are right only, then R, R, L.
5. **Racing:** side-sonar controller for 3 laps (`--laps`), then stop. Lap times are
   printed at the end and saved to `logs/side_sonar/<time>/laps.json`.

## Field result

The 12 V line + course run logged on 12-08 used `e867f64`, the commit right before this
one: 3 laps 8.27 / 8.30 / 7.99 s. This commit only changed the launch (step 4).
