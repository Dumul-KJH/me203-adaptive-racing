# Course Stage: Downward-Camera Line Tracing & Traffic Light Alignment

`racing/course/line_tracing.py` implements the downward-camera line-tracing,
reverse line-recovery, red-light stop, camera-only left-edge alignment, and
green-light departure stage on branch `feat/b-downward-line-tracing`.

## Active Hardware Summary

- **Camera**: 1× vertical downward-facing Pi Camera (`pitch ≈ 90°` down,
  `rotate-180` default), lens height `59.0 mm`, `24.0 mm` ahead of body front
  (`243 mm` ahead of rear axle, `12.5 cm` ahead of body centre), `HFOV 53.5°`,
  `VFOV 41.4°`, `30 fps` locked (`640×480` capture → `160×120` processing).
  Used exclusively for line tracing and traffic-light alignment (ultrasonic
  sensors are not used in this stage).
- **Ultrasonic sensors** (installed for the racing stage):
  left `+60°` `(0.240, +0.065)` BCM `5/6`, front `0°` `(0.261, 0)` BCM `23/24`,
  right `-60°` `(0.240, -0.065)` BCM `17/27`.
- **Full specification**: see [`docs/HARDWARE.md`](../../docs/HARDWARE.md) and
  [`config/field_measurements.json`](../../config/field_measurements.json).

## Run Command (Raspberry Pi)

```bash
source ~/venvs/mecha/bin/activate
python3 -m racing.course.line_tracing --center --curve-follow --recover-line \
  --lens-to-rear-axle-mm 243 --save-every 0
```

Use `--save-every 0` on the Pi to avoid SD-card write stalls (`~30–32 ms` loop).
