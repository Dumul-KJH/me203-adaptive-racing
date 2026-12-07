# Current Vehicle Hardware & Sensor Specification

This document records the active hardware configuration used on branch
`feat/b-downward-line-tracing` (confirmed 2026-12-07). It supersedes the older
12/02 `main` defaults (`±90°` side sonars) and the 12/04 low-mount front-facing
camera (`2.5 cm` height, `11.8°` downward pitch).

Coordinate convention:
- Origin: rear-axle centre
- `+x`: forward
- `+y`: left
- `+yaw`: counter-clockwise (left positive)

---

## 1. Camera (1 unit — Downward-Facing, Line Tracing & Traffic Light Only)

| Parameter | Value | Notes / Source |
|---|---|---|
| Purpose | Line tracing + traffic-light stop/alignment only | Camera-only in `racing/course/line_tracing.py`; not used for racing |
| Mounting orientation | Vertical downward (`pitch ≈ 90°` down) | Looks straight down at the floor (not forward-facing) |
| Image rotation | `180°` (`rotate-180` default) | Camera is mounted upside-down; rotated in software |
| Lens height (`CAMERA_HEIGHT_MM`) | `59.0 mm` (`0.059 m`) | Vertical distance from floor to lens centre |
| Lens longitudinal position (`x`) | `0.243 m` (`243 mm`) from rear axle | `--lens-to-rear-axle-mm 243`; `24.0 mm` ahead of body front (`LENS_AHEAD_OF_BODY_MM`), `12.5 cm` ahead of body centre (`LENS_TO_BODY_CENTER_CM`) |
| Lateral calibration (`CAM_X_OFFSET`) | `-0.10` (normalized half-width) | ≈ `-3.0 mm` calibration offset across `~59.5 mm` ground width |
| Field of view (Pi Cam Rev 1.3 spec) | `HFOV = 53.5°`, `VFOV = 41.4°` | Ground footprint at `59 mm` height: `~59.5 × 44.6 mm` |
| Resolution | Capture `640×480`, processing `160×120` | `PROC_W = 160`, `PROC_H = 120` |
| Frame rate / loop timing | `30 fps` locked (`FRAME_US = 33333`) | Measured loop `~30–32 ms` on Pi with `--save-every 0` |

---

## 2. Ultrasonic Sensors (3 units — Racing Stage)

Used by the angled-sonar racing branches; not used during downward-camera line
tracing or traffic-light alignment.

| Sensor | Yaw | Position `(x, y)` | BCM Pins `(trig, echo)` |
|---|---|---|---|
| Left | `+60°` (angled `30°` forward of side) | `(0.240 m, +0.065 m)` | `(5, 6)` |
| Front | `0°` (straight ahead, front protrusion) | `(0.261 m, 0.000 m)` | `(23, 24)` |
| Right | `-60°` (angled `30°` forward of side) | `(0.240 m, -0.065 m)` | `(17, 27)` |

Notes:
- Left/right ultrasonic pins reflect the 12/03 wiring swap (`left=(5, 6)`, `right=(17, 27)`).
- Nominal straight-corridor reference readings (from `AngledCalibration`, 2026-12-06): left `0.1655 m`, right `0.1726 m`.

---

## 3. Vehicle Geometry, Actuators & Line-Stage Settings

- **Chassis**:
  - Wheelbase: `180 mm` (`0.18 m`)
  - Body dimensions: `250 mm` long × `150 mm` wide
  - Rear axle to body front: `219 mm` (`0.219 m`, derived from `243 mm` lens-to-rear-axle minus `24 mm` lens-ahead-of-body)
- **Actuator GPIO (BCM)**:
  - Motor direction: `16`
  - Motor PWM: `12` (`1000 Hz`, hardware duty `0–100%`)
  - Steering servo: `13` (`50 Hz`, duty `3–12%`)
- **Steering calibration**:
  - `SERVO_CENTER = 94°`, `STEER_RANGE = 45°`, `STEER_LIMIT = (45°, 135°)`, `STEER_DIR = +1`
  - Measured rear-axle turning radius at `steer = ±0.8`, `30%` duty (2026-12-03):
    - Left (`servo 58°`): `R = 0.5475 m` (diameter `1095 mm`)
    - Right (`servo 130°`): `R = 0.4650 m` (diameter `930 mm`)
- **Line tracing & traffic light speeds (`racing/course/line_tracing.py`)**:
  - Straight: `SPEED_STRAIGHT = 28%`
  - Curve: `SPEED_CURVE = 25%`
  - Alignment forward / reverse: `ALIGN_FORWARD_PWM = 27%`, `ALIGN_REVERSE_PWM = 28%`
  - Green-light straight sprint (`GO`): `SPEED_GO = 100%` for `GO_DRIVE_S = 0.5 s` (`steer = 0.0`, `angle = 94.0°`)

---

## 4. Standard Raspberry Pi Run Command (Line Tracing + Traffic Light)

```bash
python3 -m racing.course.line_tracing --center --curve-follow --recover-line \
  --lens-to-rear-axle-mm 243 --save-every 0
```
