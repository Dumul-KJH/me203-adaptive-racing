# Current PWM-zero coast calibration — authoritative (2026-12-07 KST)

Operator clarification supersedes earlier messages, comments, logs and estimates.
Use metres in code and JSON. Do not confuse PWM duty with velocity or coast with total stopping distance.

| PWM duty | PWM-zero coast | Metres | Status |
|---|---:|---:|---|
| 30% | 0.37 mm | 0.00037 | operator-reported correction |
| 80% | unknown | 0.0037 | provisional planning allowance ONLY; not measured or a certified upper bound |
| 100% | 3.7 mm | 0.0037 | operator-reported clarification |

30%=37 mm and 30%=3.7 mm are superseded transcription errors. Earlier 80%=2 mm and 100%=2.5 mm must not be treated as current calibration. Measurement resolution and high-speed stopping bounds remain unverified. Speed estimates at 80/100% remain unverified.

## Runtime and provenance

- `racing/field/angled_pace.py`: `PacePlan` and `V23PacePlan` current coast defaults; `corrected_copy` normalizes known legacy 30% values to 0.00037 m in a run-local copy and records the original.
- `racing/field/v2_trial.py`: `resolve` applies that copy before `resolve_m1` and constructs the pace plan. `v3_pid_trial` uses the same resolve. Preflight reports `coast_calibration_m`.
- Original local measurement files, previous logs, and their hashes are preserved for evidence. A raw JSON value is historical input, not authoritative calibration. The repository `config/field_measurements.json` is an incomplete template, not the Pi measured file. Do not fill unknown readings as measured.
- Existing backup/release branches are intentionally unchanged; consult this file on the current development branch, not older branch text.

## Safety

Coast is only motion after PWM zero, not the full stopping distance. The front budget also includes the speed envelope, sensor and actuation delay, and clearance. Do not lower the emergency gate just because coast is small. Measure the actual speed/deceleration on a clear controlled course before increasing output.
