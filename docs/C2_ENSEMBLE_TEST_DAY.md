# Test-day data use and C2 ensemble — HOLD for live deployment

No photos to memorize, training requirement, or changes to hardware/live control.
Normal Monday validation runs provide optional calibration evidence; preserve the
prior V2.1 backup, independent supervisor, and previously tested configurations.
Do not drive a diagnostic mode or increase PWM based on simulation alone.

## Offline C2 ensemble comparison (executed)

Reuses c2_randomized.py, C2Filter and reference. Select 32 weighted samples,
candidate wheel angles and three speed fractions; simulate a .32 s sampled body
envelope with assumed lag/acceleration; choose minimum tracking cost subject to
2 cm minimum predicted sample margin. The sample set may exclude the true pose,
and the map/plant assumptions may be wrong. The new ensemble mode preserves the
existing simplified simulated proximity guard. ensemble_diagnostic deliberately
omits that guard, ONLY for comparison; neither is field control.

    OPENBLAS_NUM_THREADS=1 python -m racing.simulation.c2_randomized --near-start --seeds 7 19 42 --speeds .35 .55 --modes ensemble ensemble_diagnostic

12 simulations completed locally on the near-start condition. Same three
environment seeds, not 12 independent test sites.

| mode | target speed m/s | completed | time limit | model margin violation |
| --- | --- | ---: | ---: | ---: |
| ensemble | .35 | 0 | 3 | 0 |
| ensemble | .55 | 1 | 1 | 1 |
| ensemble_diagnostic | .35 | 3 | 0 | 0 |
| ensemble_diagnostic | .55 | 2 | 0 | 1 |

Worst sampled true-model margins: ensemble -0.26 cm, diagnostic -0.06 cm
(seed 42, .55 m/s). In all 12 cases the selector issued ensemble_path whenever
called; its sampled margin check did not detect the actual model violation.
Thus do not infer safety from posterior support, and do not simply remove
the proximity guard. No full-track or new held-out-seed verification.
PC compute only; Pi timing and actual sensor/servo dynamics unverified.
Prior filter comparison on the same near-start cases: ungated 5/6, guarded
0/6. No diagnostic improvement in overall completion, guarded improvement
by one case but with one model-margin violation. HOLD.

## Optional Monday review

Use existing normal run recording. After a run has closed and operator notes
are saved:

    python3 -m racing.field.test_run_audit path/to/race1

Stdlib only. Review stream counts/drops/fsync, mode and stop counts,
applied PWM, command duration, control cadence, sensor validity and a
candidate straight width using distinct fresh left/right pairs where camera
sees parallel boundaries. Width estimate uses side mount offsets. It is
not a tape measurement or automatic tuning; an outlier can be real geometry,
yaw, bad echo or association error. Do not infer motor speed or stopping
distance from PWM. The audit's measured flags remain false.

Executed on the existing 20261206_010030_race1 archive: stream counts
208 control, 208 command, 209 ultrasonic; log_integrity_ok true; 12 distinct
straight width candidates, median .456977 m, p10 .446143, p90 .465683,
maximum .511318. Operator laps 0, collisions 0; moving command duration
4.365956 s, applied moving duty 25–50%, control median .032917 s.
No geometry, speed, or tuning file was automatically changed.

Use actual Monday runs as verification and optional bounded calibration:
track geometry observations may inform offline model variants; compare
camera extraction failures, sensor timing and wall clearances to older logs.
Speed/coast need independent distance/time and stop-distance evidence
(e.g. operator video with known scale); do not infer them from model pose.
Keep run A as calibration evidence and run B as independent verification
when time permits. If no second check is possible, retain last verified
configuration. Physical environment can change again on exam day; retain
uncertainty. No automatic online learning or unsupported safety approval.

Remaining blocker: robust local sensor-based steering without dependence on
correct absolute map registration; compare against backed-up controller in
closed-loop full-course tests before selecting SAFE/RACE/FAST. Current
changes are diagnostics only. Full unit suite and hardware tests not run.
