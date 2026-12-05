# C2 offline audit — no live authorization

Source recording: 20261206_010030_race1, commit 4aa36c3, supplied pure-pursuit-c2.tar.gz. 208 control rows, 216 camera events, 108 video frames, zero dropped rows and sync errors. No video/field logs committed.

Actual replay: first expected cue 2.809 s, observed-path entry 3.789 s, front unavailable 3.824–3.886 s, right guard 3.949 s. BEND 107, OPENING 68, STRAIGHT 33 control rows. 3.462–3.590 s path steer opposed the expected left turn. Previous guard could also replace a stronger already-away command with fixed 65% steering. None of this establishes physical pose.

## Geometry and oracle tracking

Use the existing measured_track hypothesis (45 cm width, R38 cm centreline). Full-left rear-axle radius 44.5 cm was measured at 30% PWM in recording metadata; do not treat it as verified at higher speed. Body -4 to +21 cm from axle, 15 cm wide; protrusion +21 to +27 cm, 5 cm wide. The lengths/track are partly estimates. Local geometry neglects adjacent corners. Search symmetric line bias, peak radius, linear curvature ramp; sampled disk cover, not continuous swept proof. 2646 candidates evaluated; 2375 with nominal sampled gap >=2 cm, 1508 across illustrative R36/38/40 cm and W42/45 cm. Best stress margin candidate zero bias, peak radius 48.5 cm, ramp length 18 cm, start x about -19.8 cm relative to incoming tangent. Nominal sampled gap 10.15 cm, stressed 7.81 cm. The curvature ramp is spatial, not timed. Not minimum lap-time optimized.

Oracle pose Pure Pursuit with 32.7 ms control, 80 ms illustrative servo lag and initial pose perturbations +/-2 cm and +/-0.05 rad: lookahead .30 m, zero-bias candidate at .35/.55/.8/1.1/1.45 m/s had worst stressed sampled gaps 7.0/7.2/7.4/7.4/6.7 cm. The .04 m outside-bias, R46 cm, ramp .09 m candidate had 2.9/2.8/2.7/2.3/1.3 cm. No sensor or supervisor model, lateral dynamics, measured lag, localization errors during tracking, or validated continuous clearance. These results are not permission to increase PWM.

## Independent frame registration diagnostic

Actual video decoded using matching archived camera_boundary and camera_model source, raw orientation corrected 180 deg. Independent multistart fit of nominal C2 wall pixel projection and side sonar, pitch bounded 11–12.6 deg; front held out. No time continuity, motion priors, ground truth, beam model or full map. Near-best fit x ranges are diagnostic multistart samples within 0.5 robust objective, not confidence intervals. At 2.824 s -0.653 to -0.360 m; 3.766 s -0.286 to -0.095 m; 3.954 s -0.261 to +0.144 m. At 3.954 s best predicts front .375 m vs recorded .849 m. This does not isolate sensor failure: echo association and incomplete map can cause disagreement. At 4.394 s fit cost rose and pose jumped implausibly. Longitudinal localization from straight walls alone is unobservable.

## Reproduce (PC, optional scientific dependencies)
python -m racing.simulation.c2_feasibility
python -m racing.simulation.c2_registration_audit /path/to/extracted/run

The original exploratory calculations were executed in an offline container. The committed CLI packaging has not been independently executed on the Pi. No changes to motor, controller, tuning defaults, supervisor, C4/C5, or previous stable straight. Next gate: temporal map matching with uncertainty, known C2 approach pose or landmark, robust asynchronous sensor association and synthetic known-truth tests; then shadow replay and motor-off field check before any live integration.
