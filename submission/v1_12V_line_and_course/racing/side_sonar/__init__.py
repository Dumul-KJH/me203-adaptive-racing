# ==================================================================================================
# ME203 adaptive racing - code submission
# Version : v1 - 12 V supply: line tracing + traffic light, then side-sonar racing (commit d9a8222, 2026-12-07)
# File    : racing/side_sonar/__init__.py
# Role    : Package marker. track.py / sim.py (offline simulator) named below are not
#           part of this submission. Field results are summarized in README.md.
# Note    : only comments were added for the submission; the executable code is unchanged
#           from the demonstrated commit (verified: identical Python AST).
# ==================================================================================================
"""Side-sonar-only racing (two ultrasonic sensors at +/-60 deg, no front sensor, no camera).

Modules:
    config      vehicle, sensor, servo, course and tuning parameters
    steering    curvature <-> Car.steer mapping around SERVO_CENTER 85 deg
    controller  hardware-free controller (straight tracking, corner state machine, safety stops)
    track       nominal course geometry for offline simulation
    sim         offline closed-loop simulation (ray-cast sonar, kinematic bicycle)
    run         Raspberry Pi runner (dry by default)

Nothing here has been validated on the real car. Simulation results are not field results.
"""
