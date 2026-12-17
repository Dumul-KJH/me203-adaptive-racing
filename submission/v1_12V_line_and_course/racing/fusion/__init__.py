# ==================================================================================================
# ME203 adaptive racing - code submission
# Version : v1 - 12 V supply: line tracing + traffic light, then side-sonar racing (commit d9a8222, 2026-12-07)
# File    : racing/fusion/__init__.py
# Role    : Package marker. Only params.py and sonar.py of this package are part of this
#           submission (the modules the side-sonar runner uses); the other modules named
#           in the docstring below belong to the team's camera + ultrasonic fusion approach (not used in these runs).
# Note    : only comments were added for the submission; the executable code is unchanged
#           from the demonstrated commit (verified: identical Python AST).
# ==================================================================================================
"""B team racing controller that fuses the camera and the ultrasonic sensors.

Modules:
    params      All measured and tunable values in one place.
    controller  FusionController.step(sensors, track, now_s) -> ControlCommand.
    sim         2D PC simulator for testing the controller without the car.
    camera_model, boundary, perception
                Racing camera: wall-floor boundary -> TrackState with shake compensation.
"""
