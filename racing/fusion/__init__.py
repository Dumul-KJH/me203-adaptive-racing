"""B team racing controller that fuses the camera and the ultrasonic sensors.

Modules:
    params      All measured and tunable values in one place.
    controller  FusionController.step(sensors, track, now_s) -> ControlCommand.
    sim         2D PC simulator for testing the controller without the car.
"""
