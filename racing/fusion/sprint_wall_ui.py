"""Run the local sprint simulation dashboard in a browser."""
import argparse
from dataclasses import asdict
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
import math
from pathlib import Path
from types import SimpleNamespace

from racing.fusion.sprint_wall_pd import TUNING_HELP
from racing.fusion.sprint_wall_sim import DEFAULT_STEERING_DEG, simulate, tuning


ENVIRONMENT = {
    "width_cm": 45.0, "side_angle_deg": 60.0, "speed_mps": 1.45,
    "offset_cm": 0.0, "yaw_deg": 0.0, "noise_cm": .3,
    "max_steer_deg": DEFAULT_STEERING_DEG, "seed": 0, "laps": 3, "seconds": 30.0,
}


def numeric_values(values, defaults):
    if not isinstance(values, dict) or values.keys() - defaults.keys():
        raise ValueError("Unknown setting")
    result = {}
    for key, value in values.items():
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError(f"{key} must be a finite number")
        if type(defaults[key]) is int and int(value) != value:
            raise ValueError(f"{key} must be an integer")
        result[key] = type(defaults[key])(value)
    return result


class Dashboard(BaseHTTPRequestHandler):
    def send_body(self, status, mime, body):
        self.send_response(status)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def send_json(self, status, data):
        self.send_body(status, "application/json", json.dumps(data, allow_nan=False).encode())

    def do_GET(self):
        if self.path == "/":
            self.send_body(200, "text/html; charset=utf-8",
                           Path(__file__).with_suffix(".html").read_bytes())
        elif self.path == "/settings":
            self.send_json(200, {"tuning": tuning(), "environment": ENVIRONMENT, "help": TUNING_HELP})
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path != "/run":
            self.send_error(404)
            return
        try:
            length = int(self.headers.get("Content-Length", 0))
            if not 0 < length <= 16_384:
                raise ValueError("Invalid settings payload")
            data = json.loads(self.rfile.read(length))
            if not isinstance(data, dict):
                raise ValueError("Expected an object")
            edits = numeric_values(data.get("tuning", {}), tuning())
            environment = numeric_values(data.get("environment", {}), ENVIRONMENT)
            args = SimpleNamespace(**{**ENVIRONMENT, **environment})
            frames = []

            def capture(t, x, y, yaw, speed, pwm, steer, mode, requested):
                frames.append([round(v, 5) for v in (t, x, y, yaw, speed, pwm, steer)] + [mode, round(requested, 5)])

            result, _, plant, track = simulate(args, edits, capture)
            self.send_json(200, {
                "result": asdict(result), "frames": frames, "walls": track.walls,
                "car": [plant.length_m, plant.width_m, plant.rear_overhang_m],
                "max_steer_deg": math.degrees(plant.max_steering_rad),
            })
        except (ValueError, OverflowError) as exc:
            self.send_json(400, {"error": str(exc)})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    with HTTPServer(("127.0.0.1", args.port), Dashboard) as server:
        print(f"Open http://127.0.0.1:{server.server_port}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
