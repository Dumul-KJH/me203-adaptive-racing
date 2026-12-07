"""Offline episodic policy search for the Sprint PID simulator."""
import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import random
import re
from types import SimpleNamespace

from racing.fusion.sprint_wall_sim import simulate
from racing.fusion.sprint_wall_ui import ENVIRONMENT


@dataclass(frozen=True)
class Scenario:
    seed: int
    offset_cm: float = 0.
    yaw_deg: float = 0.


TRAIN = (Scenario(0), Scenario(2, 2., -3.))
VALIDATE = (Scenario(1), Scenario(2), Scenario(1, -2., 3.), Scenario(4, 1., -2.))
# Candidate actions set a fixed controller profile for one episode.
BOUNDS = {
    "LAUNCH_S": (.18, .56),
    "NORMAL_PWM": (.35, .90),
    "NEAR_WALL_PWM": (.28, .52),
    "CORNER_PWM": (.30, .75),
    "STRAIGHT_PWM": (.62, 1.),
    "S_PWM": (.28, .60),
    "STRAIGHT_FRONT_MIN_M": (.68, 1.15),
    "CORNER_FRONT_M": (.68, 1.35),
    "CORNER_OPEN_GAP_M": (.04, .12),
    "CORNER_EXIT_FRONT_M": (.27, .64),
    "CORNER_HOLD_S": (.16, .58),
    "C4_STEER_FRACTION": (.78, 1.),
    "C5_STEER_FRACTION": (.80, 1.),
    "S_FRONT_M": (.48, 1.),
    "WALL_KP": (2.3, 5.8),
}


def baseline():
    html = Path(__file__).with_suffix(".html").with_name("sprint_wall_ui.html").read_text(encoding="utf-8")
    return json.loads(re.search(r"const coursePreset = (\{[^\n]+\});", html).group(1))


def episode(profile, scenario):
    args = SimpleNamespace(**{**ENVIRONMENT, **vars(scenario), "seconds": 120.})
    positions = []
    def trace(t, x, y, *_):
        if not positions or t - positions[-1][0] >= .04:
            positions.append((t, x, y))
    result, _, _, track = simulate(args, profile, trace)
    idx = progress = 0
    for _, x, y in positions:
        nxt = track.nearest(x, y, idx, 45)
        delta = nxt - idx
        if delta > track.n / 2:
            delta -= track.n
        elif delta < -track.n / 2:
            delta += track.n
        progress += delta
        idx = nxt
    fraction = min(1., max(0., progress / (3 * track.n)))
    if result.finished:
        reward = 200. - result.total_time_s
        if result.total_time_s < 40.:
            reward += 40.
    else:
        reward = 80. * fraction - 65. * result.collisions - 10.
    return {
        "reward": round(reward, 4), "finished": result.finished,
        "time_s": round(result.total_time_s, 2), "laps": result.laps_completed,
        "collisions": result.collisions, "progress_m": round(progress * track.step_m, 2),
        "min_clearance_m": round(result.min_clearance_m, 4), "reason": result.stop_reason,
    }


def decode(base, action):
    p = {**base, **{key: lo + a * (hi - lo)
                   for (key, (lo, hi)), a in zip(BOUNDS.items(), action)}}
    p["NORMAL_PWM"] = min(p["NORMAL_PWM"], p["STRAIGHT_PWM"])
    for key in ("NEAR_WALL_PWM", "CORNER_PWM", "S_PWM"):
        p[key] = min(p[key], p["NORMAL_PWM"])
    return p


def learn(base, iterations, batch, seed):
    rng = random.Random(seed)
    mean = [max(0., min(1., (base.get(k, .30) - lo) / (hi - lo)))
            for k, (lo, hi) in BOUNDS.items()]
    ranked = []
    # Rank-weighted update of a Gaussian policy from the episode rewards
    # (cross-entropy policy search, no gradients through the simulator).
    for step in range(iterations):
        population = []
        sigma = max(.065, .23 * .82 ** step)
        scenario = TRAIN[step % len(TRAIN)]
        for i in range(batch):
            action = mean[:] if i == 0 else [max(0., min(1., rng.gauss(m, sigma))) for m in mean]
            p = decode(base, action)
            row = episode(p, scenario)
            population.append((row["reward"], action))
            ranked.append((row, p, scenario))
        elite = sorted(population, reverse=True)[:max(2, batch // 3)]
        for j in range(len(mean)):
            mean[j] = .35 * mean[j] + .65 * sum(action[j] for _, action in elite) / len(elite)
        top = max(ranked, key=lambda item: item[0]["reward"])[0]
        print(f"epoch {step + 1}/{iterations}: {top}", flush=True)
    return ranked


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--iterations", type=int, default=5)
    parser.add_argument("--batch", type=int, default=10)
    parser.add_argument("--seed", type=int, default=19)
    parser.add_argument("--output", type=Path, default=Path("sprint_policy_search.json"))
    args = parser.parse_args()
    if args.iterations < 1 or args.batch < 3:
        parser.error("require positive iterations and batch >= 3")
    base = baseline()
    baseline_results = [episode(base, scenario) for scenario in (*TRAIN, *VALIDATE)]
    print("baseline", baseline_results, flush=True)
    ranked = learn(base, args.iterations, args.batch, args.seed)
    chosen = []
    seen = set()
    for row, p, scenario in sorted(ranked, key=lambda item: item[0]["reward"], reverse=True):
        key = tuple(p.values())
        if key in seen:
            continue
        seen.add(key)
        train = [episode(p, case) for case in TRAIN]
        chosen.append({"params": p, "search_episode": row, "train": train,
                       "search_scenario": vars(scenario)})
        if len(chosen) >= 8:
            break
    chosen.sort(key=lambda item: (sum(r["finished"] for r in item["train"]),
                                  sum(r["reward"] for r in item["train"])), reverse=True)
    for item in chosen[:3]:
        item["validation"] = [episode(item["params"], case) for case in VALIDATE]
    summary = {"target_seconds": 40., "training_episodes": len(ranked),
               "baseline": baseline_results, "candidates": chosen,
               "train_scenarios": [vars(s) for s in TRAIN], "validation_scenarios": [vars(s) for s in VALIDATE]}
    args.output.write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print("selected", chosen[0]["train"], chosen[0]["validation"], flush=True)


if __name__ == "__main__":
    main()
