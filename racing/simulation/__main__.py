"""python -m racing.simulation --output logs/simulation --seeds 7 19 41"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from racing.control.config import ControllerConfig
from racing.simulation.config import load_suite
from racing.simulation.runner import simulate, MODES
from racing.simulation.report import make_report

A2_BASE = '5b8483bc4c7f88f55639c02576379051ae81f876'
ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser(description='Offline-only synthetic A2 racing experiments')
    parser.add_argument('--suite', type=Path, default=Path(__file__).with_name('synthetic_suite.json'))
    parser.add_argument('--controller-config', type=Path, default=ROOT / 'tests/fixtures/a2_simulation.json')
    parser.add_argument('--output', type=Path, default=Path('logs/simulation'))
    parser.add_argument('--seeds', type=int, nargs='+', default=[7, 19, 41])
    parser.add_argument('--scenarios', nargs='+')
    args = parser.parse_args()
    if args.output.exists() and any(args.output.iterdir()):
        parser.error('output directory must be new or empty (preserve previous evidence)')
    if len(set(args.seeds)) != len(args.seeds) or any(s < 0 for s in args.seeds):
        parser.error('seeds must be distinct nonnegative integers')
    suite = load_suite(args.suite)
    config = ControllerConfig.from_json(args.controller_config)
    names = {s['name'] for s in suite['scenarios']}
    if args.scenarios and not set(args.scenarios) <= names:
        parser.error('unknown scenario')
    results = []
    for scenario in suite['scenarios']:
        if args.scenarios and scenario['name'] not in args.scenarios:
            continue
        for seed in args.seeds:
            for mode in MODES:
                r = simulate(suite, scenario, config, mode, seed)
                results.append(r)
                print(json.dumps(r['summary'], ensure_ascii=False), flush=True)
    def git(*cmd):
        try:
            return subprocess.check_output(['git', '-C', str(ROOT), *cmd], text=True, stderr=subprocess.DEVNULL).strip()
        except (OSError, subprocess.CalledProcessError):
            return 'unavailable'
    paths = list((ROOT / 'racing/control').glob('*.py')) + [ROOT / 'racing/interfaces.py']
    metadata = {'a2_base_commit': A2_BASE, 'source_commit': git('rev-parse', 'HEAD'),
                'working_tree_status': git('status', '--porcelain'), 'python': sys.version,
                'seeds': args.seeds, 'provenance': suite['provenance'],
                'suite_sha256': hashlib.sha256(args.suite.read_bytes()).hexdigest(),
                'controller_config_sha256': hashlib.sha256(args.controller_config.read_bytes()).hexdigest(),
                'a2_source_sha256': {p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}}
    make_report(args.output, results, metadata)
    print('Report:', args.output.resolve() / 'index.html')


if __name__ == '__main__':
    main()
