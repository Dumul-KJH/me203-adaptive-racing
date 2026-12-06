"""Load explicit synthetic environment settings; never enables hardware."""
from copy import deepcopy
import json
from math import isfinite, pi
from pathlib import Path


def merge(base, overrides):
    result = deepcopy(base)
    for key, value in overrides.items():
        if isinstance(value, dict) and isinstance(result.get(key), dict):
            result[key] = merge(result[key], value)
        else:
            result[key] = deepcopy(value)
    return result


def positive(config, keys, allow_zero=False):
    for key in keys:
        value = config[key]
        if type(value) not in (int, float) or not isfinite(value) or (value < 0 if allow_zero else value <= 0):
            raise ValueError('invalid numeric setting: ' + key)


def validate(env):
    positive(env, ('dt_s', 'duration_s', 'finish_margin_m', 'stopped_speed_mps'))
    positive(env, ('start_s_m',), allow_zero=True)
    ticks = env['duration_s'] / env['dt_s']
    if abs(ticks - round(ticks)) > 1e-8:
        raise ValueError('duration must be an integer multiple of dt')
    plant = env['vehicle']
    positive(plant, ('wheelbase_m', 'width_m', 'length_m', 'front_extent_m', 'max_steering_rad',
                     'speed_per_pwm_mps', 'max_speed_mps', 'acceleration_mps2', 'deceleration_mps2',
                     'max_substep_m', 'max_substep_yaw_rad'))
    positive(plant, ('pwm_deadzone',), allow_zero=True)
    if not plant['wheelbase_m'] <= plant['front_extent_m'] <= plant['length_m'] or plant['pwm_deadzone'] >= 1:
        raise ValueError('inconsistent plant geometry/deadzone')
    if plant['max_steering_rad'] >= pi / 2:
        raise ValueError('invalid steering limit')
    for value in (env['initial_lateral_m'], env['initial_yaw_rad']):
        if type(value) not in (int, float) or not isfinite(value):
            raise ValueError('invalid initial pose')
    for name, sensor in env['sensors'].items():
        positive(sensor, ('period_s',))
        positive(sensor, ('delay_s', 'noise_std_m', 'drop_probability'), allow_zero=True)
        ratio = sensor['period_s'] / env['dt_s']
        if ratio < 1 or abs(ratio - round(ratio)) > 1e-8:
            raise ValueError('sensor period must be an integer multiple of dt')
        probability_keys = ['drop_probability']
        if name == 'camera':
            positive(sensor, ('range_m', 'sample_spacing_m', 'fov_rad'))
            probability_keys += ['invalid_probability']
            if sensor['fov_rad'] > 2 * pi:
                raise ValueError('invalid camera FOV')
        else:
            positive(sensor, ('max_range_m',))
            probability_keys += ['timeout_probability', 'missing_probability', 'min_incidence_cos']
            for key in ('x_m', 'y_m', 'yaw_rad'):
                if type(sensor[key]) not in (int, float) or not isfinite(sensor[key]):
                    raise ValueError('invalid sensor mount')
        for key in probability_keys:
            if not 0 <= sensor[key] <= 1 or not isfinite(sensor[key]):
                raise ValueError('invalid probability: ' + key)
        for key, windows in sensor.items():
            if key.endswith('_windows'):
                for start, end in windows:
                    if not (isfinite(start) and isfinite(end) and 0 <= start < end):
                        raise ValueError('invalid fault window')
    if set(env['sensors']) != {'left', 'front', 'right', 'camera'}:
        raise ValueError('exactly three ultrasonic sensors and one camera required')
    return env


def load_suite(path):
    data = json.loads(Path(path).read_text(encoding='utf-8'))
    if data['provenance'] not in ('synthetic', 'measured-offline'):
        raise ValueError('explicit provenance required; offline only')
    if not data['scenarios'] or len({s['name'] for s in data['scenarios']}) != len(data['scenarios']):
        raise ValueError('scenarios must have unique names')
    for scenario in data['scenarios']:
        if not scenario['name'].replace('_', '').isalnum():
            raise ValueError('scenario names must be safe path components')
        validate(merge(data['environment'], scenario.get('overrides', {})))
    return data
