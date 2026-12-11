"""Validated, passive device settings. Loading/saving never starts a device."""
import copy
import json
import math
from pathlib import Path

OUTPUT_DEVICES = (4, 5, 6, 7, 8, 9)
DEFAULT_OUTPUTS = (1, 3, 5, 2, 4, 6)


def defaults():
    profiles = {}
    for device in range(1, 20):
        value = (10000 if device <= 3 else 1 if device <= 9 else 10 if device == 10 else
                 1500 if device <= 12 else 25 if device == 13 else 400 if device == 14 else
                 80 if device == 15 else 148 if device == 16 else 50 if device <= 18 else 200)
        step = (10000 if device <= 3 else 1 if device <= 9 else 10 if device <= 12 else
                5 if device == 13 else 80 if device == 14 else 2 if device <= 16 else 50 if device <= 18 else 200)
        profiles[device] = {'value': value, 'step': step, 'duration': 2.0 if device <= 3 or device >= 17 else 5.0 if device in (13,14) else 0.0,
                            'invert': False, 'open': None, 'close': None}
    for device, output in zip(OUTPUT_DEVICES, DEFAULT_OUTPUTS):
        profiles[device]['output'] = output
    profiles[20] = {'value': None, 'step': 2, 'duration': 2.0,
                    'invert': False, 'open': None, 'close': None}
    return profiles


def bounds(device):
    if device == 20:
        return (0, 300)
    if device == 12:
        return (1, 2500)
    return (-200000,200000) if device <= 3 else (1,1) if device <= 9 else (1,100) if device == 10 else (500,2500) if device <= 12 else (-40000,40000) if device <= 14 else (0,300) if device <= 16 else (-200,200) if device <= 18 else (-500,500)


def validate(profiles):
    for device, config in profiles.items():
        low, high = bounds(device)
        unset_angle = device == 20 and config['value'] is None
        if not unset_angle and (type(config['value']) is not int or not low <= config['value'] <= high):
            raise ValueError(f'устройство {device}: значение должно быть {low}..{high}')
        if device in (1,2,3,13,14,17,18,19) and config['value'] == 0:
            raise ValueError('для остановки используйте STOP, значение движения не должно быть 0')
        if type(config['step']) is not int or not 1 <= config['step'] <= max(abs(low),abs(high)):
            raise ValueError('некорректный шаг/скорость W/S')
        duration = config['duration']
        if type(duration) not in (int,float) or not math.isfinite(duration) or not (duration == 0 or 0.1 <= duration <= 60):
            raise ValueError('длительность: 0 (до STOP) или 0.1..60 секунд')
        if type(config['invert']) is not bool:
            raise ValueError('некорректная инверсия')
        for name in ('open','close'):
            value = config[name]
            if value is not None and (device not in (11,12,15,16,20) or type(value) is not int or not low <= value <= high):
                raise ValueError('некорректная сохранённая позиция')
    outputs = [profiles[d]['output'] for d in OUTPUT_DEVICES]
    if any(type(v) is not int or not 1 <= v <= 20 for v in outputs) or len(set(outputs)) != 6:
        raise ValueError('насосам и клапанам нужны шесть разных Power Output 1..20')


def load(path):
    profiles = defaults()
    if not path.exists():
        return profiles
    try:
        document = json.loads(path.read_text())
        schema = document.get('schema')
        if schema not in (1, 2) or not isinstance(document.get('devices'),dict):
            raise ValueError('неверная версия настроек')
        for key, values in document['devices'].items():
            device = int(key)
            if device not in profiles or not isinstance(values,dict) or set(values) - set(profiles[device]):
                raise ValueError('неизвестное устройство или параметр')
            profiles[device].update(values)
        if schema == 1:
            # Keep each calibrated pulse and direction with its physical PWM output.
            profiles[11], profiles[12] = profiles[12], profiles[11]
        validate(profiles)
    except (ValueError,TypeError,KeyError,AttributeError) as error:
        raise RuntimeError(f'Некорректный файл настроек {path}: {error}') from error
    return profiles


def save(path, profiles):
    validate(profiles)
    path.parent.mkdir(parents=True,exist_ok=True)
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(json.dumps({'schema':2,'devices':profiles},ensure_ascii=False,indent=2)+'\n')
    temporary.replace(path)


def updated(profiles, device, field, value):
    result = copy.deepcopy(profiles)
    result[device][field] = value
    validate(result)
    return result
