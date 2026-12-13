"""Select exactly one mapping input; preserve credentials, map storage and calibration."""
import argparse
import copy
from pathlib import Path

from configure_mapping import ROOT, load, stopped_configuration, write_configuration
from mediassist.gamepad import MAX_HOLD_SEC, configuration


def configure(config, source, device_id=None, linear_sign=None, angular_sign=None, us100=None,
              forward=None, reverse=None, angular=None, max_run_sec=None):
    if source not in ('mqtt', 'gamepad', 'auto'):
        raise ValueError('source must be mqtt, gamepad or auto')
    config = Path(config).resolve(strict=True)
    with stopped_configuration(config):
        cfg, hardware = load(config)
        previous = copy.deepcopy(cfg)
        cfg['mapping']['control_source'] = source
        pad = configuration(cfg['mapping'])
        for key, value in (('device_id', device_id), ('linear_sign', linear_sign), ('angular_sign', angular_sign)):
            if value is not None:
                pad[key] = value
        for key,value in (('forward_mps',forward),('reverse_mps',reverse),('angular_rps',angular)):
            if value is not None:pad[key]=value
        if max_run_sec is not None:
            pad['max_run_sec'] = max_run_sec
        configuration(cfg['mapping'])
        if (forward is not None and pad['forward_mps']>hardware['max_speed_mps'] or angular is not None and pad['angular_rps']>hardware['motion']['max_angular_speed_rps']):
            raise ValueError('Gamepad speed exceeds the existing hardware profile; no files changed')
        options = None
        if us100 is not None:
            if us100 not in ('required', 'optional'):
                raise ValueError('us100 must be required or optional')
            if hardware['motion'].get('us100_required', True) != (us100 == 'required'):
                options = {'max_speed_mps': hardware['max_speed_mps'],
                           'motion': {'us100_required': us100 == 'required'}}
        if cfg != previous or options:
            cfg = write_configuration(config, cfg, hardware, motion_options=options)
        print('MAPPING_CONTROL_SOURCE:', source.upper())
        print('GAMEPAD:', pad)
        print('US100:', us100 or ('required' if hardware['motion'].get('us100_required', True) else 'optional'))
        return cfg


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=ROOT / 'pi/config/mqtt.worker.json')
    parser.add_argument('--source', required=True, choices=('gamepad', 'mqtt', 'auto'))
    parser.add_argument('--max-run-sec', type=float, help=f'Per-hold limit, up to {MAX_HOLD_SEC:g} seconds')
    parser.add_argument('--device-id', type=int)
    parser.add_argument('--linear-sign', type=int, choices=(-1, 1))
    parser.add_argument('--angular-sign', type=int, choices=(-1, 1))
    parser.add_argument('--us100', choices=('required', 'optional'))
    parser.add_argument('--forward',type=float,help='Forward m/s, .02..15')
    parser.add_argument('--reverse',type=float,help='Reverse m/s, .02..10')
    parser.add_argument('--angular',type=float,help='Yaw rad/s, .10..50')
    args = parser.parse_args()
    configure(args.config, args.source, args.device_id, args.linear_sign, args.angular_sign,
              args.us100, args.forward, args.reverse, args.angular, args.max_run_sec)


if __name__ == '__main__':
    main()
