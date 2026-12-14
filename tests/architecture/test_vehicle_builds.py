"""Validate the vehicle manifest and selected board algorithms and reject foreign vehicle source leakage."""
from pathlib import Path
import json
import re
import argparse
from test_keil import check_manifest

root = Path(__file__).resolve().parents[2]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--build-root', type=Path, default=root / 'build')
parser.add_argument('presets', nargs='+')
args = parser.parse_args()
for preset in args.presets:
    directory = args.build_root / preset
    manifest = json.loads((directory / 'self_core_manifest.json').read_text(encoding='utf-8'))
    entries = json.loads((directory / 'compile_commands.json').read_text(encoding='utf-8'))
    board = 'CHASSIS' if preset.startswith('CHASSIS') else 'GIMBAL'
    log = 'VOFA' if preset.endswith('_VOFA') else 'TEXT'
    ui = preset.split('_UI_', 1)[1] if '_UI_' in preset else 'OFF'
    assert (manifest['board'], manifest['log_mode'], manifest['ui']) == (board, log, ui), preset
    vehicle = manifest['robot']
    assert vehicle == 'SENTRY', (preset, vehicle)
    if preset in ('CHASSIS_TEXT', 'GIMBAL_TEXT'):
        check_manifest(directory)
    selected = set()
    mappings = [entry for entry in entries
                if Path(entry['file']).name == f'app_{vehicle.lower()}_can.c']
    assert len(mappings) == 1, (preset, 'selected CAN mapping', len(mappings))
    for entry in entries:
        source = Path(entry['file']).as_posix()
        if '/Vehicles/' in source:
            assert source.split('/Vehicles/', 1)[1].split('/')[0].upper() == vehicle, source
        match = re.search(r'app_(gimbal|chassis|shoot)_algorithm', entry['command'])
        if match:
            selected.add(match.group(1))
    expected = {'chassis'} if preset.startswith('CHASSIS') else {'gimbal', 'shoot'}
    assert selected == expected, (preset, selected)
    print('PASS selected board algorithms:', preset, sorted(selected))
