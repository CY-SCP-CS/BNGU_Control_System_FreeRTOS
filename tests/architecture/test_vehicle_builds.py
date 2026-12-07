"""Validate selected sentry board algorithms and reject foreign vehicle source leakage."""
from pathlib import Path
import json
import re
import sys
import argparse

root = Path(__file__).resolve().parents[2]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--build-root', type=Path, default=root / 'build')
parser.add_argument('presets', nargs='+')
args = parser.parse_args()
for preset in args.presets:
    entries = json.loads((args.build_root / preset / 'compile_commands.json').read_text())
    selected = set()
    mappings = [entry for entry in entries
                if Path(entry['file']).name == 'app_sentry_can.c']
    assert len(mappings) == 1, (preset, 'selected CAN mapping', len(mappings))
    for entry in entries:
        source = Path(entry['file']).as_posix()
        if '/Vehicles/' in source:
            assert source.split('/Vehicles/', 1)[1].startswith('Sentry/'), source
        match = re.search(r'app_(gimbal|chassis|shoot)_algorithm', entry['command'])
        if match:
            selected.add(match.group(1))
    expected = {'chassis'} if preset.startswith('CHASSIS') else {'gimbal', 'shoot'}
    assert selected == expected, (preset, selected)
    print('PASS selected board algorithms:', preset, sorted(selected))
