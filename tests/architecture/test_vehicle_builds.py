"""Validate selected sentry board algorithms and reject foreign vehicle source leakage."""
from pathlib import Path
import json
import re
import sys

root = Path(__file__).resolve().parents[2]
for preset in sys.argv[1:]:
    entries = json.loads((root / 'build' / preset / 'compile_commands.json').read_text())
    selected = set()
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
