"""Run the supported firmware matrix, dependency audits and host regressions."""
from pathlib import Path
import argparse
import subprocess
import sys
import shutil

ROOT = Path(__file__).resolve().parents[1]
PRESETS = ['GIMBAL_TEXT', 'GIMBAL_VOFA', 'CHASSIS_TEXT', 'CHASSIS_VOFA',
           'CHASSIS_UI_REFEREE', 'CHASSIS_UI_DEMO']

def run(args):
    subprocess.run([str(x) for x in args], cwd=ROOT, check=True)

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build-root', type=Path, default=ROOT / 'build' / 'checks')
    parser.add_argument('--host-only', action='store_true')
    parser.add_argument('--cc', default='gcc')
    parser.add_argument('--jobs', default='8')
    args = parser.parse_args()
    args.build_root = args.build_root.resolve()
    if (ROOT / '.git').exists():
        run(['git', 'diff', '--check'])
        run(['git', 'diff', '--cached', '--check'])
    run([sys.executable, '-B', 'tools/check_dependencies.py', '--output',
         args.build_root.resolve() / 'source_dependencies.json'])
    shell = shutil.which('pwsh') or shutil.which('powershell')
    if not shell:
        parser.error('PowerShell is required by the existing host test suite')
    run([shell, '-NoProfile', '-File', 'tests/host/run_tests.ps1', '-Compiler', args.cc])
    if not args.host_only:
        for preset in PRESETS + ['EXAMPLES_TEXT']:
            directory = args.build_root.resolve() / preset
            command = ['cmake', '--preset', 'GIMBAL_TEXT' if preset == 'EXAMPLES_TEXT' else preset,
                       '-B', directory]
            if preset == 'EXAMPLES_TEXT':
                command += ['-DAPP_RTOS_ENABLE_EXAMPLES=ON']
            run(command)
            run(['cmake', '--build', directory, '-j', args.jobs])
            run([sys.executable, 'tools/check_dependencies.py', '--compile-commands',
                 directory / 'compile_commands.json', '--output', directory / 'dependency_audit.json'])
        run([sys.executable, 'tests/architecture/test_vehicle_builds.py',
             '--build-root', args.build_root, *PRESETS, 'EXAMPLES_TEXT'])
    print('PASS project checks')

if __name__ == '__main__':
    main()
