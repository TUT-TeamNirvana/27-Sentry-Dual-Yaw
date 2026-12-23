#!/usr/bin/env python3
"""Check locked gitlinks and apply maintained tracker patch without resetting local edits."""
from pathlib import Path
import subprocess
ROOT = Path(__file__).resolve().parents[1]


def run(*args, cwd=ROOT, check=True):
    return subprocess.run(args, cwd=cwd, check=check, capture_output=True, text=True)


def main():
    for path in ('rm_auto_aim', 'rm_serial_driver', 'rm_gimbal_description',
                 'ros2_hik_camera', 'ros2_mindvision_camera'):
        relative = 'vendor/' + path
        expected = run('git', 'ls-files', '-s', relative).stdout.split()[1]
        actual = run('git', 'rev-parse', 'HEAD', cwd=ROOT / relative).stdout.strip()
        if expected != actual:
            raise RuntimeError(f'{relative}: expected {expected}, found {actual}')
    repo = ROOT / 'vendor/rm_auto_aim'
    patch = ROOT / 'patches/rm_auto_aim-managed-handoff.patch'
    if run('git', 'apply', '--reverse', '--check', str(patch), cwd=repo, check=False).returncode == 0:
        print('Tracker patch already applied')
    else:
        run('git', 'apply', '--check', str(patch), cwd=repo)
        run('git', 'apply', str(patch), cwd=repo)
        print('Tracker patch applied')


if __name__ == '__main__':
    main()
