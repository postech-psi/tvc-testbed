"""Apply the TVC contact guard to an existing PX4 v1.17.0 source checkout."""
import argparse
from pathlib import Path
import subprocess


BASE_COMMIT = 'd6f12ad1c4f70ad3230afd7d86e971421e02fef4'
PATCH = Path(__file__).resolve().parents[2] / 'config/px4/patches/tvc-contact-v1.17.0.patch'


def apply_patch(checkout):
    revision = subprocess.check_output(
        ['git', '-C', str(checkout), 'rev-parse', 'HEAD'], text=True).strip()
    if revision != BASE_COMMIT:
        raise ValueError('PX4 checkout must be at v1.17.0 commit ' + BASE_COMMIT)
    command = ['git', '-C', str(checkout), 'apply']
    already_applied = subprocess.run(
        command + ['--reverse', '--check', str(PATCH)], capture_output=True)
    if already_applied.returncode == 0:
        print('TVC contact patch is already applied')
        return
    subprocess.run(command + ['--check', str(PATCH)], check=True)
    subprocess.run(command + [str(PATCH)], check=True)
    print('Applied TVC contact patch to ' + str(checkout))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('checkout', type=Path)
    args = parser.parse_args()
    try:
        apply_patch(args.checkout.resolve())
    except (ValueError, subprocess.CalledProcessError) as error:
        parser.exit(1, str(error) + '\n')


if __name__ == '__main__':
    main()
