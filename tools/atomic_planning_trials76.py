"""Rotate independent Release processes. Give each group a fresh output directory."""
import argparse
import os
from pathlib import Path
import subprocess

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--root', required=True, type=Path)
parser.add_argument('group', choices=['main', 'phase', 'long', 'guard', 'control', 'observer', 'normal', 'late', 'supply', 'responses', 'sweep', 'starvation', 'confirmation'])
args = parser.parse_args()
root = args.root.resolve()
out = root / args.group
out.mkdir()
cases = [('base', 'shared'), ('base', 'worker'), ('trial', 'worker'), ('trial', 'shared')]


def run(variants, count, name='linear', rate=50, period=10, action='none', target='complete'):
    for i in range(count):
        for binary, mode in variants:
            label = 'late' + binary if args.group == 'late' else 'repeat' if args.group == 'observer' and binary == 'trace' else binary
            case = f'{label}{period}-{name}-{mode}-{rate}-{target}-{action}-{i}'
            environment = dict(os.environ, PERIOD_MS=str(period))
            environment.pop('BYPASS', None)
            if binary == 'bypass':
                environment['BYPASS'] = '1'
            with (out / case).open('x') as stream:
                subprocess.run([root / ('guarded' if binary == 'bypass' else binary), name + '.nc', mode, str(rate), action, target],
                               cwd=root / 'runs', env=environment,
                               stdout=stream, stderr=subprocess.STDOUT, timeout=18, check=True)
            print(case, (out / case).read_text().splitlines()[-1], flush=True)
        variants = variants[1:] + variants[:1]


if args.group == 'confirmation':
    run([('proof', 'worker'), ('input', 'worker'), ('trace', 'worker')], 24)
elif args.group == 'starvation':
    for action in ('hold', 'stop'):
        run([('base', 'peer'), ('base', 'peerworker')], 2, rate=1, action=action, target='supply')
elif args.group == 'sweep':
    for rate in (2, 3, 4, 5, 6, 8, 10):
        run([('base', 'worker')], 2, rate=rate)
elif args.group == 'supply':
    arms = [('trace', 'shared'), ('trace', 'worker'), ('input', 'worker'), ('proof', 'worker')]
    for rate in (3, 50):
        run(arms, 24, rate=rate)
        run([('light', 'worker'), ('repeat', 'worker'), ('light', 'shared'), ('repeat', 'shared')], 8, rate=rate)
        run([('base', 'legacy')], 4, rate=rate)
    run(arms + [('base', 'legacy')], 4, rate=1)
    path = root / 'runs' / 'long.nc'
    path.write_text('G20 G64 P0.00001\nF180\n' + ''.join(f'G1 X{i/10000:.5f}\n' for i in range(1, 8401)) + 'M30\n')
    run(arms + [('base', 'legacy')], 4, 'long')
elif args.group == 'responses':
    arms = [('trace', 'shared'), ('trace', 'worker'), ('input', 'worker'), ('proof', 'worker')]
    for name, rate, target in [('linear', 1, t) for t in ('moving', 'busy', 'outside', 'obsolete', 'recovery')] + [
            ('linear', 50, 'recovery'), ('linear', 50, 'supply'), ('gentle', 1, 'ended'), ('gentle', 1, 'late'),
            ('adaptive', 50, 'initial'), ('3600', 50, 'relief'), ('100k', 50, 'busy'), ('100k', 50, 'outside')]:
        for action in ('hold', 'stop'):
            run(arms, 2, name, rate, action=action, target=target)
elif args.group == 'normal':
    run([('guarded', 'shared'), ('guarded', 'worker')], 2, rate=1)
elif args.group in ('observer', 'late'):
    run([('light', 'shared'), ('trace', 'worker'), ('light', 'worker'), ('trace', 'shared')], 8 if args.group == 'observer' else 16)
elif args.group == 'guard':
    run([('guarded', 'shared'), ('bypass', 'shared'), ('guarded', 'worker')], 12)
    run([('base', 'legacy')], 4)
elif args.group == 'phase':
    for period in (10, 5, 2):
        run([('trace', 'shared'), ('trace', 'worker')], 8, period=period)
    run([('trace', 'shared'), ('trace', 'worker')], 2, rate=1)
elif args.group == 'main':
    run(cases, 24)
    run(cases + [('base', 'legacy')], 4, rate=1)
elif args.group == 'long':
    path = root / 'runs' / 'long.nc'
    path.write_text('G20 G64 P0.00001\nF180\n' + ''.join(f'G1 X{i/10000:.5f}\n' for i in range(1, 8401)) + 'M30\n')
    run(cases + [('base', 'legacy')], 4, 'long')
else:
    for target, rate in [('moving', 1), ('obsolete', 1), ('recovery', 1), ('recovery', 50), ('supply', 50)]:
        for action in ('hold', 'stop'):
            run([('trace', 'worker'), ('detail', 'worker')], 2, rate=rate, action=action, target=target)
    run([('detail', 'worker'), ('detail', 'shared')], 8)
