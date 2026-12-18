"""Join NRT service, executor and scheduler probes without adding concurrent durations."""
import argparse
from bisect import bisect_left
from collections import defaultdict, namedtuple
import csv
from pathlib import Path
import subprocess
import sys

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--root', type=Path, required=True)
parser.add_argument('--supply', action='store_true')
parser.add_argument('--confirmation', action='store_true')
args = parser.parse_args()
root = args.root
out = root / ('repeat-evidence' if args.confirmation else 'evidence')
if args.confirmation:
    args.supply = True
out.mkdir()
groups = ['base-controls', 'phase', 'control', 'main', 'long', 'trial-controls', 'guard', 'normal', 'observer', 'late']
if args.supply:
    from atomic_planning_report77 import supply
    slices = []
    groups = ['sweep', 'base-controls', 'supply', 'responses', 'stages', 'starvation']
    if args.confirmation:
        groups = ['confirmation']
with (out / 'trials.csv').open('x') as stream:
    subprocess.run([sys.executable, Path(__file__).with_name('atomic_planning_latency_report.py'),
                    *(root / group for group in groups)], check=True, stdout=stream)

Event = namedtuple('Event', 'time name a b c d e f g h')
summary, windows, batches = [], [], []


def write(name, rows):
    with (out / name).open('x') as stream:
        writer = csv.DictWriter(stream, list(dict.fromkeys(k for row in rows for k in row)), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def reduce(path):
    offset = len(windows)
    events = []
    for line in path.read_text().splitlines():
        if line.startswith('L '):
            _, time, name, *v = line.split()
            events.append(Event(int(time), name, *map(int, v[:5]), *map(float, v[5:])))
    events.sort(key=lambda e: e.time)
    run = next(e.time for e in events if e.name == 'publish' and e.c == 2)
    by = defaultdict(list)
    for event in events:
        if event.time >= run:
            by[event.name].append(event)

    def us(ns):
        return round(ns / 1000, 3)

    def stamp(event):
        return us(event.time - run) if event else ''

    def find(name, pred):
        return next((e for e in by[name] if pred(e)), None)

    def interval(start, stop):
        return us(stop.time - start.time) if start and stop else ''

    def pairs(start, stop):
        return zip(by[start], by[stop], strict=True)

    def duration(start, stop):
        return sum(b.time - a.time for a, b in pairs(start, stop))

    completed = '-complete-' in path.name
    accelerated = completed and '-50-' in path.name
    if completed:
        assert len(by['motion']) == len(by['commit']) == len(by['activate']), path
        assert by['drained'] and by['fenceSeen'], path
    row = dict(case=path.name, elapsedUs=stamp(by['visible'][0]), ticks=sum(x.b for x in by['batchEnd']),
               heldTicks=sum(x.d for x in by['held']), simulatedSeconds=round(sum(x.f for x in by['batchEnd']), 9),
               batches=len(by['batch']), missed=sum(x.e for x in by['wake']), guardAtWake=sum(x.d for x in by['wake']),
               budget=sum(x.b == 64 for x in by['serviced']), sleeps=len(by['sleep']), yields=len(by['yield']),
               reader=len(by['reader']), loads=len(by['load']), loadUs=us(duration('load', 'loaded')),
               wakeToBatchUs=us(duration('wake', 'batch')), batchUs=us(duration('batch', 'batchEnd')),
               verificationUs=us(duration('verifyCommit', 'submit')), measureUs=us(duration('measure', 'measured')),
               fenceUs=stamp(next(iter(by['fenceSeen']), None)), drainedUs=stamp(next(iter(by['drained']), None)))
    idle = find('publish', lambda x: x.c == 1)
    row['idleUs'] = stamp(idle)
    row['idleTickUs'] = stamp(find('tick', lambda x: idle and x.b == idle.b and x.c == 1))
    row['readerIdleUs'] = stamp(find('reader', lambda x: idle and x.b == idle.b and x.c == 1))
    eligible = [e.time for e in by['pass']]
    for kind in ('sleep', 'yield'):
        elapsed = 0
        for event in by[kind]:
            index = bisect_left(eligible, event.time)
            if index < len(eligible):
                elapsed += eligible[index] - event.time
        row[kind + 'ToPassUs'] = us(elapsed)
    service = 0
    start = None
    for event in events:
        if event.name == 'pass':
            start = event.time
        elif event.name == 'serviced' and start:
            service += event.time - start
            start = None
    row['serviceUs'] = us(service)
    handoffs = [(x, find('released', lambda r: (r.a, r.b) == (x.a, x.b))) for x in by['cross'] if x.b < x.c]
    row['midBatch'] = len(handoffs)
    row['lastTick'] = len(by['cross']) - len(handoffs)
    row['handoffUs'] = us(sum(r.time - x.time for x, r in handoffs if r))
    if completed:
        assert all(r for _, r in handoffs), path
    for wake, start, stop in zip(by['wake'], by['batch'], by['batchEnd'], strict=True):
        assert wake.a == start.a == stop.a
        held = find('held', lambda e: e.a == wake.a)
        batches.append(dict(case=path.name, batch=wake.a, ticks=stop.b, scheduled=wake.c,
                            held=held.d if held else '', programSeconds=stop.f, wakeUs=stamp(wake),
                            lateUs=us(wake.f * 1e9), missed=wake.e, guard=wake.d, rolling=int(wake.g),
                            startUs=stamp(start), endUs=stamp(stop),
                            crossings='|'.join(str(x.b) for x in by['cross'] if x.a == wake.a),
                            activated='|'.join(f'{x.d}@{x.b}' for x in by['activate'] if x.a == wake.a)))
    # Pair an actual empty read with the first successful producer return
    # and the following eligible host pass. The publication itself is earlier.
    if by['produced']:
        pushed = [e.time for e in by['produced']]
        passes = [e.time for e in by['pass']]
        sleeping = [e.time for e in by['sleep']]
        stalls = []
        for event in by['empty']:
            i = bisect_left(pushed, event.time)
            j = bisect_left(passes, event.time)
            k = bisect_left(sleeping, event.time)
            if i < len(pushed) and j < len(passes) and k < len(sleeping) and sleeping[k] < passes[j]:
                stalls.append(max(0, passes[j] - max(pushed[i], sleeping[k])))
        row.update(emptyReads=len(by['empty']), emptySleeps=len(stalls), readyGapUs=us(sum(stalls)))
    totals = defaultdict(int)
    prior = run
    # Shutdown or cancellation can arrive before planPreparedCandidate.
    # Retain that job even when no solver-entry timestamp exists.
    entries = list(pairs('solve', 'end'))
    if by['job']:
        tagged = []
        for i, job in enumerate(by['job']):
            limit = by['job'][i+1].time if i+1 < len(by['job']) else float('inf')
            match = [(a, b) for a, b in entries if job.time <= a.time < limit]
            assert len(match) <= 1, path
            tagged.append(match[0] if match else (None, None))
        assert sum(a is not None for a, b in tagged) == len(entries), path
        entries = tagged
    for i, (solve, end) in enumerate(entries, 1):
        job = by['job'][i-1] if by['job'] else None
        if not solve:
            windows.append(dict(case=path.name, epoch=job.a, ordinal=i, predecessor=job.d, postUs=stamp(job),
                                startJobUs=stamp(find('beginJob', lambda x: x.b == job.b)),
                                quietUs=stamp(find('quiet', lambda x: x.b == job.b)),
                                receiptUs=stamp(find('receive', lambda x: x.b == job.b)),
                                cancelUs=stamp(find('cancel', lambda x: x.b == job.b))))
            continue
        starts = by['job'] or by['solve']
        limit = starts[i].time if i < len(starts) else float('inf')

        def during(name):
            return find(name, lambda x: solve.time <= x.time < limit)

        commit = during('commit')
        w = commit.b if commit else None
        decision = find('decision', lambda x: x.d == w and x.f in (1, 2))
        rest = find('stationary', lambda x: x.d == w)
        admission = find('admit', lambda x: x.d == w)
        activation = find('activate', lambda x: x.d == w)
        motion = find('motion', lambda x: x.d == w)
        wake = find('wake', lambda x: activation and x.a == activation.a)
        quiet = during('quiet')
        receive = during('receive')
        item = dict(case=path.name, epoch=solve.a, ordinal=i, candidate=solve.b, scope=solve.c,
                    predecessor=solve.d, postUs=stamp(job), solveUs=stamp(solve), endUs=stamp(end),
                    quietUs=stamp(quiet), receiptUs=stamp(receive), collectUs=interval(quiet, receive),
                    classification=during('classified').b if during('classified') else '',
                    window=w, batch=activation.a if activation else '', tick=activation.b if activation else '',
                    wakeUs=stamp(wake), admitUs=stamp(admission), activateUs=stamp(activation),
                    motionUs=stamp(motion), decisionUs=stamp(decision), branch=decision.e if decision else '',
                    restUs=stamp(rest), restTick=rest.b if rest else '',
                    orderedRestUs=stamp(find('ordered', lambda x: x.b == w and x.c == 4)),
                    stationarySeenUs=stamp(find('windowSnapshot', lambda x: x.b == w and x.c == 4)),
                    authorizedUs=stamp(find('authorized', lambda x: x.d == w)),
                    stages=sum(e.b == w for e in by['stage']))
        for name in ('measure', 'measured', 'capacity', 'classified', 'reserve', 'renew', 'verifyCommit', 'submit', 'commit'):
            item[name + 'Us'] = stamp(during(name))
        item['motionBatch'] = motion.a if motion else ''
        item['motionTick'] = motion.b if motion else ''
        item['choice'] = int(decision.f) if decision else ''
        item['decisionBatch'] = decision.a if decision else ''
        item['decisionTick'] = decision.b if decision else ''
        if decision:
            choices = [x for x in by['decision'] if x.d == w]
            observed = [x for x in by['ordered'] if x.b == w and x.c == 2]
            position = choices.index(decision)
            item['observedChoiceUs'] = stamp(observed[position]) if position < len(observed) else ''
        item['restBatch'] = rest.a if rest else ''
        item['firstStageUs'] = stamp(during('stage'))
        item['nextTickUs'] = stamp(find('nextTick', lambda x: x.d == w))
        item['startJobUs'] = stamp(find('beginJob', lambda x: x.b == i))
        item['generation'] = during('reserve').e if during('reserve') else ''
        item['cancelUs'] = stamp(find('cancel', lambda x: x.b == i))
        item['remainingTicks'] = activation.c - activation.b if activation else ''
        windows.append(item)
        if accelerated and commit:
            assert prior <= solve.time <= end.time <= commit.time <= activation.time <= motion.time, path
            totals['beforeSolve'] += solve.time - prior
            totals['solver'] += end.time - solve.time
            totals['postSolve'] += commit.time - end.time
            totals['waitMotion'] += motion.time - commit.time
            totals['delayedWake'] += wake.time < commit.time
            totals['preSolveSleeps'] += sum(prior <= s.time < solve.time for s in by['sleep'])
            prior = motion.time
    if accelerated:
        totals['final'] = by['visible'][0].time - prior
        for key, value in totals.items():
            if key in ('delayedWake', 'preSolveSleeps'):
                row[key] = value
            else:
                row[key + 'Us'] = us(value)
    if args.supply:
        supply(path, by, row, windows[offset:], slices, stamp)
    summary.append(row)


detailed = ['phase', 'control', 'guard', 'normal', 'observer', 'late']
if args.supply:
    detailed = ['confirmation' if args.confirmation else 'supply']
for group in detailed:
    for path in sorted((root / group).iterdir()):
        if '-legacy-' in path.name or 'light' in path.name:
            continue
        reduce(path)
write('scheduler.csv', summary)
write('windows.csv', windows)
write('batches.csv', batches)

# Keep each paired difference. Negative elapsed values favor the first arm.
with (out / 'trials.csv').open() as stream:
    trials = list(csv.DictReader(stream))
lookup = {r['case']: r for r in trials}
assert len(lookup) == len(trials)
timing = {r['case']: r for r in summary}
differences = []


def compare(first, second, rate=50, name='linear'):
    tail = f'-{name}-{{}}-{rate}-complete-none-'

    def prefix(arm):
        variant, mode = arm.split('-')
        if mode == 'sync' and not any('-sync-' in key for key in lookup):
            mode = 'shared'  # Archived Phase 7 trial names.
        return variant + tail.format(mode)

    left, right = prefix(first), prefix(second)
    cases = [key for key in lookup if key.startswith(left)]
    assert cases and len(cases) == sum(key.startswith(right) for key in lookup)
    for key in sorted(cases, key=lambda v: int(v.split('-')[-1])):
        other = right + key[len(left):]
        a, b = lookup[key], lookup[other]
        diff = dict(first=key, second=other)
        for field in ('runToVisibleUs', 'solveSeconds', 'supplies', 'restarts', 'peakKiB'):
            diff[field] = round(float(a[field]) - float(b[field]), 9)
        if key in timing and other in timing and rate == 50:
            for field in ('beforeSolveUs', 'solverUs', 'postSolveUs', 'waitMotionUs', 'finalUs', 'ticks', 'heldTicks'):
                diff[field] = round(float(timing[key][field]) - float(timing[other][field]), 3)
        differences.append(diff)


if args.supply:
    from atomic_planning_report77 import restarts
    write('restarts.csv', restarts(windows, lookup))
    if args.confirmation:
        sys.exit()
    write('slices.csv', slices)
    for rate, name in [(1, 'linear'), (3, 'linear'), (50, 'linear'), (50, 'long')]:
        compare('trace10-worker', 'trace10-sync', rate, name)
        for variant in ('proof', 'input'):
            compare(variant + '10-worker', 'trace10-worker', rate, name)
    for rate in (3, 50):
        for mode in ('worker', 'sync'):
            compare('repeat10-' + mode, 'light10-' + mode, rate)
    write('pairs.csv', differences)
    sys.exit()

for rate, name in [(1, 'linear'), (50, 'linear'), (50, 'long')]:
    compare('base10-worker', 'base10-sync', rate, name)
    compare('trial10-worker', 'base10-worker', rate, name)
    compare('trial10-sync', 'base10-sync', rate, name)
for period in (2, 5, 10):
    compare(f'trace{period}-worker', f'trace{period}-sync')
compare('bypass10-sync', 'guarded10-sync')
compare('guarded10-worker', 'guarded10-sync')
for mode in ('worker', 'sync'):
    compare(f'repeat10-{mode}', f'light10-{mode}')
    compare(f'latetrace10-{mode}', f'latelight10-{mode}')
for tag in ('light', 'repeat', 'latelight', 'latetrace'):
    compare(f'{tag}10-worker', f'{tag}10-sync')
write('pairs.csv', differences)
