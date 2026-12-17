"""Join a complete Simulation trace to its prepared stream and executor opportunities."""


def supply(path, by, row, windows, slices, stamp):
    def index(name):
        return {x.b: x for x in by[name]}

    def total(a, b):
        return round(sum(y.time - x.time for x, y in zip(by[a], by[b], strict=True)) / 1000, 3)

    offers, pushed, consumed = map(index, ('offer', 'produced', 'consume'))
    assert list(offers) == list(pushed) == list(consumed) == list(range(1, len(offers) + 1)), path
    assert all((x.a, x.c) == (consumed[i].a, consumed[i].c) for i, x in offers.items())
    lifecycle = 0
    scans = index('scanned')
    for seq, x in offers.items():
        if x.c == 3:
            lifecycle += 1
        if x.c in (0, 2):
            slices.append(dict(case=path.name, epoch=x.a, chain=x.d, sequence=seq, kind=x.c, lifecycle=lifecycle,
                               throughCommand=x.e, firstCommand=int(x.g), pieces=int(x.f), occupancy=int(x.h),
                               offerUs=stamp(x), returnedUs=stamp(pushed[seq]), consumeUs=stamp(consumed[seq]),
                               scannedUs=stamp(scans.get(seq))))
            lifecycle = 0
    row.update(records=len(offers), lifecycle=sum(x.c == 3 for x in offers.values()), slices=len(scans),
               full=len(by['full']), copiedBytes=sum(x.d for x in by['copy']), packets=len(by['packet']),
               normalSpans=sum(x.d for x in by['packet']), markers=sum(x.e for x in by['packet']),
               insufficient=sum(0 < x.c < 700 for x in by['loaded']) - sum(x.e < 700 for x in by['legal']),
               cancels=len(by['cancel']), successors=sum(x.f == 1 for x in by['decision']),
               alternatives=sum(x.f == 2 for x in by['decision']))
    for first, last in [('prepare', 'prepared'), ('offer', 'produced'), ('full', 'space'), ('barrier', 'feedback'),
                        ('scan', 'scanned'), ('measured', 'capacity'), ('reserve', 'associate'), ('associate', 'associated'),
                        ('copy', 'copied'), ('verifyCommit', 'executable'), ('executable', 'submit'), ('submit', 'commit'),
                        ('packet', 'normal'), ('normal', 'tail'), ('tail', 'position'), ('position', 'proof'),
                        ('proof', 'ids'), ('ids', 'traversed')]:
        row[first + 'CostUs'] = total(first, last)
    # The intervals in each input list are disjoint. Do not charge both
    # parties for simultaneous work in an elapsed-time decomposition.
    def overlap(first, last):
        return round(sum(max(0, min(end.time, b.time) - max(start.time, a.time))
                         for start, end in zip(by['solve'], by['end'], strict=True)
                         for a, b in zip(by[first], by[last], strict=True)) / 1000, 3)

    row['prepareDuringSolveUs'] = overlap('prepare', 'prepared')
    row['fullDuringSolveUs'] = overlap('full', 'space')
    row['solveUs'] = total('solve', 'end')
    row['fullOnSlice'] = sum(offers[x.b + 1].c == 0 for x in by['full'] if x.a == 64)
    row['fullOnLifecycle'] = sum(offers[x.b + 1].c == 3 for x in by['full'] if x.a == 64)
    polls = {(x.a, x.b): x for x in by['poll']}
    choices = {x.d: x for x in by['decision'] if x.f in (1, 2)}

    def opportunity(choice):
        if choice.f == 1:
            admission = next(e for e in by['admit'] if e.e == choice.d and e.time <= choice.time)
            return polls[admission.a, admission.b]
        return polls[choice.a, choice.b]

    moving = set()
    for w, legal in zip(windows, by['legal'], strict=True):
        seq = legal.b
        w.update(chain=offers[seq].d, sequence=seq, timingPieces=legal.e, ended=legal.c, legalUs=stamp(legal),
                 offerUs=stamp(offers[seq]), returnedUs=stamp(pushed[seq]), consumeUs=stamp(consumed[seq]))
        if w.get('window') in choices:
            choice = choices[w['window']]
            poll = opportunity(choice)
            w['pollUs'] = stamp(poll)
            assert poll.time <= choice.time
        if w.get('scope') == 2:
            moving.add(legal.d)
            choice = choices[legal.d]
            poll = opportunity(choice)
            w.update(predecessorPollUs=stamp(poll), predecessorChoice=int(choice.f))
            for field in ('returned', 'legal', 'solve', 'end', 'quiet', 'receipt', 'commit', 'admit'):
                t = w.get(field + 'Us')
                if t != '' and t is not None:
                    w[field + 'MarginUs'] = round(stamp(poll) - t, 3)
            if choice.f == 1:
                assert w['admitUs'] <= stamp(choice) and w['motionUs'] >= stamp(choice)
    row['noMovingSolve'] = len(choices.keys() - moving)
    row['noMotion'] = sum(not w.get('motionUs') for w in windows)


def restarts(windows, trials):
    """Match by the consumed chain position. Measure batches from predecessor rest."""
    arms = ('trace', 'input', 'proof')
    rows = []
    for i in range(24):
        reference = None
        for arm in arms:
            case = f'{arm}10-linear-worker-50-complete-none-{i}'
            trial = trials[case]
            entered = {w['window']: w for w in windows if w['case'] == case and w.get('motionUs')}
            recovery = [w for w in entered.values() if w['scope'] == 3]
            steps = {w['sequence']: w['motionBatch'] - entered[w['predecessor']]['restBatch'] for w in recovery}
            assert len(steps) == len(recovery) == int(trial['restarts'])
            if reference is None:
                reference = steps
            assert steps.keys() == reference.keys(), case
            diff = [v - reference[k] for k, v in steps.items()]
            rows.append(dict(case=case, elapsedUs=trial['runToVisibleUs'], solveSeconds=trial['solveSeconds'],
                             commits=trial['commits'], supplies=trial['supplies'], tickets=trial['tickets'],
                             peakKiB=trial['peakKiB'], obsolete=trial['obsolete'], fence=trial['fence'],
                             sequenceBatches='|'.join(f'{k}:{v}' for k, v in steps.items()),
                             earlier=sum(x < 0 for x in diff), same=diff.count(0), later=sum(x > 0 for x in diff),
                             delta=sum(diff)))
    return rows
