"""Linux external observer. Pass a label and the hardware-free IPC test command."""
import csv
from pathlib import Path
import re
import subprocess
import sys
import time


def memory(root, sp=0):
    status = (root / 'status').read_text()
    result = {k: int(v) for k, v in re.findall(
        r'^(VmSize|VmRSS|VmHWM|VmLck|VmPeak|Threads):\s+(\d+)', status, re.M)}
    result.update(stackVmaRss=0, stackVmaSize=0, stackVmaLock=0, noAccess=0, lockedAnonRss=0, lockedAnonSize=0)
    maps = re.split(r'(?=^[0-9a-f]+-[0-9a-f]+ )', (root / 'smaps').read_text(), flags=re.M)
    for area in maps:
        if not area:
            continue
        header = area.splitlines()[0]
        fields = {k: int(v) for k, v in re.findall(
            r'^(Size|Rss|Pss|Locked):\s+(\d+)', area, re.M)}
        result['Pss'] = result.get('Pss', 0) + fields['Pss']
        locked = int('lo' in area.split('VmFlags:')[-1].split())
        if locked and header.split()[4] == '0' and 'rw-p' in header:
            result['lockedAnonRss'] += fields['Rss']
            result['lockedAnonSize'] += fields['Size']
        if '/dev/shm/ngc_ipc_' in header:
            result.update({'ipc' + k: v for k, v in fields.items()})
            result['inode'] = header.split()[4]
            result['ipcLockFlag'] = locked
        if '---p' in header:
            result['noAccess'] += fields['Size']
        low, high = (int(v, 16) for v in header.split()[0].split('-'))
        if low <= sp < high:
            result.update(stackVmaRss=fields['Rss'], stackVmaSize=fields['Size'], stackVmaLock=locked)
    return dict(sorted(result.items()))


def sample(parent, peer):
    for thread in (peer / 'task').iterdir():
        stat = (thread / 'stat').read_text().split(') ')[1].split()
        if int(stat[38]) != 1:  # field 41, SCHED_FIFO
            continue
        front = memory(parent)
        syscall = (thread / 'syscall').read_text().split()
        sp = int(syscall[-2], 16) if len(syscall) >= 3 else 0
        child = memory(peer, sp)
        if child.get('inode') is None or child['inode'] != front.get('inode'):
            continue
        return dict(tid=thread.name, minor=int(stat[7]), major=int(stat[9]),
                    pairPss=front['Pss'] + child['Pss'], **child,
                    **{'front' + k: v for k, v in front.items()})


def monitor(command):
    rows = {}
    with subprocess.Popen(command, stdout=sys.stderr) as process:
        root = Path('/proc') / str(process.pid)
        while process.poll() is None:
            try:
                children = {pid for path in root.glob('task/*/children') for pid in path.read_text().split()}
                for pid in children:
                    row = sample(root, root.parent / pid)
                    if row:
                        rows.setdefault(pid, []).append(row)
            except (ProcessLookupError, FileNotFoundError, IndexError, KeyError):
                pass  # child exited between procfs reads
            time.sleep(.02)
    if process.returncode or not rows:
        raise SystemExit(process.returncode or 1)
    writer = None
    for pid, samples in rows.items():
        peak = max(samples, key=lambda s: s['pairPss'])
        largest = max(samples, key=lambda s: s['VmLck'])
        stack = max(samples, key=lambda s: s['stackVmaRss'])
        row = dict(label=sys.argv[1], pid=pid, samples=len(samples), **peak,
                   maxLock=largest['VmLck'], atLockSize=largest['VmSize'],
                   atLockNoAccess=largest['noAccess'], atLockRss=largest['VmRSS'],
                   servoVma=stack['stackVmaSize'], servoResident=stack['stackVmaRss'],
                   servoLock=stack['stackVmaLock'],
                   maxPeerPss=max(s['Pss'] for s in samples),
                   lastLock=samples[-1]['VmLck'], lastPss=samples[-1]['Pss'],
                   minorDelta=samples[-1]['minor'] - samples[0]['minor'],
                   majorDelta=samples[-1]['major'] - samples[0]['major'])
        if not writer:
            writer = csv.DictWriter(sys.stdout, fieldnames=row.keys(), lineterminator='\n')
            writer.writeheader()
        writer.writerow(row)


def transitions(command):
    """Sample lock changes including thread creation and exit without requiring FIFO."""
    last = {}
    writer = csv.writer(sys.stdout, lineterminator='\n')
    writer.writerow(('pid', 'ms', 'threads', 'lock', 'size', 'peak', 'rss', 'large_none'))
    with subprocess.Popen(command, stdout=sys.stderr) as process:
        parent = Path('/proc') / str(process.pid)
        start = time.monotonic()
        while process.poll() is None:
            try:
                for path in parent.glob('task/*/children'):
                    for pid in path.read_text().split():
                        peer = parent.parent / pid
                        status = (peer / 'status').read_text()
                        values = {k: int(v) for k, v in re.findall(
                            r'^(VmSize|VmLck|VmRSS|VmPeak|Threads):\s+(\d+)', status, re.M)}
                        if not values.get('VmLck'):
                            continue
                        state = tuple(values[k] for k in ('Threads', 'VmLck', 'VmSize', 'VmPeak'))
                        if state == last.get(pid):
                            continue
                        last[pid] = state
                        inaccessible = 0
                        for line in (peer / 'maps').read_text().splitlines():
                            if '---p' in line:
                                low, high = line.split()[0].split('-')
                                inaccessible += (int(high, 16) - int(low, 16)) // 1024
                        writer.writerow((pid, round((time.monotonic() - start) * 1000, 2),
                                         *state, values['VmRSS'], inaccessible))
            except (FileNotFoundError, ProcessLookupError, KeyError):
                pass
            time.sleep(.0003)
    if process.returncode or not last:
        raise SystemExit(process.returncode or 1)


if __name__ == '__main__':
    if sys.argv[1] == 'transitions':
        transitions(sys.argv[2:])
    else:
        monitor(sys.argv[2:])
