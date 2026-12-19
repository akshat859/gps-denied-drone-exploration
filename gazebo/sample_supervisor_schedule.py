"""Sample Linux scheduling counters for one owned simulation's clock path."""
import csv
from contextlib import ExitStack
import json
import os
from pathlib import Path
import sys
import time


def now():
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)


def targets(parent, ids):
    if int(parent.name) != ids['pid']:
        raise ValueError('Capture PID mismatch')
    children = (parent/'task'/parent.name/'children').read_text().split()
    if any(str(ids[k]) not in children for k in ('native','px4')):
        return {}
    native = parent.parent/str(ids['native'])
    result = {parent/'task'/str(ids[k])/'schedstat': k for k in ('owner','reader')}
    for task in (native/'task').iterdir():
        result[task/'schedstat'] = 'native'
    for task in (parent.parent/str(ids['px4'])/'task').iterdir():
        try:
            name = (task/'comm').read_text().strip()
        except (FileNotFoundError, ProcessLookupError):
            continue
        if name in ('mavlink_if0','mavlink_rcv_if0','logger'):
            result[task/'schedstat'] = name
    return result


def sample(parent, run):
    os.sched_setaffinity(0, {2})
    path = run/'supervisor-tasks.json'
    while not path.exists():
        if not parent.exists():
            return
        time.sleep(.1)
    ids = json.loads(path.read_text())
    with (run/'supervisor-schedule.csv').open('x',newline='') as stream, ExitStack() as handles:
        writer = csv.writer(stream)
        writer.writerow(('before_ns','after_ns','tid','role','cpu_ns','wait_ns','slices'))
        refresh = 0
        while parent.exists():
            if now() >= refresh:
                handles.close()
                active = []
                try:
                    for file, role in targets(parent,ids).items():
                        active.append((handles.enter_context(file.open()),file.parent.name,role))
                except (FileNotFoundError,ProcessLookupError):
                    if not parent.exists():
                        return
                if not active:
                    return
                stream.flush()
                refresh = now()+2_000_000_000
            for file,tid,role in active:
                start = now()
                try:
                    file.seek(0)
                    fields = file.readline().split()
                except (FileNotFoundError,ProcessLookupError):
                    continue
                if len(fields)==3:
                    writer.writerow((start,now(),tid,role,*fields))
            time.sleep(.010)


if __name__ == '__main__':
    sample(Path('/proc')/str(int(sys.argv[1])),Path(sys.argv[2]))
