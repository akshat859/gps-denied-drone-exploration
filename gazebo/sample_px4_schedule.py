"""Observe only the MAVLink and logger threads of one owned SITL capture."""
import csv
from contextlib import ExitStack
import os
from pathlib import Path
import sys
import time


def raw_ns():
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)


def children(parent, binary):
    for pid in (parent / 'task' / parent.name / 'children').read_text().split():
        child = Path('/proc') / pid
        if int(pid) == os.getpid():
            continue
        try:
            if (child / 'exe').resolve(strict=True) == binary:
                return child
        except (FileNotFoundError, ProcessLookupError):
            continue


def threads(child):
    found = {}
    for task in (child / 'task').iterdir():
        try:
            name = (task / 'comm').read_text().strip()
        except ProcessLookupError:
            continue
        except FileNotFoundError:
            continue
        if 'mav' in name.lower() or 'log' in name.lower():
            found[task / 'schedstat'] = name
    return found


def monitor(parent, binary, output):
    os.sched_setaffinity(0, {3})
    with output.open('x', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(('before_ns','after_ns','pid','tid','name','cpu_ns','wait_ns','slices'))
        while parent.exists():
            child = children(parent, binary)
            if child:
                break
            time.sleep(.1)
        else:
            return
        with ExitStack() as handles:
            refresh = 0
            while parent.exists():
                if raw_ns() >= refresh:
                    if children(parent, binary) != child:
                        break
                    handles.close()
                    tasks = []
                    for path, name in threads(child).items():
                        try:
                            stats = handles.enter_context(path.open())
                        except (FileNotFoundError, ProcessLookupError):
                            continue
                        tasks.append((stats, path.parent.name, name))
                    refresh = raw_ns() + 2_000_000_000
                    stream.flush()
                for stats, tid, name in tasks:
                    start = raw_ns()
                    try:
                        stats.seek(0)
                        fields = stats.readline().split()
                    except (FileNotFoundError, ProcessLookupError):
                        continue
                    if len(fields) == 3:
                        writer.writerow((start,raw_ns(),child.name,tid,name,*fields))
                time.sleep(.01)


if __name__ == '__main__':
    try:
        monitor(Path('/proc') / str(int(sys.argv[1])), Path(sys.argv[2]).resolve(), Path(sys.argv[3]))
    except (FileNotFoundError, ProcessLookupError):
        if Path('/proc', sys.argv[1]).exists():
            raise
