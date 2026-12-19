"""Record local WSL scheduling alongside a simulation using the flight audit clock."""
import argparse
import csv
import os
from pathlib import Path
import signal
import threading
import time


def sample(cpu, stream, stopping):
    os.sched_setaffinity(0, {cpu})
    writer = csv.writer(stream)
    writer.writerow(('wake_raw_ns', 'runqueue_wait_ns'))
    with Path('/proc/thread-self/schedstat').open() as stats:
        while not stopping.is_set():
            now = time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)
            stats.seek(0)
            writer.writerow((now, int(stats.readline().split()[1])))
            stopping.wait(.010)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('cpus', type=int, nargs='+')
    args = parser.parse_args()
    if not set(args.cpus) <= os.sched_getaffinity(0):
        parser.error('Requested CPU unavailable')
    stopping = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stopping.set())
    from contextlib import ExitStack
    with ExitStack() as stack:
        threads = []
        for cpu in args.cpus:
            stream = stack.enter_context((args.directory / f'wakes-cpu-{cpu}.csv').open('x', newline=''))
            thread = threading.Thread(target=sample, args=(cpu, stream, stopping))
            thread.start()
            threads.append(thread)
        try:
            stopping.wait()
        finally:
            stopping.set()
            for thread in threads:
                thread.join()


if __name__ == '__main__':
    main()
