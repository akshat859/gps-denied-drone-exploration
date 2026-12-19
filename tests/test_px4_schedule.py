import csv
import io
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from gazebo.analyze_px4_schedule import intervals


class ScheduleTest(unittest.TestCase):
    header = 'before_ns,after_ns,pid,tid,name,cpu_ns,wait_ns,slices\n'

    def test_delta_stays_with_thread(self):
        data = self.header + ('1,2,3,4,logger,0,10,1\n3,4,3,5,logger,0,999,1\n'
                              '10,12,3,4,logger,1,17,2\n')
        self.assertEqual(list(intervals(io.StringIO(data), 3)), [('logger', 1, 12, 7)])

    def test_reject_counter_reset_and_wrong_pid(self):
        data = self.header + '1,2,3,4,logger,0,10,1\n3,4,3,4,logger,0,9,2\n'
        for pid in (3, 42):
            with self.assertRaises(ValueError):
                list(intervals(io.StringIO(data), pid))

    @unittest.skipUnless(sys.platform == 'linux' and 3 in os.sched_getaffinity(0), 'Linux CPU 3')
    def test_owned_process_sampling(self):
        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory)/'trace.csv'
            script = ('import ctypes,time; ctypes.CDLL(None).prctl(15,b"logger",0,0,0); '
                      'print("ready",flush=True); time.sleep(1)')
            with subprocess.Popen([sys.executable, '-c', script], stdout=subprocess.PIPE) as child:
                self.assertEqual(child.stdout.readline(), b'ready\n')
                subprocess.run([sys.executable, '-m', 'gazebo.sample_px4_schedule', str(os.getpid()),
                                sys.executable, str(out)], check=True, timeout=6)
                with out.open() as stream:
                    rows = list(csv.DictReader(stream))
                self.assertGreater(len(rows), 5)
                self.assertEqual({row['pid'] for row in rows}, {str(child.pid)})
