"""Exercise worker termination through a real pipe-reader/worker thread pair."""
import io
import json
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

from gazebo.async_audit_writer import AsyncAuditWriter
from gazebo.live_supervisor_observer import LiveSupervisorObserver,host_ns


class ObserverClosureTests(unittest.TestCase):
    def test_blocked_console_write_does_not_block_diagnostic_processing(self):
        entered = threading.Event()
        release = threading.Event()
        processed = threading.Event()
        original = AsyncAuditWriter._write

        def write(writer, streams, item):
            if item[0] == "console":
                entered.set()
                release.wait(5)
            original(writer, streams, item)

        with tempfile.TemporaryDirectory() as directory, patch.object(AsyncAuditWriter, "_write", write):
            observer = self.observer(directory)
            observer.async_console = True
            console = io.StringIO()
            line = f"SUPERVISOR,V,{host_ns()},1000000,0,0,0,0\n"
            with patch.object(observer.core, "feed", side_effect=lambda *_: processed.set()):
                observer.start(io.StringIO(line), console)
                try:
                    self.assertTrue(entered.wait(1))
                    self.assertTrue(processed.wait(1))
                finally:
                    release.set()
                    observer.finish()
            self.assertEqual(console.getvalue(), line)

    def observer(self,path):
        observer=LiveSupervisorObserver(path,55)
        now=host_ns()
        observer.core.feed(f"SUPERVISOR,B,{now},1000000",now)
        return observer

    def open(self,observer):
        now=host_ns()
        observer.core.activate(now,1000000)
        observer.core.feed(f"SUPERVISOR,V,{now},1000000,0,0,0,0",now)
        observer.core.feed(f"SUPERVISOR,P,{now},1000000,4000,4000,0",now)
        observer.core.feed(f"SUPERVISOR,P,{now},1004000,4000,4000,0",now)
        self.assertEqual(observer.core.state,"OPEN")

    def test_unexpected_eof_latches_open_worker_and_issues_one_stop(self):
        with tempfile.TemporaryDirectory() as directory:
            observer=self.observer(directory)
            self.open(observer)
            observer.start(io.StringIO(""),io.StringIO())
            observer.finish()
            report=json.loads((Path(directory)/"live-supervisor.json").read_text())
            self.assertEqual(report["first_fault"]["reason"],"diagnostic_transport_closed")
            self.assertEqual(report["state"],"LATCHED")
            self.assertTrue(report["transport_ended"])
            self.assertEqual(len(report["stop_actions"]),1)
            self.assertEqual(observer.stop_requests.qsize(),1)

    def test_declared_study_end_allows_normal_pipe_closure(self):
        with tempfile.TemporaryDirectory() as directory:
            observer=self.observer(directory)
            self.open(observer)
            observer.closed=True
            observer.start(io.StringIO(""),io.StringIO())
            observer.finish()
            self.assertEqual(observer.core.state,"OPEN")
            self.assertEqual(observer.stop_requests.qsize(),0)

    def test_warmup_eof_cannot_later_activate_an_open_session(self):
        with tempfile.TemporaryDirectory() as directory:
            observer=self.observer(directory)
            observer.start(io.StringIO(""),io.StringIO())
            observer.finish()
            observer.core.activate(host_ns(),1000000)
            self.assertEqual(observer.core.state,"LATCHED")
            self.assertIn("diagnostic_transport_closed",observer.core.faults)


if __name__=="__main__": unittest.main()
