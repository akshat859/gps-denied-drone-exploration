import io
import json
import queue
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

from gazebo.async_audit_writer import AsyncAuditWriter
from gazebo.live_supervisor_observer import LiveSupervisorObserver,host_ns


class FeedPipe:
    def __init__(self): self.items=queue.Queue()
    def __iter__(self):
        while True:
            line=self.items.get()
            if line is None: break
            yield line
    def close(self): pass


class AsyncAuditTests(unittest.TestCase):
    def test_blocked_disk_writer_does_not_block_live_fault_action(self):
        entered=threading.Event()
        release=threading.Event()
        original=AsyncAuditWriter._write
        def slow_write(writer,streams,item):
            entered.set()
            if not release.wait(2): raise RuntimeError("test writer was not released")
            original(writer,streams,item)
        with tempfile.TemporaryDirectory() as directory,patch.object(AsyncAuditWriter,"_write",slow_write):
            observer=LiveSupervisorObserver(directory,55)
            now=host_ns()
            observer.core.feed(f"SUPERVISOR,B,{now},1000000",now)
            observer.core.activate(now,1000000)
            observer.core.feed(f"SUPERVISOR,V,{now},1000000,0,0,0,0",now)
            observer.core.feed(f"SUPERVISOR,P,{now},1000000,4000,4000,0",now)
            observer.core.feed(f"SUPERVISOR,P,{now},1004000,4000,4000,0",now)
            pipe=FeedPipe()
            observer.start(pipe,io.StringIO())
            try:
                self.assertTrue(entered.wait(.5))
                now=host_ns()
                pipe.items.put(f"SUPERVISOR,V,{now},1008000,-1,-1,4,4\n")
                action=observer.stop_requests.get(timeout=.2)
                self.assertEqual(action["reason"],"native_sensor_invalid")
                self.assertFalse(release.is_set())
                self.assertEqual(observer.core.state,"LATCHED")
            finally:
                release.set()
                pipe.items.put(None)
                observer.finish()
            report=json.loads((Path(directory)/"live-supervisor.json").read_text())
            self.assertEqual(report["audit_writer"]["records_enqueued"],report["audit_writer"]["records_written"])
            self.assertFalse(report["audit_writer"]["failed"])
            self.assertEqual(len((Path(directory)/"live-telemetry.jsonl").read_text().splitlines()),1)

    def test_overflow_is_explicit_and_retained_records_are_drained(self):
        entered=threading.Event()
        release=threading.Event()
        original=AsyncAuditWriter._write
        def slow_write(writer,streams,item):
            entered.set()
            release.wait(2)
            original(writer,streams,item)
        with tempfile.TemporaryDirectory() as directory,patch.object(AsyncAuditWriter,"_write",slow_write):
            writer=AsyncAuditWriter(directory,capacity=1)
            try:
                self.assertTrue(writer.append("events","one\n"))
                self.assertTrue(entered.wait(.5))
                self.assertTrue(writer.append("telemetry","two\n"))
                self.assertFalse(writer.append("telemetry","three\n"))
                self.assertTrue(writer.failed.is_set())
            finally:
                release.set()
                writer.close()
            self.assertEqual(writer.written,writer.enqueued)
            self.assertIn("audit queue overflow",writer.errors)

    def test_disk_error_sets_failure_instead_of_silent_success(self):
        def broken_write(*args): raise OSError("injected audit disk failure")
        with tempfile.TemporaryDirectory() as directory,patch.object(AsyncAuditWriter,"_write",broken_write):
            writer=AsyncAuditWriter(directory)
            writer.append("events","one\n")
            self.assertTrue(writer.failed.wait(.5))
            writer.close()
            self.assertTrue(writer.errors)
            self.assertLess(writer.written,writer.enqueued)

    def test_audit_failure_latches_live_supervisor(self):
        def broken_write(*args): raise OSError("injected audit disk failure")
        with tempfile.TemporaryDirectory() as directory,patch.object(AsyncAuditWriter,"_write",broken_write):
            observer=LiveSupervisorObserver(directory,55)
            now=host_ns()
            observer.core.feed(f"SUPERVISOR,B,{now},1000000",now)
            observer.core.activate(now,1000000)
            pipe=FeedPipe()
            observer.start(pipe,io.StringIO())
            try:
                action=observer.stop_requests.get(timeout=.2)
                self.assertEqual(action["reason"],"observer_audit_failure")
                self.assertEqual(observer.core.state,"LATCHED")
            finally:
                pipe.items.put(None)
                observer.finish()


if __name__=="__main__": unittest.main()
