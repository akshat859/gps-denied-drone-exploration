"""Bounded asynchronous diagnostic logging, separate from fault processing."""
import queue
import threading
import time
from pathlib import Path


class AsyncAuditWriter:
    def __init__(self,output,*,capacity=50000,console_stream=None):
        self.output=Path(output)
        self.queue=queue.Queue(maxsize=capacity)
        self.stats_lock=threading.Lock()
        self.ready=threading.Event()
        self.failed=threading.Event()
        self.errors=[]
        self.enqueued=0
        self.written=0
        self.maximum_depth=0
        self.maximum_write_ns=0
        self.console_stream=console_stream
        self.console_written=0
        self.maximum_console_write_ns=0
        self.thread=threading.Thread(target=self._work,name="diagnostic-audit-writer")
        self.thread.start()
        if not self.ready.wait(5) or self.failed.is_set():
            raise RuntimeError("diagnostic audit writer could not open its files")

    def append(self,channel,line):
        try:
            self.queue.put_nowait((channel,line))
            with self.stats_lock:
                self.enqueued+=1
                self.maximum_depth=max(self.maximum_depth,self.queue.qsize())
            return True
        except queue.Full:
            self.failed.set()
            with self.stats_lock:
                if "audit queue overflow" not in self.errors: self.errors.append("audit queue overflow")
            return False

    def _write(self,streams,item):
        channel,line=item
        streams[channel].write(line)
        if channel=="events": streams[channel].flush()

    def _work(self):
        streams={}
        try:
            for name,filename in (("events","live-events.jsonl"),("telemetry","live-telemetry.jsonl")):
                streams[name]=(self.output/filename).open("w")
            if self.console_stream is not None:
                streams["console"]=self.console_stream
            self.ready.set()
            while True:
                item=self.queue.get()
                if item is None: break
                start=time.monotonic_ns()
                self._write(streams,item)
                elapsed=time.monotonic_ns()-start
                self.maximum_write_ns=max(self.maximum_write_ns,elapsed)
                if item[0]=="console":
                    self.console_written+=1
                    self.maximum_console_write_ns=max(self.maximum_console_write_ns,elapsed)
                self.written+=1
        except BaseException as error:
            self.errors.append(repr(error))
            self.failed.set()
            self.ready.set()
        finally:
            for name,stream in streams.items():
                try:
                    if name=="console":
                        stream.flush()
                    else:
                        stream.close()
                except BaseException as error:
                    self.errors.append(repr(error))
                    self.failed.set()

    def close(self):
        if self.thread.is_alive():
            self.queue.put(None,timeout=5)
            self.thread.join(timeout=10)
        if self.thread.is_alive(): raise RuntimeError("diagnostic audit writer did not stop")

    def report(self):
        return dict(records_enqueued=self.enqueued,records_written=self.written,
            maximum_queue_depth=self.maximum_depth,maximum_write_ms=self.maximum_write_ns/1e6,
            maximum_console_write_ms=self.maximum_console_write_ns/1e6,
            console_records_written=self.console_written,
            errors=list(self.errors),failed=self.failed.is_set(),writer_thread_stopped=not self.thread.is_alive())
