"""Latest-only optional perception, isolated from the GPS planning loop."""
import copy
import threading
import time


class BackgroundPerception:
    def __init__(self,bridge):
        self.bridge=bridge;self.wake=threading.Event();self.closed=threading.Event()
        self.lock=threading.Lock();self.thread=None
        self.latest=None;self.error='Waiting for optional obstacle perception'
        self.obstacles=[];self.hazard=False;self.clear_clouds=0;self.last_clear_cloud=None

    def report_detection(self,required,cloud_sequence,objects=None):
        with self.lock:
            if required:
                if objects:self.obstacles=list(objects)
                self.hazard=True;self.clear_clouds=0;self.last_clear_cloud=None
            elif self.hazard and cloud_sequence!=self.last_clear_cloud:
                self.last_clear_cloud=cloud_sequence;self.clear_clouds+=1
                if self.clear_clouds>=3:self.hazard=False;self.obstacles=[]

    def run(self):
        while not self.closed.is_set():
            self.wake.wait(.1)
            if self.closed.is_set():break
            if not self.wake.is_set():continue
            self.wake.clear()
            try:
                # ROS messages are immutable after callbacks. Freeze message
                # references before computation, without blocking GPS callbacks.
                freeze=getattr(self.bridge,'freeze_snapshot',None)
                view=freeze(time.monotonic()) if callable(freeze) else copy.copy(self.bridge)
                result=view.snapshot(time.monotonic())
                with self.lock:self.latest=result;self.error=None
            except Exception as exc:
                with self.lock:self.latest=None;self.error=str(exc)
                if not self.closed.is_set():
                    try:self.bridge.invalidate(str(exc))
                    except Exception:pass

    def poll(self,now):
        if self.thread is None:
            self.thread=threading.Thread(target=self.run,name='optional-obstacle-perception',daemon=True)
            self.thread.start();self.wake.set()
        with self.lock:return self.latest,self.error,self.hazard

    def close(self):
        self.closed.set();self.wake.set()
        if self.thread is not None:self.thread.join(timeout=.5)
