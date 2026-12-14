"""One pending publication; ROS, logging and snapshot writes cannot queue GPU work."""
from collections import deque
import threading,time
import numpy as np


class LatestPublicationWorker:
    def __init__(self,callback):
        self.callback=callback;self.condition=threading.Condition();self.pending=None;self.stopping=False
        self.published=self.dropped=self.errors=0;self.error='';self.first=self.last=None
        self.times=deque(maxlen=10000)
        self.percentile_ns=0;self.percentiles={'publish_p95_ms':0.,'publish_p99_ms':0.}
        self.thread=threading.Thread(target=self._run,name='latest-vision-publication',daemon=True);self.thread.start()

    def submit(self,result,jpeg):
        with self.condition:
            if self.stopping:return
            if self.pending is not None:self.dropped+=1
            self.pending=(result,jpeg);self.condition.notify()

    def _run(self):
        while True:
            with self.condition:
                self.condition.wait_for(lambda:self.pending is not None or self.stopping)
                if self.stopping:return
                item,self.pending=self.pending,None
            start=time.monotonic_ns()
            try:self.callback(*item)
            except Exception as error:
                with self.condition:self.errors+=1;self.error=str(error)
                continue
            end=time.monotonic_ns()
            with self.condition:
                self.published+=1;self.first=self.first or end;self.last=end;self.times.append((end-start)/1e6)

    def status(self):
        with self.condition:
            values=tuple(self.times)
            summary=dict(published_frames=self.published,dropped_pending_frames=self.dropped,errors=self.errors,error=self.error,
                output_fps=(self.published-1)*1e9/(self.last-self.first) if self.published>1 else 0.,
                publish_ms=sum(values)/len(values) if values else 0.)
        if time.monotonic_ns()-self.percentile_ns>5_000_000_000:
            self.percentiles={'publish_p95_ms':float(np.percentile(values,95)) if values else 0.,
                'publish_p99_ms':float(np.percentile(values,99)) if values else 0.}
            self.percentile_ns=time.monotonic_ns()
        summary.update(self.percentiles);return summary

    def close(self):
        with self.condition:self.stopping=True;self.pending=None;self.condition.notify_all()
        self.thread.join(timeout=5)
        if self.thread.is_alive():raise RuntimeError('Vision publisher did not stop')
