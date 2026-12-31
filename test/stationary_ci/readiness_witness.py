"""Read-only sample and lifecycle evidence for stationary CI diagnostics."""
from readiness_contract import (SECOND, MAX_AGE, Sample, Lifecycle, stamp, fresh, recent_since)

def source_ns(header):
    try:
        s=getattr(header,'stamp',header)
        if type(s.sec) is int and type(s.nanosec) is int and s.sec>=0 and 0<=s.nanosec<SECOND:
            return s.sec*SECOND+s.nanosec
    except AttributeError:
        pass
    return None

class Witness:
    def __init__(self):
        self.previous_clock=None; self.clock=None; self.clock_fault=False
        self.streams={}; self.stream_faults=set()
        self.lifecycle={}; self.pending=set()
    def sample(self,name,source,receipt,valid):
        old=self.streams.get(name)
        if not stamp(source) or not stamp(receipt) or valid is not True:
            self.stream_faults.add(name);return
        if old is not None and (source<old.source or receipt<old.receipt):
            self.stream_faults.add(name);return
        if old is not None and (source==old.source or receipt==old.receipt):return
        self.streams[name]=Sample(source,receipt)
    def clock_sample(self,source,receipt):
        old=self.clock
        if not stamp(source) or not stamp(receipt):
            self.clock_fault=True;return
        if old and (source<old.source or receipt<old.receipt):
            self.clock_fault=True;return
        if old and (source==old.source or receipt==old.receipt):return
        self.previous_clock=old;self.clock=Sample(source,receipt)
    def lifecycle_reply(self,name,state,label,request,receipt):
        self.lifecycle[name]=Lifecycle(state,label,request,receipt)
        self.pending.discard(name)
    def lifecycle_current(self,now,names):
        return all(
            (s:=self.lifecycle.get(n)) is not None and type(s.state) is int
            and s.state==3 and s.label=="active" and all(stamp(v) for v in (s.requested,s.received,now))
            and s.requested<=s.received<=now and now-s.requested<=MAX_AGE
            for n in names)
    def effective_lifecycle(self):
        return {n:Lifecycle(s.state,s.label,s.requested,s.received,n in self.pending)
                for n,s in self.lifecycle.items()}
    def current_streams(self,now,names):
        return (not self.clock_fault and recent_since(self.previous_clock,self.clock,now)
                and not self.stream_faults.intersection(names)
                and all(fresh(self.streams.get(n),now,self.clock.source) for n in names))
