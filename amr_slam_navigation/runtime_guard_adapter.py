"""Bounded observer adapters. Pure except caller-supplied futures/pump.

No ROS imports or hardware access; tests use only injected fakes.
"""
from numbers import Integral
from .runtime_guard_contract import (
    SECOND, MAX_AGE, STOP_HOLD, Sample, Lifecycle, Ack, Result, stamp,
    fresh, recent_since, valid_id, finite_pair, cancellation, normal_terminal,
)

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
        self.commands=[]; self.truth=[]
        self.record_stop=False; self.stop_overflow=False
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
    def collect_command(self,receipt,value):
        if self.record_stop:
            if len(self.commands)>=4096:self.stop_overflow=True;return
            self.commands.append((receipt,value))
    def collect_truth(self,source,receipt,value):
        if self.record_stop:
            if len(self.truth)>=4096:self.stop_overflow=True;return
            self.truth.append((source,receipt,value))
    def stop_report(self,terminal,now,limits):
        """Command Twist is unstamped: report receive coverage only, never
        manufacture a source timestamp. Both independently observed streams
        must cover two seconds after a terminal result; gaps fail closed."""
        def stream_ok(rows,truth=False):
            if len(rows)<2 or not stamp(terminal) or not stamp(now):return False
            previous=None;first=None
            for row in rows:
                source,receipt,value=row if truth else (None,*row)
                if not stamp(receipt) or not terminal<=receipt<=now or not finite_pair(value):return False
                if truth:
                    if not stamp(source) or self.clock is None or source>self.clock.source:return False
                    if abs(value[0])>limits["linear_stop_m_s"] or abs(value[1])>limits["angular_stop_rad_s"]:return False
                elif max(abs(v) for v in value)>limits["command_abs"]:return False
                if previous:
                    if not 0<receipt-previous[1]<=MAX_AGE:return False
                    if truth and not 0<source-previous[0]<=MAX_AGE:return False
                else:first=receipt
                previous=(source,receipt)
            if previous[1]-first<STOP_HOLD or now-previous[1]>MAX_AGE:return False
            return not truth or fresh(Sample(previous[0],previous[1]),now,self.clock.source)
        cmd=stream_ok(self.commands);truth=stream_ok(self.truth,True)
        return {"command_receipt_only":True,"command_source_timestamp_available":False,
                "command_receive_hold":cmd,"truth_source_and_receive_hold":truth,
                "command_samples":len(self.commands),"truth_samples":len(self.truth),
                "overflow":self.stop_overflow,
                "observed_stop":cmd and truth and not self.stop_overflow and not self.clock_fault}

def goal_id(value):
    try:
        raw=tuple(value.uuid)
        # Jazzy fixed uint8 arrays deserialize to NumPy integral scalars.
        # Preserve exact bytes: reject bool, floats, out-of-range and wrong size.
        if len(raw)!=16 or any(not isinstance(n,Integral) or isinstance(n,bool) or not 0<=n<=255 for n in raw):return None
        result=bytes(int(n) for n in raw)
        return result if valid_id(result) else None
    except (AttributeError,TypeError,ValueError):
        return None

def matched_ack(message,receipt):
    try:
        ids=tuple(goal_id(info.goal_id) for info in message.goals_canceling)
        return Ack(message.return_code,ids,receipt)
    except (AttributeError,TypeError):
        return None

def matched_result(message,identifier,receipt):
    try:return Result(identifier,message.status,message.result.error_code,receipt)
    except AttributeError:return None

def observe_action(send,pump,problem,now,goal_timeout_ns,before_send=None):
    """Use at most one existing goal and handle-scoped cancellation.
    Return fail-closed evidence. No retries, no direct command publication.
    A pending acceptance can be unresolved; caller owns simulator cleanup."""
    report={"request_sent":False,"accepted":False,"safety_abort":None,
            "cancel_requested":False,"cancel_acknowledged":False,
            "terminal_canceled":False,"normal_terminal_verified":False}
    def latch():
        reason=problem()
        if reason and report["safety_abort"] is None:report["safety_abort"]=reason
    def wait(future,deadline,monitor=True):
        while not future.done() and now()<deadline:
            if monitor:latch()
            pump()
        if monitor:latch()
        if future.done() and now()<=deadline:return future.result(),now()
        return None,None
    try:
        latch()
        if report["safety_abort"]:return report
        if before_send is not None:
            reason=before_send()
            if reason:
                report["safety_abort"]=reason;return report
        sent=now();report["request_sent"]=True
        future=send()
        handle,_=wait(future,sent+10*SECOND)
        if handle is None:
            report.update(acceptance_uncertain=True, error="acceptance deadline exceeded")
            return report
        if not handle.accepted:
            report["error"]="goal rejected";return report
        report["accepted"]=True
        identifier=goal_id(handle.goal_id)
        if identifier is None:
            report["error"]="accepted goal identity unresolved";return report
        report["goal_id_hex"]=identifier.hex()
        result_future=handle.get_result_async()
        deadline=now()+goal_timeout_ns
        while not result_future.done() and now()<deadline and report["safety_abort"] is None:
            latch()
            if report["safety_abort"] is None:pump()
        latch()
        if not result_future.done():
            if report["safety_abort"] is None:report["safety_abort"]="navigation deadline exceeded"
            cancel_sent=now();report["cancel_requested"]=True
            ack_future=handle.cancel_goal_async()
            ack=ack_at=result=result_at=None
            # Observe two independent futures each pump; do not assign a later
            # ACK receipt to an already processed terminal result.
            while now()<=cancel_sent+10*SECOND:
                observed=now()
                if ack_at is None and ack_future.done() and observed<=cancel_sent+5*SECOND:
                    ack=ack_future.result();ack_at=observed
                if result_at is None and result_future.done():
                    result=result_future.result();result_at=observed
                if result_at is not None and (ack_at is not None or observed>=cancel_sent+5*SECOND):break
                if observed==cancel_sent+10*SECOND:break
                pump()
            ev=cancellation(identifier,cancel_sent,cancel_sent+10*SECOND,
                            matched_ack(ack,ack_at),matched_result(result,identifier,result_at))
            report.update(cancel_acknowledged=ev["ack_accepted_for_goal"],
                          terminal_canceled=ev["terminal_canceled_for_goal"],
                          cancel_verified=ev["cancel_verified"])
        else:
            result,result_at=wait(result_future,deadline,monitor=False)
            ev=matched_result(result,identifier,result_at)
            report["normal_terminal_verified"]=normal_terminal(identifier,sent,deadline,ev,
                                                                report["safety_abort"] is not None)
        if result is not None:
            report["status"]=result.status
            report["error_code"]=getattr(result.result,"error_code",None)
            report["error_msg"]=getattr(result.result,"error_msg","")
            report["terminal_receipt_ns"]=result_at
        else:
            report["error"]="terminal result not observed within deadline"
    except Exception as exc:
        report["error"]="observer action evidence error:"+type(exc).__name__
        report["normal_terminal_verified"]=False
    return report
