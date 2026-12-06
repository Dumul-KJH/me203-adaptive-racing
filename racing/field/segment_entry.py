"""First-entry topology state machine. No actuators, no geometric entry map.

The sequence is one-shot and explicitly armed by the traffic-light stage.
A timeout is a possible missing-wall observation, never proof of free space.
A returned pair is a cue for local registration, not a physical pose fix.
"""
from dataclasses import dataclass
import math

from racing.interfaces import RangeStatus


@dataclass(frozen=True)
class EntryResult:
    state: str
    reason: str
    left_count: int
    pair_count: int
    anchor_candidate: bool


class EntrySync:
    def __init__(self, max_entry_s=8.0):
        if not math.isfinite(max_entry_s) or max_entry_s<=0:
            raise ValueError("invalid entry limit")
        self.max_entry_s=max_entry_s
        self.state="WAIT_GREEN"
        self.last_now=None
        self.started=None
        self.stamps=None
        self.ready_pairs=0
        self.open_count=0
        self.pair_count=0
        self.reason="waiting"

    def result(self):
        return EntryResult(self.state,self.reason,self.open_count,self.pair_count,
                           self.state=="SYNC_CANDIDATE")

    def fail(self,reason):
        self.state="FAILED"; self.reason=reason
        return self.result()

    def feed(self,sensors,now,green=False,gate_open=False):
        # gate_open is an explicit external event/operational confirmation,
        # not inferred from a timeout. It is required only at first release.
        if self.state in ("FAILED","TRACKING"):
            return self.result()
        if not math.isfinite(now) or (self.last_now is not None and now<=self.last_now):
            return self.fail("clock_invalid")
        if self.started is not None and (now-self.started>self.max_entry_s or now-self.last_now>.25):
            return self.fail("entry_deadline_or_gap")
        self.last_now=now
        l,r,f=sensors.left,sensors.right,sensors.front
        stamps=(l.captured_at_s,r.captured_at_s)
        if any(s.captured_at_s>now for s in (l,r,f)):
            return self.fail("future_echo")
        if self.stamps is not None and any(a<b for a,b in zip(stamps,self.stamps)):
            return self.fail("echo_clock_regression")
        fresh_pair=(0<=now-stamps[0]<=.18 and 0<=now-stamps[1]<=.18
                    and abs(stamps[0]-stamps[1])<=.10)
        right=r.fresh(now,.18) and .09<=r.distance_m<=.30
        left=l.fresh(now,.18) and .09<=l.distance_m<=.30
        paired=fresh_pair and left and right
        opened=fresh_pair and right and (l.status==RangeStatus.TIMEOUT or
               (l.status==RangeStatus.OK and .35<=l.distance_m<=1.))
        distinct=self.stamps is None or all(a>b for a,b in zip(stamps,self.stamps))
        if distinct:
            self.stamps=stamps
        if self.state=="WAIT_GREEN":
            if distinct:
                self.ready_pairs=self.ready_pairs+1 if paired else 0
            elif not paired:
                self.ready_pairs=0
            if green:
                if not gate_open:
                    return self.fail("gate_not_confirmed_open")
                if self.ready_pairs<2 or not paired:
                    return self.fail("initial_pair_unconfirmed")
                self.started=now
                self.state="ENTRY_PAIR"; self.reason="green_release"
            return self.result()
        if not right:
            self.open_count=self.pair_count=0
            if self.state=="SYNC_CANDIDATE":
                self.state="ENTRY_OPEN"; self.reason="pair_lost"
            return self.result()
        if not opened:
            self.open_count=0
        if not paired:
            self.pair_count=0
        if self.state=="ENTRY_PAIR":
            if distinct and opened:
                self.open_count+=1
                if self.open_count>=2:
                    self.state="ENTRY_OPEN"; self.reason="left_open_pattern"
        elif self.state in ("ENTRY_OPEN","SYNC_CANDIDATE"):
            # Require a new coherent pair, not a held last-good value.
            if distinct and paired:
                self.pair_count+=1
                if self.pair_count>=3:
                    self.state="SYNC_CANDIDATE"; self.reason="pair_returned"
            elif not paired:
                self.state="ENTRY_OPEN"; self.reason="waiting_for_pair"
        return self.result()

    def accept_registration(self,accepted,gate_closed=False):
        if self.state!="SYNC_CANDIDATE" or not accepted or not gate_closed:
            return False
        self.state="TRACKING"; self.reason="registered_local_hypothesis"
        return True
