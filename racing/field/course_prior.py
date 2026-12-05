"""Course-order prior, not metric localization or independent safety authority.

The operator identifies the starting corner. Only post-supervisor sonar
turn observations and fresh corridor recovery can advance the prior.
"""
DIRECTIONS=(1,1,1,1,-1,1)


class CoursePrior:
    def __init__(self,start,pause_grace=0.):
        if type(start) is not int or not 1<=start<=6:
            raise ValueError("start corner must be 1..6")
        self.corner=start
        self.active=0
        self.turn_at=None
        self.exit_pair=None
        self.exit_count=0
        self.reason="operator_start"
        self.pause_grace=pause_grace
        self.pause_since=None
        self.last_moving=None

    @property
    def expected(self):
        return DIRECTIONS[self.corner-1] if self.corner else 0

    def allows(self,direction):
        return bool(self.expected and direction==self.expected)

    def state(self):
        return (self.corner,self.active,self.reason)

    def _clear_exit(self):
        self.exit_pair=None
        self.exit_count=0

    def _lose_turn(self,reason):
        self.corner=self.active=0
        self.turn_at=None
        self.pause_since=None
        self.reason=reason
        self._clear_exit()

    def observe(self,now,direction,moving,exit_ok,pair,soft_stop=False):
        # Preserve only the course hypothesis, never motion authority.
        # A brief inner NO_GUIDANCE / SIDE_ECHO_CHECK stop may be transient.
        if not moving:
            self._clear_exit()
            if self.active:
                if (soft_stop and self.pause_grace>0 and self.last_moving is not None
                        and 0<=now-self.last_moving<=self.pause_grace):
                    if self.pause_since is None:
                        self.pause_since=self.last_moving
                    self.reason="paused_turn"
                else:
                    self._lose_turn("stopped_during_turn")
            return
        if self.pause_since is not None:
            if now-self.pause_since>self.pause_grace or now<self.pause_since:
                self._lose_turn("pause_expired")
            else:
                self.pause_since=None
                self.reason="resumed_turn"
        self.last_moving=now
        if direction in (-1,1):
            if self.active!=direction:
                # The unique right turn is an anchor only once its exit is
                # verified. A skipped/ambiguous C4->C5 transition is allowed
                # to lose sync rather than artificially counting a corner.
                if direction!=self.expected or self.active:
                    self.corner=0
                    self.reason="direction_mismatch"
                else:
                    self.reason="sonar_turn"
                self.active=direction
                self.turn_at=now
            self._clear_exit()
            return
        if not self.active:
            return
        if now-self.turn_at>6.:
            self.corner=self.active=0
            self.turn_at=None
            self.reason="turn_timeout"
            self._clear_exit()
            return
        if not exit_ok or pair is None or now-self.turn_at<.25:
            self._clear_exit()
            return
        if self.exit_pair is None or all(a>b for a,b in zip(pair,self.exit_pair)):
            self.exit_count+=1
            self.exit_pair=pair
        elif any(a<b for a,b in zip(pair,self.exit_pair)):
            self._clear_exit()
        if self.exit_count<3:
            return
        if self.active==-1:
            self.corner=6
            self.reason="right_anchor_exit"
        elif self.corner and self.expected==self.active:
            self.corner=self.corner%6+1
            self.reason="corner_exit"
        else:
            self.corner=0
            self.reason="unknown_left_exit"
        self.active=0
        self.turn_at=None
        self._clear_exit()
