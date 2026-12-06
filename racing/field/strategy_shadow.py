"""Optional field shadow: compare proposals without ever returning one to actuators.

A mapped command from the preceding completed loop is an estimate of motion,
not measured odometry. Dry runs credit zero motion. A failed shadow disables
only the comparison; the existing controller and supervisor remain owners.
"""
from dataclasses import asdict
import math

from racing.field.supervisor import SupervisedController,SupervisorStop
from racing.simulation.integrated_racing import IntegratedFusion,StrategyConfig


class StrategyShadow:
    def __init__(self,fusion,safety,rec,dry,config=StrategyConfig()):
        if config.scope!="post_s":
            raise ValueError("field shadow supports only post-S strategy")
        self.config=config
        self.inner=IntegratedFusion(fusion,config)
        self.supervisor=SupervisedController(self.inner,safety)
        self.rec,self.dry=rec,dry
        self.reset()

    def reset(self):
        self.supervisor.reset()
        self.pending=None
        self.last_observation=None
        self.disabled=None
        self.evaluated=0
        self.different=0
        self.new_stops=0
        self.removed_stops=0
        self.dropped=0

    def disable(self,reason):
        if self.disabled is None:
            self.disabled=reason
            try:
                self.rec.event("strategy_shadow_disabled",{"reason":reason})
            except Exception:
                pass  # diagnostic logging cannot propagate into baseline control

    def mapped(self,at,duty,wheel):
        # The adapter supplies a mapped command before hardware calls.
        # It is consumed only if the next control loop is reached.
        if self.disabled is not None or self.last_observation is None:
            return
        if self.pending is not None:
            self.disable("duplicate_mapping")
            return
        if (not math.isfinite(at) or not math.isfinite(duty)
                or not 0<=duty<=30 or wheel is None
                or not math.isfinite(wheel) or abs(wheel)>.38):
            self.disable("invalid_mapping")
            return
        self.pending=(at,0. if self.dry else duty,0. if self.dry else wheel)

    def compare(self,sensors,track,now,baseline):
        """No command returned; actual policy is always baseline."""
        if self.disabled is not None:
            return
        try:
            if self.last_observation is not None:
                if self.pending is None:
                    self.disable("missing_previous_mapping")
                    return
                if not self.last_observation<=self.pending[0]<now:
                    self.disable("mapping_time_order")
                    return
                self.inner.record_applied(*self.pending)
                self.pending=None
            self.inner.observe_raw(sensors,now)
            self.last_observation=now
            try:
                candidate=self.supervisor.step(sensors,track,now)
            except SupervisorStop as exc:
                self.disable("candidate_terminal: "+exc.reason)
                return
            self.evaluated+=1
            self.different+=int(abs(baseline.steering_rad-candidate.steering_rad)>.05)
            self.new_stops+=int(baseline.motor_pwm>0 and candidate.motor_pwm<=0)
            self.removed_stops+=int(baseline.motor_pwm<=0 and candidate.motor_pwm>0)
            if self.rec.event("strategy_shadow_tick",dict(now_s=now,
                    baseline=asdict(baseline),candidate=asdict(candidate),
                    supervisor_mode=self.supervisor.debug.mode,
                    strategy=self.inner.report(),actual_policy="baseline",
                    mapped_motion_only=True,dry=self.dry)) is False:
                self.dropped+=1
        except Exception as exc:
            # Diagnostic code cannot replace or resume the actual policy.
            self.disable(type(exc).__name__+": "+str(exc))

    def summary(self):
        return dict(actual_policy="baseline",scope=self.config.scope,dry=self.dry,
                    evaluated=self.evaluated,steering_difference_ticks=self.different,
                    new_stop_ticks=self.new_stops,removed_stop_ticks=self.removed_stops,
                    dropped=self.dropped,disabled=self.disabled,usable_for_control=False)
