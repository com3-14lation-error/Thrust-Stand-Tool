"""V21 target-thrust controller. Bench testing only; NOT a safety-rated controller."""
import math

def feedback_fault(g, limit, deadband=None):
    if not math.isfinite(g): return 'Invalid thrust feedback (non-finite)'
    if limit is not None and g >= limit: return f'EMERGENCY THRUST TRIP: {g:.1f} g >= {limit:.1f} g'
    return None

class ThrustController:
    """Single setpoint and bounded PWM controller; no operational soft limit or max-PWM timeout.

    A separate hardware-rated emergency thrust threshold is required before a real test.
    """
    def __init__(self, target, max_pwm, step, interval_ms, emergency_limit):
        values=[target,max_pwm,step,interval_ms,emergency_limit]
        if not all(math.isfinite(float(v)) for v in values): raise ValueError('All settings must be finite.')
        if not 1 <= target < emergency_limit: raise ValueError('Target must be positive and below the configured emergency thrust trip.')
        if not (1050 <= max_pwm <= 1600 and int(max_pwm)==max_pwm):raise ValueError('Maximum PWM must be an integer from 1050 to 1600 µs.')
        if not (1<=step<=50 and int(step)==step):raise ValueError('PWM step must be an integer from 1 to 50 µs.')
        if not (100<=interval_ms<=2000 and int(interval_ms)==interval_ms):raise ValueError('Update interval must be 100–2000 ms, in whole milliseconds.')
        self.target=float(target);self.max_pwm=int(max_pwm);self.step=int(step)
        self.interval=float(interval_ms)/1000.;self.limit=float(emergency_limit)
        self.deadband=0.;self.soft_limit=None;self.mode='Adaptive'
    def begin(self,now):
        self.start=now;self.last_change=now-self.interval;self.last_eval=now;self.pwm=1000
        self.filtered=None;self.ack_mismatch=None;self.prev_error=None
    def set_target(self,target):
        if not math.isfinite(target) or not (1<=target<self.limit):
            raise ValueError('New target must be positive and below emergency thrust limit.')
        self.target=float(target);self.last_change-=self.interval
    def safety(self,now,g,applied):
        fault=feedback_fault(g,self.limit)
        if fault:return fault
        if not 1000<=applied<=self.max_pwm:return 'Applied PWM outside configured limit'
        if applied!=self.pwm:
            if self.ack_mismatch is None:self.ack_mismatch=now
            if now-self.ack_mismatch>.75:return 'Mega PWM acknowledgement timeout'
        else:self.ack_mismatch=None
        return None
    def update(self,now,g,applied):
        # Use each fresh sample. A small filter suppresses measurement jitter; no user deadband.
        self.filtered=g if self.filtered is None else 0.5*g+0.5*self.filtered
        if applied!=self.pwm:return 'Waiting for Mega PWM report',None
        if now-self.last_change < self.interval:return 'Sampling / settling',None
        error=self.target-self.filtered
        # Never increase if RAW thrust is already at or above the requested target.
        if error>0 and g>=self.target:return 'Raw thrust above target: hold increase',None
        if error<0 and g<=self.target:return 'Raw thrust below target: hold decrease',None
        # Maximum adjustment per update. Close to target use 1–2 us, far use configured cap.
        e=abs(error)
        amount=min(self.step, max(1, round(e*0.04)))
        if e<=2.0:amount=0  # internal sensor-noise tolerance, not an extra GUI parameter
        if amount==0:return 'Target reached / holding',None
        direction=1 if error>0 else -1
        new=max(1000,min(self.max_pwm,self.pwm+direction*amount))
        if new==self.pwm:return ('PWM CEILING — motor continues' if direction>0 else 'Minimum PWM — motor continues'),None
        self.pwm=new;self.last_change=now;self.last_eval=now
        return ('Increasing PWM' if direction>0 else 'Reducing PWM'),new
