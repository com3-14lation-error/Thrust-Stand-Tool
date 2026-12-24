"""V24 regression: no session-duration trip, other protections remain."""
from auto_thrust import ThrustController
c=ThrustController(500,1600,5,100,900)
c.begin(0)
assert c.safety(100000,0,1000) is None  # no automatic time-based stop
assert c.update(100000,0,1000)[1] is not None
assert c.safety(100000,901,c.pwm) .startswith('EMERGENCY')
assert c.safety(100000,0,1601) == 'Applied PWM outside configured limit'
print('PASS: unlimited session / emergency trip / PWM ceiling')
