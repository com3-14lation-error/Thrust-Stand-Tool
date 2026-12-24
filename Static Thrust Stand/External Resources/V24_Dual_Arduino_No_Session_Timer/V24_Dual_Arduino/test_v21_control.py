from auto_thrust import ThrustController
c=ThrustController(500,1600,50,100,900)
c.begin(0)
assert c.update(0,0,1000)[1]>1000
c.pwm=1600;c.last_change=0
status,pwm=c.update(2,0,1600)
assert pwm is None and 'CEILING' in status
c.set_target(300)
c.pwm=1300;c.last_change=0;c.filtered=700
status,pwm=c.update(3,700,1300)
assert pwm is not None and pwm<1300
assert c.safety(3,700,1300) is None
assert 'EMERGENCY' in c.safety(3,901,1300)
print('PASS: ramp, PWM ceiling without stop, target change/reduction, emergency trip')
