import unittest
from auto_thrust import ThrustController, adaptive_step, feedback_fault
class TestController(unittest.TestCase):
 def controller(self):
  c=ThrustController(100,250,1200,10,30);c.begin(0);return c
 def test_increase_hold_decrease(self):
  c=self.controller();_,p=c.update(.4,0,1000);self.assertGreater(p,1000)
  current=p
  for i in range(1,20):
   action,p=c.update(.4+i*.1,100,current)
   if p is not None:current=p
  self.assertEqual(action,'HOLDING within deadband')
  before=current;decreased=False
  for i in range(1,15):
   action,p=c.update(2.4+i*.1,160,current)
   if p is not None:
    decreased |= p<current;current=p
  self.assertTrue(decreased);self.assertLess(current,before)
 def test_bad_settings(self):
  for args in [(100,100,1200,10,20),(100,250,2000,10,20),(float('nan'),250,1200,10,20)]:
   with self.assertRaises(ValueError):ThrustController(*args)
 def test_limits(self):
  c=self.controller();self.assertTrue(c.safety(1,251,1000));self.assertTrue(c.safety(1,-25,1000));self.assertTrue(c.safety(31,0,1000));self.assertTrue(c.safety(1,0,1201))
 def test_ack_timeout(self):
  c=self.controller();c.update(.4,0,1000);self.assertIsNone(c.safety(.5,0,1000));self.assertTrue(c.safety(1.2,0,1000))
 def test_pwm_ceiling(self):
  c=self.controller();c.pwm=1200;c.update(1,0,1200);self.assertTrue(c.safety(3.1,0,1200))
 def test_zero_thrust_startup_passes_1045(self):
  c=ThrustController(500,600,1600,10,300,3,4,.5,'Adaptive',soft_limit=550);c.begin(0);applied=1000
  for i in range(1,41):
   now=i*.5;self.assertIsNone(c.safety(now,-.1,applied));_,p=c.update(now,-.1,applied)
   if p is not None:applied=p
  self.assertEqual(applied,1120)
 def test_zero_feedback_still_bounded_by_ceiling(self):
  c=ThrustController(500,600,1100,10,300,3,4,.5,'Adaptive',soft_limit=550);c.begin(0);applied=1000
  for i in range(1,35):
   now=i*.5;self.assertIsNone(c.safety(now,0,applied));_,p=c.update(now,0,applied)
   if p is not None:applied=p
  self.assertEqual(applied,1100);c.update(18,0,applied);self.assertIn('ceiling',c.safety(20.1,0,applied))
 def test_hold_duration(self):
  c=ThrustController(500,600,1300,10,300);c.begin(0)
  self.assertIsNone(c.safety(20,500,1000));self.assertEqual(c.safety(300,500,1000),'Run time limit')
 def test_live_target(self):
  c=ThrustController(500,700,1300,10,300);c.begin(0);c.set_target(550);self.assertEqual(c.target,550)
  with self.assertRaises(ValueError):c.set_target(700)
  self.assertEqual(c.target,550);self.assertEqual(c.start,0)
 def test_step_caps_and_interval(self):
  c=ThrustController(500,800,1300,10,300,3,4,.5);c.begin(0)
  self.assertIsNone(c.update(.2,0,1000)[1]);self.assertEqual(c.update(.5,0,1000)[1],1003)
  c.filtered=700;self.assertEqual(c.update(1,700,1003)[1],1000)
 def test_pid_direction_and_cap(self):
  c=ThrustController(500,800,1300,10,300,3,4,.25,'PID',.04,.01,0);c.begin(0)
  self.assertEqual(c.update(.3,0,1000)[1],1003)
  c.filtered=700;c.set_target(500);self.assertEqual(c.update(.6,700,1003)[1],1000)
 def test_pid_invalid(self):
  with self.assertRaises(ValueError):ThrustController(500,800,1300,10,300,3,4,.25,'PID',0,0,0)
 def test_adaptive_bands(self):
  self.assertEqual([adaptive_step(x) for x in (250,150,75,25,-75)],[5,3,2,1,2])
 def test_adaptive_raw_guard(self):
  c=ThrustController(500,600,1200,10,300,3,4,.5,'Adaptive');c.begin(0);c.filtered=400;c.pwm=1100
  self.assertIsNone(c.update(.5,515,1100)[1])
 def test_adaptive_near_target(self):
  c=ThrustController(500,600,1200,10,300,3,4,.5,'Adaptive');c.begin(0);c.filtered=475;c.pwm=1100
  self.assertEqual(c.update(.5,475,1100)[1],1101)
 def test_fault_details(self):
  self.assertIn('612.0',feedback_fault(612,600,10));self.assertIn('polarity',feedback_fault(-25,600,10));self.assertIn('Invalid',feedback_fault(float('nan'),600,10));self.assertIsNone(feedback_fault(586.8,600,10))
 def test_soft_priority_all_modes(self):
  for mode in ('Adaptive','Step','PID'):
   c=ThrustController(500,600,1600,10,300,3,4,.5,mode,soft_limit=550);c.begin(0);c.pwm=1140;c.filtered=400
   self.assertIsNone(c.safety(.5,551,1140));self.assertEqual(c.update(.5,551,1140),('SOFT LIMIT: reducing PWM',1136))
   self.assertIn('Over-thrust',c.safety(.6,600,1136))
 def test_soft_latch_and_ack(self):
  c=ThrustController(500,600,1600,10,300,3,4,.5,soft_limit=550);c.begin(0);c.pwm=1140;c.observe(560)
  self.assertIsNone(c.update(.2,450,1140)[1]);self.assertIsNone(c.update(.5,450,1139)[1]);self.assertEqual(c.update(.6,450,1140)[1],1136)
 def test_soft_validation(self):
  for soft in (500,510,600,float('nan')):
   with self.assertRaises(ValueError):ThrustController(500,600,1600,10,300,soft_limit=soft)
  c=ThrustController(500,600,1600,10,300,soft_limit=550);c.begin(0)
  with self.assertRaises(ValueError):c.set_target(540)
 def test_1600_ceiling(self):
  c=ThrustController(500,600,1600,10,300,3,4,.5,soft_limit=550);c.begin(0);c.pwm=1599
  self.assertEqual(c.update(.5,100,1599)[1],1600);self.assertIsNone(c.update(1,100,1600)[1]);self.assertIn('ceiling',c.safety(3.1,100,1600))
if __name__=='__main__':unittest.main()
