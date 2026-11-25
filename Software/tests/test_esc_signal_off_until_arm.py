"""The ESC signal stays off (pin low, no pulses) until the operator arms.

The Arduino can be powered from the battery's 5 V BEC before the PC connects;
an idle pulse from power-up would arm the ESC with nobody at the GUI.
"""
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
FW = (ROOT / '..' / 'Firmware' / 'Pushpak_Motor_Test_Rig' / 'Pushpak_Motor_Test_Rig.ino').read_text(encoding='utf-8')


class EscSignalTests(unittest.TestCase):
    def test_boot_keeps_signal_off(self):
        setup = FW.split('void setup() {', 1)[1].split('void loop() {', 1)[0]
        self.assertIn('escSignalOn = false;', setup)
        self.assertLess(setup.index('escSignalOn = false;'), setup.index('initPWM()'))
        self.assertIn('STATUS:SAFE_BOOT_ESC_SIGNAL_OFF_UNTIL_ARM', setup)

    def test_timer_connects_to_pin_only_when_signal_on(self):
        init = FW.split('void initPWM() {', 1)[1].split('\n}\n', 1)[0]
        self.assertIn('(escSignalOn ? _BV(COM1A1) : 0)', init)
        self.assertIn('digitalWrite(THROTTLE_PIN, LOW)', init)

    def test_signal_rule_follows_arming(self):
        self.assertIn('setEscSignal(timedAction != ACTION_NONE || escArmed);', FW)
        loop = FW.split('void loop() {', 1)[1]
        self.assertLess(loop.index('updateTimedAction();'), loop.index('updateEscSignal();'))
        self.assertLess(loop.index('updateEscSignal();'), loop.index('updateMotor();'))

    def test_signal_off_drives_pin_low(self):
        body = FW.split('void setEscSignal(bool on) {', 1)[1].split('\n}\n', 1)[0]
        self.assertIn('TCCR1A &= ~(_BV(COM1A1) | _BV(COM1A0));', body)
        self.assertIn('digitalWrite(THROTTLE_PIN, LOW);', body)


if __name__ == '__main__':
    unittest.main()
