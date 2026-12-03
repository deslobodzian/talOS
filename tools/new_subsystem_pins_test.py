"""new_subsystem's RoboRIO pin rule against talOS/hardware/config.h's."""

import os
import subprocess
import unittest

from tools import new_subsystem


class PinRuleTest(unittest.TestCase):

    # REQ-DEV-01: the DIO pin a scaffold picks for a home switch is one config
    # load accepts (REQ-CONTRACT-17): mxp_pwm_shared_dio and MAX_DIO give
    # MxpPwmSharedDio's and kMaxDioChannel's verdicts, read from the C++.
    def test_pin_rule_agrees_with_config_h(self):
        lines = subprocess.run(
            [os.environ["DIO_PIN_VERDICTS"]], capture_output=True, text=True,
            check=True).stdout.splitlines()
        self.assertEqual(lines[0], f"max_dio {new_subsystem.MAX_DIO}")
        verdicts = [tuple(map(int, line.split())) for line in lines[1:]]
        self.assertEqual([pwm for pwm, _ in verdicts], list(range(20)))
        for pwm, dio in verdicts:
            with self.subTest(pwm=pwm):
                shared = new_subsystem.mxp_pwm_shared_dio(pwm)
                self.assertEqual(-1 if shared is None else shared, dio)


if __name__ == "__main__":
    unittest.main()
