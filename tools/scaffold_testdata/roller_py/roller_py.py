"""RollerPy: drives a roller with a piece sensor using RollerWithSensor.

Reports what it did on /roller_py/state. Producers write lanes
/roller_py/target/<source> with talos.TargetLane; the policy comes from
[robot.targets] or the subsystem's [targets].

Configured by the subsystem file: the motor [motors.roller_py], the piece sensor
[digital_inputs.roller_py_sensor], and the parameter table [roller_py] (keys and
units in talOS/mechanisms/roller_with_sensor.h).
"""

import talos
from roller_py import topics
from roller_py.RollerPyCommand import RollerPyCommand
from roller_py.RollerPyPhase import RollerPyPhase
from roller_py.RollerPyState import RollerPyState
from roller_py.RollerPyTarget import RollerPyTarget
from talos.mechanisms import RollerCommand, RollerPhase, RollerWithSensor

COMMAND_MAP = {
    RollerPyCommand.IDLE: RollerCommand.IDLE,
    RollerPyCommand.INTAKE: RollerCommand.INTAKE,
    RollerPyCommand.EJECT: RollerCommand.EJECT,
    RollerPyCommand.FEED: RollerCommand.FEED,
}

PHASE_MAP = {
    RollerPhase.IDLE: RollerPyPhase.IDLE,
    RollerPhase.INTAKING: RollerPyPhase.INTAKING,
    RollerPhase.HOLDING: RollerPyPhase.HOLDING,
    RollerPhase.EJECTING: RollerPyPhase.EJECTING,
    RollerPhase.FEEDING: RollerPyPhase.FEEDING,
}


class RollerPy:
    def __init__(self, node):
        self.roller = RollerWithSensor(node, "roller_py")
        self.target = talos.Target(node, RollerPyTarget)
        self.state = node.publish(RollerPyState, topics.STATE)

    def update(self):
        # The mechanism drives only on this tick's request. Without a live
        # target (disabled, stale, released, another mode's lane) stop(): the
        # motor goes neutral rather than holding an old command.
        t = self.target.get()
        if t is not None:
            self.roller.set_goal(
                COMMAND_MAP.get(t.command, RollerCommand.IDLE))
        else:
            self.roller.stop()
        self.roller.update()
        r = self.roller
        self.state.send(enabled=r.driving, piece_present=r.has_piece,
                        sensor_connected=r.sensor_connected,
                        phase=PHASE_MAP.get(r.phase, RollerPyPhase.IDLE),
                        output_v=r.output_v)
