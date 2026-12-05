"""Pure input interlock; no ROS or hardware access."""


class ArmingGate:
    def __init__(self, require_deadman=False, gate_until_first_a=True):
        self.require_deadman = require_deadman
        self.gate_until_first_a = gate_until_first_a
        self.generation = None
        self.armed = False
        self.estop = False
        self.neutral_seen = False
        self.previous_a = False

    def update(self, ready, generation, a, b, neutral):
        a, b = bool(a), bool(b)
        if not ready or generation != self.generation:
            self.generation = generation
            self.armed = False
            self.neutral_seen = False
            self.previous_a = a
            return False
        rising_a = a and not self.previous_a
        self.previous_a = a
        if b:
            self.estop = True
            self.armed = False
            self.neutral_seen = False
            return False
        if neutral and not a:
            self.neutral_seen = True
        if not self.armed:
            if self.neutral_seen and neutral and rising_a:
                self.armed = True
                self.estop = False
                return False  # The arming edge itself always sends a stop.
            if (not self.gate_until_first_a and not self.require_deadman
                    and not self.estop and self.neutral_seen):
                self.armed = True
            else:
                return False
        return not self.estop and (a or not self.require_deadman)
