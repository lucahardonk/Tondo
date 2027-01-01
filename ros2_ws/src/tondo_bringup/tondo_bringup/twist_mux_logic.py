"""Hardware-independent command selection for the Tondo velocity mux."""


class TwistMuxLogic:
    """Select commands with priorities: panic > deadman > navigation.

    Times are seconds on a monotonic clock.  While manual mode is enabled,
    navigation commands are deliberately ignored: a stale joystick must stop
    the robot rather than fall back to an old autonomous command. Panic always
    forces a zero command, including while the deadman is held.
    """

    def __init__(self, timeout=0.5):
        if timeout <= 0:
            raise ValueError('timeout must be positive')
        self.timeout = float(timeout)
        self.panic = False
        self.manual = False
        self._joy = None
        self._nav = None
        self._joy_time = None
        self._nav_time = None

    def set_panic(self, enabled):
        enabled = bool(enabled)
        if enabled != self.panic:
            # Discard commands received before or during the panic condition.
            self._joy = None
            self._nav = None
            self._joy_time = None
            self._nav_time = None
        self.panic = enabled

    def set_manual(self, enabled):
        self.manual = bool(enabled)

    def update_joy(self, command, now):
        if self.panic:
            return
        self._joy = tuple(float(value) for value in command)
        self._joy_time = float(now)

    def update_nav(self, command, now):
        if self.panic:
            return
        self._nav = tuple(float(value) for value in command)
        self._nav_time = float(now)

    @staticmethod
    def _fresh(command, timestamp, now, timeout):
        return command is not None and timestamp is not None and now - timestamp <= timeout

    def select(self, now):
        now = float(now)
        if self.panic:
            return (0.0, 0.0)
        if self.manual:
            if self._fresh(self._joy, self._joy_time, now, self.timeout):
                return self._joy
            return (0.0, 0.0)
        if self._fresh(self._nav, self._nav_time, now, self.timeout):
            return self._nav
        return (0.0, 0.0)
