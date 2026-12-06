"""Forward dispensing permission from the existing motor RPM heartbeat."""
import math


class ForwardCommandGate:
    def __init__(self, timeout=0.5):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('Command timeout must be finite and positive')
        self.timeout = timeout
        self.rpm = 0.0
        self.last = None
        self.since = None

    def update(self, rpm, stamp):
        if not (math.isfinite(rpm) and math.isfinite(stamp)):
            self.rpm, self.last, self.since = 0.0, None, None
            return
        continuous = (
            self.rpm > 0 and self.last is not None
            and 0 <= stamp-self.last <= self.timeout
        )
        if rpm > 0:
            if not continuous:
                self.since = stamp
        else:
            self.since = None
        self.rpm, self.last = rpm, stamp

    def allows(self, start, end, now):
        if not all(math.isfinite(t) for t in (start, end, now)):
            return False
        return (
            self.rpm > 0 and self.last is not None and self.since is not None
            and 0 <= now-self.last <= self.timeout
            and self.since <= start <= end <= now+1e-6
            and end-start <= self.timeout
        )
