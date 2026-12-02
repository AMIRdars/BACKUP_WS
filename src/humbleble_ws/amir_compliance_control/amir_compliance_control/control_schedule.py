"""Source-clock scheduling of control work; sensor/safety callbacks stay live."""
import math


class ControlSchedule:
    def __init__(self, rate_hz):
        if rate_hz not in (50., 100.):
            raise ValueError('supported follower control rates are 50 or 100 Hz')
        self.rate_hz = float(rate_hz)
        self.period_ns = round(1e9 / rate_hz)
        self.next_ns = None

    def reset(self, stamp):
        if not math.isfinite(stamp):
            raise ValueError('nonfinite control source time')
        self.next_ns = round(stamp * 1e9) + self.period_ns

    def due(self, stamp, previous):
        if not all(math.isfinite(t) for t in (stamp, previous)):
            raise ValueError('nonfinite control source time')
        dt = stamp - previous
        if dt < -1e-9 or dt > .05 + 1e-9:
            raise ValueError('ARM_ONLY control source dt outside (0, 0.05] s')
        if dt <= 0:
            return False
        if self.rate_hz == 100.:
            return True  # preserve every original positive F/T stamp (8/12 ms)
        now = round(stamp * 1e9)
        if self.next_ns is None:
            self.reset(previous)
        if now < self.next_ns:
            return False
        self.next_ns += ((now - self.next_ns) // self.period_ns + 1) * self.period_ns
        return True
