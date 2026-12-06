"""Timestamped cumulative volume from measured plate displacement (SI units)."""
from bisect import bisect_right
from collections import deque
import math


class StampedVolumeHistory:
    def __init__(self, area, stroke, max_speed=0.005, timeout=0.5, capacity=5000):
        if not all(math.isfinite(x) and x > 0
                   for x in (area, stroke, max_speed, timeout)) or capacity < 2:
            raise ValueError('Invalid volume-history settings')
        self.area, self.stroke = area, stroke
        self.max_speed, self.timeout = max_speed, timeout
        self.samples = deque(maxlen=capacity)
        self.previous = None
        self.total = 0.0
        self.generation = 0

    def reset(self):
        self.samples.clear()
        self.previous = None
        self.generation += 1

    def append(self, stamp, position, enabled=True):
        if not (math.isfinite(stamp) and math.isfinite(position)):
            return False
        # Small contact/solver error at a travel stop is not an extrusion.
        if position < -1e-5 or position > self.stroke+1e-5:
            self.reset()
            return False
        position = min(self.stroke, max(0.0, position))
        if self.previous is not None:
            previous_stamp, previous_position = self.previous
            dt = stamp-previous_stamp
            if dt == 0:
                return False
            if dt < 0:
                # Clock reset or reordered stream: start a fresh history.
                self.reset()
            elif dt > self.timeout:
                self.reset()
            elif abs(position-previous_position) > self.max_speed*dt*1.1+1e-8:
                self.reset()
            elif enabled:
                self.total += max(0.0, position-previous_position)*self.area
        self.previous = (stamp, position)
        self.samples.append((stamp, self.total))
        return True

    def at(self, stamp):
        """Interpolate cumulative volume; never extrapolate missing data."""
        if not self.samples:
            return None
        samples = list(self.samples)
        if stamp < samples[0][0]-1e-9 or stamp > samples[-1][0]+1e-9:
            return None
        index = bisect_right(samples, (stamp, math.inf))-1
        if index < 0:
            return samples[0][1]
        if index >= len(samples)-1:
            return samples[-1][1]
        t0, v0 = samples[index]
        t1, v1 = samples[index+1]
        return v0+(v1-v0)*(stamp-t0)/(t1-t0)
