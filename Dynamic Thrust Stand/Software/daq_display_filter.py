"""Six-axis display/logging smoothing for device-calculated GSV-8DS values.

This is NOT a sensor calibration matrix and does not alter the DAQ.  Every
sample must be a fresh, valid buffered DAQ frame.  The stateful rolling mean
provides one filtered value per input frame without creating synthetic frames.
"""
from collections import deque
import math

ALLOWED_FILTER_WINDOWS = (1, 5, 10, 20)


class SixAxisMovingAverage:
    def __init__(self, window=10):
        self.set_window(window)

    def set_window(self, window):
        window = int(window)
        if window not in ALLOWED_FILTER_WINDOWS:
            raise ValueError('Filter window must be 1, 5, 10 or 20 fresh frames')
        self.window = window
        self._samples = deque(maxlen=window)
        self._sums = [0.0] * 6

    def push(self, values):
        if len(values) < 6:
            raise ValueError('Six channels required')
        sample = tuple(float(x) for x in values[:6])
        if not all(math.isfinite(v) for v in sample):
            raise ValueError('Non-finite DAQ reading must not enter moving average')
        if len(self._samples) == self.window:
            old = self._samples[0]
            for i in range(6):
                self._sums[i] -= old[i]
        self._samples.append(sample)
        for i in range(6):
            self._sums[i] += sample[i]
        n = len(self._samples)
        return tuple(total/n for total in self._sums)

    @property
    def sample_count(self):
        return len(self._samples)
