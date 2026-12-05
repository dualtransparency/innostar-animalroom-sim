"""Bounded in-memory UI timings. No per-frame file I/O or hardware access."""
from collections import defaultdict, deque
from contextlib import contextmanager
import time


class FrameTimings:
    def __init__(self, capacity=240):
        self.samples = defaultdict(lambda: deque(maxlen=capacity))
        self.counts = defaultdict(int)

    def add(self, name, seconds):
        self.samples[name].append(max(0., float(seconds)))
        self.counts[name] += 1

    @contextmanager
    def measure(self, name):
        start = time.perf_counter()
        try:
            yield
        finally:
            self.add(name, time.perf_counter()-start)

    def report(self):
        result = {}
        for name, values in self.samples.items():
            rows = sorted(values)
            if rows:
                result[name] = {'count': self.counts[name], 'window_samples': len(rows),
                                'mean_ms': 1000*sum(rows)/len(rows),
                                'p95_ms': 1000*rows[min(len(rows)-1, int(.95*len(rows)))],
                                'max_ms': 1000*rows[-1]}
        return result
