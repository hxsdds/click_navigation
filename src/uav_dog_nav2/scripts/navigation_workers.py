"""Bounded background work for the simulation navigation node."""

from collections import Counter, defaultdict, deque
from contextlib import contextmanager
import math
import threading
import time


class Timing:
    def __init__(self):
        self.lock = threading.Lock()
        self.samples = defaultdict(lambda: deque(maxlen=4096))
        self.maxima = {}
        self.counts = Counter()

    def observe(self, name, seconds):
        with self.lock:
            self.samples[name].append(seconds)
            self.maxima[name] = max(seconds, self.maxima.get(name, 0.))

    def count(self, name):
        with self.lock:
            self.counts[name] += 1

    @contextmanager
    def measure_lock(self, lock, name):
        requested = time.monotonic()
        try:
            with lock:
                acquired = time.monotonic()
                try:
                    yield
                finally:
                    released = time.monotonic()
        finally:
            self.observe(name + "_wait", acquired - requested)
            self.observe(name + "_held", released - acquired)

    def snapshot(self):
        with self.lock:
            samples = {name: list(values) for name, values in self.samples.items()}
            maxima, counts = dict(self.maxima), dict(self.counts)
        timing = {}
        for name, values in samples.items():
            values.sort()
            timing[name] = {"samples": len(values), "p50_s": values[(len(values) - 1) // 2],
                            "p99_s": values[math.ceil(.99 * len(values)) - 1], "max_s": maxima[name]}
        return {"timing": timing, "counts": counts}


class LatestFrame:
    """Keep one waiting frame, ordered by the sensor's capture time."""

    def __init__(self):
        self.condition = threading.Condition()
        self.frame = None
        self.closed = False

    def put(self, frame):
        with self.condition:
            if self.closed or (self.frame is not None and frame[0] <= self.frame[0]):
                return "sensor_discarded"
            replaced = self.frame is not None
            self.frame = frame
            self.condition.notify()
            return "sensor_replaced" if replaced else None

    def take(self):
        with self.condition:
            self.condition.wait_for(lambda: self.frame is not None or self.closed)
            frame, self.frame = self.frame, None
            return frame

    def close(self):
        with self.condition:
            self.closed = True
            self.frame = None
            self.condition.notify_all()
