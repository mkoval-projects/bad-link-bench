"""Containers that stay small however long a test runs."""
import threading
from collections import deque
from itertools import islice, takewhile


class Stream:
    """The newest items of an endless flow. Each reader keeps its own position."""

    def __init__(self, keep=20_000):
        self.items = deque(maxlen=keep)
        self.total = 0
        self.lock = threading.Lock()

    def append(self, item):
        with self.lock:
            self.items.append(item)
            self.total += 1

    def since(self, position):
        """(items after this position, how many were already dropped, new position)"""
        with self.lock:
            wanted = self.total - position
            new = list(islice(reversed(self.items), wanted))[::-1]
            return new, wanted - len(new), self.total

    def newer(self, t, time_of):
        """(items from time t on, new position). Items must be in time order."""
        with self.lock:
            return list(takewhile(lambda i: time_of(i) >= t, reversed(self.items)))[::-1], self.total


class Buckets:
    """A curve of at most `limit` items. When it is full, neighbours are merged,
    so a short test keeps every item and a 7-day test keeps the outline."""

    def __init__(self, limit, merge):
        self.limit, self.merge = limit - limit % 2, merge
        self.items, self.size, self.filled = [], 1, 1

    def add(self, item):
        if self.items and self.filled < self.size:
            self.items[-1] = self.merge(self.items[-1], item)
            self.filled += 1
            return
        if len(self.items) >= self.limit:
            self.items = [self.merge(a, b) for a, b in zip(self.items[::2], self.items[1::2])]
            self.size *= 2
        self.items.append(item)
        self.filled = 1


class Curve(Buckets):
    """Samples (time, distance, ...). Merging keeps the first and the farthest one."""

    def __init__(self, limit=1500):
        super().__init__(limit, lambda a, b: (a[0], max(a[1], b[1], key=lambda s: s[1])))

    def sample(self, *sample):
        self.add((sample, sample))

    def points(self):
        return sorted({s for pair in list(self.items) for s in pair}, key=lambda s: s[0])


def beat_buckets(limit=600):
    """Heartbeats as (time of the first, how many were sent, how many were lost)."""
    return Buckets(limit, lambda a, b: (a[0], a[1] + b[1], a[2] + b[2]))
