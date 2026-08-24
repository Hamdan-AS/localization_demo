from collections import Counter, deque
from dataclasses import dataclass
from enum import Enum


class EvictReason(Enum):
    STALE = "stale"
    OVERFLOW = "overflow"
    UNMATCHED = "unmatched"
    LOW_QUALITY = "low_quality"
    DUPLICATE = "duplicate"


@dataclass
class Eviction:
    stamp_sec: float
    reason: EvictReason
    size_bytes: int


class BoundedQueue:
    def __init__(self, max_size: int, max_age_sec: float, reject_duplicates=True):
        if max_size < 1 or max_age_sec < 0.0:
            raise ValueError("queue bounds must be positive")
        self.max_size = max_size
        self.max_age_sec = max_age_sec
        self.reject_duplicates = reject_duplicates
        self._items = deque()
        self._pending_evictions = deque()
        self.eviction_counts = Counter()

    def push(self, item, now_sec: float):
        if self.reject_duplicates and any(x.stamp_sec == item.stamp_sec for x in self._items):
            self._record(item, EvictReason.DUPLICATE)
            return False
        if not self._items or item.stamp_sec >= self._items[-1].stamp_sec:
            self._items.append(item)
        else:
            index = next(i for i, current in enumerate(self._items)
                         if item.stamp_sec < current.stamp_sec)
            self._items.insert(index, item)
        self.evict_stale(now_sec)
        while len(self._items) > self.max_size:
            self._record(self._items.popleft(), EvictReason.OVERFLOW)
        return True

    def evict_stale(self, now_sec: float):
        while self._items and now_sec - self._items[0].stamp_sec > self.max_age_sec:
            self._record(self._items.popleft(), EvictReason.STALE)

    def _record(self, item, reason):
        record = Eviction(item.stamp_sec, reason, getattr(item, "size_bytes", 0))
        self._pending_evictions.append(record)
        self.eviction_counts[reason] += 1

    def drain_evictions(self):
        records = list(self._pending_evictions)
        self._pending_evictions.clear()
        return records

    def update_limits(self, max_size, max_age_sec, now_sec):
        if max_size < 1 or max_age_sec < 0.0:
            raise ValueError("queue bounds must be positive")
        self.max_size = max_size
        self.max_age_sec = max_age_sec
        self.evict_stale(now_sec)
        while len(self._items) > self.max_size:
            self._record(self._items.popleft(), EvictReason.OVERFLOW)

    def popleft(self):
        return self._items.popleft()

    def clear(self, reason=None):
        if reason is None:
            self._items.clear()
            return
        while self._items:
            self._record(self._items.popleft(), reason)

    def peekleft(self):
        return self._items[0]

    def __iter__(self):
        return iter(self._items)

    def __len__(self):
        return len(self._items)

    @property
    def empty(self):
        return not self._items

    @property
    def size_bytes(self):
        return sum(getattr(item, "size_bytes", 0) for item in self._items)
