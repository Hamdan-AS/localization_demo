from collections import deque


class BoundedQueue:
    """Time-ordered queue that drops duplicate, stale, and excess samples."""

    def __init__(self, max_size: int, max_age_sec: float):
        self._items = deque()
        self._set_limits(max_size, max_age_sec)

    def _set_limits(self, max_size, max_age_sec):
        if max_size < 1 or max_age_sec < 0.0:
            raise ValueError("queue bounds must be positive")
        self.max_size = max_size
        self.max_age_sec = max_age_sec

    def push(self, item, now_sec: float):
        if any(x.stamp_sec == item.stamp_sec for x in self._items):
            return False
        index = len(self._items)
        while index > 0 and item.stamp_sec < self._items[index - 1].stamp_sec:
            index -= 1
        self._items.insert(index, item)
        self._trim(now_sec)
        return True

    def update_limits(self, max_size, max_age_sec, now_sec):
        self._set_limits(max_size, max_age_sec)
        self._trim(now_sec)

    def _trim(self, now_sec):
        self.evict_stale(now_sec)
        while len(self._items) > self.max_size:
            self._items.popleft()

    def evict_stale(self, now_sec: float):
        while self._items and now_sec - self._items[0].stamp_sec > self.max_age_sec:
            self._items.popleft()

    def popleft(self):
        return self._items.popleft()

    def peekleft(self):
        return self._items[0]

    def clear(self):
        self._items.clear()

    def __iter__(self):
        return iter(self._items)

    def __len__(self):
        return len(self._items)

    @property
    def empty(self):
        return not self._items
