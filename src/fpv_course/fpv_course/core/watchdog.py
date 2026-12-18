"""Контроль свіжості даних (FR-12, розділ 8.5): одометрія, LiDAR, карта, статус."""
from __future__ import annotations

from typing import Dict, Iterable, List, Optional


class DataWatchdog:
    def __init__(self, names: Iterable[str], timeout: float) -> None:
        if timeout <= 0:
            raise ValueError('timeout must be positive')
        self.timeout = timeout
        self._last: Dict[str, Optional[float]] = {n: None for n in names}

    def update(self, name: str, now: float) -> None:
        if name not in self._last:
            raise KeyError(name)
        self._last[name] = now

    def stale(self, now: float) -> List[str]:
        """Імена джерел, від яких ще не було даних або дані застаріли."""
        return [n for n, t in self._last.items() if t is None or now - t > self.timeout]

    def all_fresh(self, now: float) -> bool:
        return not self.stale(now)
