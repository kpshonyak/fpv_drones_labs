"""Журнал місії у CSV (FR-13): траєкторія, побудовані шляхи, події."""
from __future__ import annotations

import csv
import os
import time
from typing import Optional, Sequence, Tuple


class MissionRecorder:
    def __init__(self, results_dir: str, experiment_id: str) -> None:
        os.makedirs(results_dir, exist_ok=True)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        prefix = os.path.join(results_dir, f'{experiment_id}_{stamp}')
        self.prefix = prefix
        self._t0 = time.monotonic()
        self._traj = self._open(prefix + '_trajectory.csv',
                                ['t', 'x', 'y', 'z', 'state', 'target_index', 'min_distance'])
        self._paths = self._open(prefix + '_paths.csv',
                                 ['plan_id', 'reason', 'target_index', 'seq', 'x', 'y'])
        self._events = self._open(prefix + '_events.csv', ['t', 'event', 'details'])
        self._plan_id = 0
        self.closed = False

    @staticmethod
    def _open(path: str, header):
        f = open(path, 'w', newline='', encoding='utf-8')
        w = csv.writer(f)
        w.writerow(header)
        return f, w

    def _t(self) -> str:
        return f'{time.monotonic() - self._t0:.2f}'

    def trajectory(self, x: float, y: float, z: float, state: str,
                   target_index: int, min_distance: Optional[float]) -> None:
        if self.closed:
            return
        d = '' if min_distance is None else f'{min_distance:.3f}'
        self._traj[1].writerow([self._t(), f'{x:.3f}', f'{y:.3f}', f'{z:.3f}',
                                state, target_index, d])

    def path(self, reason: str, target_index: int, points: Sequence[Tuple[float, float]]) -> None:
        if self.closed:
            return
        self._plan_id += 1
        for i, (x, y) in enumerate(points):
            self._paths[1].writerow([self._plan_id, reason, target_index, i,
                                     f'{x:.3f}', f'{y:.3f}'])

    def event(self, event: str, details: str = '') -> None:
        if self.closed:
            return
        self._events[1].writerow([self._t(), event, details])
        self._events[0].flush()

    def close(self) -> None:
        if self.closed:
            return
        self.closed = True
        for f, _ in (self._traj, self._paths, self._events):
            f.close()
