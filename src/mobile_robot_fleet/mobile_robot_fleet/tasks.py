"""
Taşıma görevleri ve atama.

Görev: pickup istasyonundan yük al, dropoff istasyonuna bırak. Atama basit ve
öngörülebilir: sıradaki en öncelikli görev, pickup'a rota mesafesi en kısa
boştaki robota veriliyor. Bataryası eşiğin altındaki robot görev almıyor,
şarja gönderiliyor.

Yalçın OLGAÇ
"""

import itertools
import time
from dataclasses import dataclass, field

QUEUED, ASSIGNED, TO_PICKUP, LOADING, TO_DROPOFF, UNLOADING, DONE, FAILED, CANCELED = range(9)
STATE_NAMES = ['SIRADA', 'ATANDI', 'ALMAYA GİDİYOR', 'YÜKLENİYOR', 'BIRAKMAYA GİDİYOR',
               'BOŞALTILIYOR', 'TAMAMLANDI', 'BAŞARISIZ', 'İPTAL']
ACTIVE = (ASSIGNED, TO_PICKUP, LOADING, TO_DROPOFF, UNLOADING)


@dataclass
class Task:
    id: str
    pickup: str
    dropoff: str
    priority: int = 0
    state: int = QUEUED
    robot: str = ''
    created: float = field(default_factory=time.time)
    started: float = 0.0
    finished: float = 0.0
    message: str = ''

    @property
    def active(self):
        return self.state in ACTIVE


class TaskBook:
    """Görev listesi ve atama kararı."""

    def __init__(self):
        self.tasks = {}
        self._ids = itertools.count(1)

    def add(self, pickup, dropoff, priority=0):
        task = Task(id=f'G{next(self._ids):04d}', pickup=pickup, dropoff=dropoff,
                    priority=priority)
        self.tasks[task.id] = task
        return task

    def cancel(self, task_id):
        t = self.tasks.get(task_id)
        if t is None or t.state in (DONE, FAILED, CANCELED):
            return False
        t.state = CANCELED
        t.finished = time.time()
        return True

    def queued(self):
        return sorted((t for t in self.tasks.values() if t.state == QUEUED),
                      key=lambda t: (-t.priority, t.created))

    def of_robot(self, robot):
        for t in self.tasks.values():
            if t.robot == robot and t.active:
                return t
        return None

    def choose_robot(self, task, idle_robots, route_cost):
        """
        Görev için robot seçer. idle_robots: [(ad, bulunduğu düğüm)],
        route_cost(düğüm, hedef) -> mesafe ya da None. Uygun robot yoksa None.
        """
        best, best_cost = None, None
        for name, node in idle_robots:
            cost = route_cost(node, task.pickup)
            if cost is None:
                continue
            if best_cost is None or cost < best_cost:
                best, best_cost = name, cost
        return best

    def recent(self, limit=50):
        return sorted(self.tasks.values(), key=lambda t: t.created, reverse=True)[:limit]
