"""D's revised route decision and exclusive latch under the common B transport/plant."""
import json
from pathlib import Path

from experiments.final_routes import Reservation, V
from .track_d.reservation import Reservation as DLatch
from .track_d.progress_policy import ProgressPolicy as DProgress

MODEL = json.loads((Path(__file__).parent / "track_d/model.json").read_text())["common25"]


class Exclusive(Reservation):
    def __init__(self, scene, world):
        super().__init__(scene, world)
        self.original = DLatch()
        self.fresh = [-1]*4
        self.clear = [False]*4
        self.latest = [-1]*4

    def observe(self, i, seq, lower):
        if seq > self.latest[i]:
            self.latest[i] = seq
            self.fresh[i] = seq
            self.clear[i] = lower >= self.w.exit_mm[i] + 45
            self.confirmed[i] = max(self.confirmed[i], lower)

    def step(self, tick, low, high, kernel, lead=None):
        requests = [i for i in range(4) if high[i]+300 >= self.w.bay_mm[i]]
        original = self.original
        old = original.holder

        def admit(i):
            lower, upper = self.footprint(low, high)
            cap = self.w.exit_mm[i]+60
            return -1 if self.w.safety.authorize(i, lower, upper, cap, cap) == cap else 4

        original.tick(tick, requests, self.clear, self.fresh, admit, 20)
        self.fresh = [-1]*4
        if old != original.holder and original.holder >= 0:
            original.last_observation = self.latest[original.holder]
        self.active_owners = [original.holder] if original.holder >= 0 else []
        self.status = ["done" if i in original.done else "active" if i == original.holder
                       else "waiting" if i in original.queue else "idle" for i in range(4)]
        self.exit_count = [original.streak if i == original.holder else 0 for i in range(4)]
        for i, request in original.requested.items():
            self.requested[i] = request
            self.wait[i] = max(self.wait[i], tick-request) if i in original.queue else self.wait[i]
        if old >= 0 and old in original.done:
            self.last_exit, self.last_exit_group = tick, old
        self.peak_concurrent = max(self.peak_concurrent, len(self.active_owners))


class DPort:
    """Actual revised D queue objective, D exclusive reservation and common radio."""
    reservation = Exclusive

    def __init__(self):
        self.queues = [0]*4
        self.original = DProgress("robust", MODEL, True)

    def compound(self, w):
        return self.original.plan({})["reservation"]

    def choose(self, now, tick, active, attempted, streams, token, target, values, reserve):
        ages = [tick-s.success_tick for s in streams]
        self.queues = [min(1024,max(0,q+min(31,a)-6)) for q,a in zip(self.queues,ages)]
        windows = [s.reachable(tick) for s in streams]
        contenders = [i for i in range(4) if active[i]]
        paths = token.w.paths
        context = dict(p=[round(streams[i].prob*100) for i in contenders],
                       lower=[windows[i][0] for i in contenders], upper=[windows[i][1] for i in contenders],
                       entries=[token.w.bay_mm[i] for i in contenders], exits=[token.w.exit_mm[i] for i in contenders],
                       lengths=[paths[i].last_mm for i in contenders], ages=[ages[i] for i in contenders],
                       local_age=[ages[i] for i in contenders], queues=[self.queues[i] for i in contenders],
                       blocking=[-1 if token.owner < 0 or i == token.owner or token.owner not in contenders
                                 else contenders.index(token.owner) for i in contenders], vmax=int(V*1000))
        return contenders[self.original.grant(context)]

    def permit_copy(self, old, now, remaining_active):
        return False
