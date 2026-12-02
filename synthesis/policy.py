"""Causal service selection and commissioning checks for the registered replay."""
from functools import lru_cache

from experiments.final_routes import CELL_MM


@lru_cache(maxsize=128)
def ordered_lane_certificate(w):
    """Certify a directed departure order using the same inflated conflict rows."""
    safety = w.safety
    paths = w.paths
    n = len(paths)
    lengths = [p.last_mm for p in paths]
    empty = [k + 4*CELL_MM for k in lengths]

    def clears(i, j, cell):
        occupied = empty.copy()
        occupied[j] = cell
        return safety.authorize(i, occupied[:i] + [0] + occupied[i+1:], occupied,
                                paths[i].last_mm, paths[i].last_mm) == paths[i].last_mm

    # The route must be statically traversable, including its parked goal.
    if any(safety.authorize(i, empty[:i] + [0] + empty[i+1:], empty, p.last_mm, p.last_mm) != p.last_mm
           for i, p in enumerate(paths)):
        return False
    for i in range(n):
        for j in range(i):
            left, right = paths[i], paths[j]
            # Disjoint full sweeps can run independently.
            occupied = empty.copy()
            lower = empty.copy()
            occupied[j], lower[j], lower[i] = lengths[j], 0, 0
            if safety.authorize(i, lower, occupied, left.last_mm, left.last_mm) == left.last_mm:
                continue
            # Otherwise require a directed, non-overtaking lane topology.
            axis = max(range(2), key=lambda d: abs(left.points[-1][d]-left.points[0][d]))
            direction = 1 if left.points[-1][axis] > left.points[0][axis] else -1

            def directed(p):
                return all(direction*(b[axis]-a[axis]) > abs(b[1-axis]-a[1-axis])
                           for a,b in zip(p.points,p.points[1:]))

            if not directed(left) or not directed(right):
                return False
            leader, follower = sorted((i,j), key=lambda k: direction*paths[k].points[0][axis], reverse=True)
            if (direction*(paths[leader].points[-1][axis]-paths[follower].points[-1][axis]) <= 0
                    or not clears(leader, follower, 0)
                    or not clears(follower, leader, lengths[leader])):
                return False
    return True


class Service:
    """One slot, fresh renewal and exit attempts before discretionary copies."""
    def __init__(self, *, scope=True, fifo=False):
        self.scope = scope
        self.fifo = fifo
        self.mandatory = False

    def compound(self, w):
        return not self.scope or not ordered_lane_certificate(w)

    def choose(self, now, tick, active, attempted, streams, token, target, values, reserve):
        eligible = [i for i, use in enumerate(active) if use]
        if self.fifo:
            self.mandatory = False
            return min(eligible, key=lambda i: (attempted[i], i))

        def deadline(i):
            s = streams[i]
            if reserve and token.group_of[i] in token.active_owners and token.exit_count[i] == 1:
                return attempted[i] + 4
            # An attempt alone earns four slots of backoff. A causal ACK
            # extends the renewal job only for the authority it identifies.
            confirmed = s.confirmed_install_tick + 12
            return max(attempted[i] + 4, min(attempted[i] + 8, confirmed))

        actor = min(eligible, key=lambda i: (deadline(i), attempted[i], i))
        self.mandatory = deadline(actor) <= tick
        if self.mandatory:
            return actor

        def progress(i):
            s = streams[i]
            remaining = max(0, token.w.paths[i].last_mm - s.progress)
            available = max(0, target[i] - s.progress)
            # Favor a usable approach and the fleet's longest unfinished
            # route. No hidden receipt, pending ACK, or tape outcome is used.
            return (s.prob * (values[i] + min(available, 600) * remaining / 9000),
                    -attempted[i], -i)

        return max(eligible, key=progress)

    def permit_copy(self, old, now, remaining_active):
        # Discretionary retries expire as scheduler inputs before the lease.
        return not self.mandatory and now-old.t0 <= 2*40_000_000 and remaining_active == 1
