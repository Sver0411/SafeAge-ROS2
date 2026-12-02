"""Delayed one-sided conformal forecasts of capped inter-delivery times in ticks."""

from collections import deque
from dataclasses import dataclass
import math


def _positive_integer(value, name):
    if not isinstance(value, int) or isinstance(value, bool) or value < 1:
        raise ValueError(f"{name} must be a positive integer")


def rank_upper(scores, level, overflow):
    """One-sided corrected empirical quantile. Scores must be in [1, overflow]."""
    if level <= 0 or not scores:
        return overflow
    rank = max(1, math.ceil((len(scores) + 1) * (1.0 - level)))
    if rank > len(scores):
        return overflow
    return sorted(scores)[rank - 1]


@dataclass(frozen=True, eq=False)
class Ticket:
    """A forecast fixed at issuance. An overflow upper includes the timeout class."""

    tick: int
    upper: int


class DelayedCalibrator:
    """One controller per forecast stream. Call observe exactly once per issued ticket.

    A gap longer than max_delay is labeled max_delay + 1 as soon as this
    many ticks have elapsed. An upper equal to that marker accepts every
    capped label. It gives no finite upper bound on an uncapped gap.
    """

    def __init__(self, alpha, max_delay, *, window=128, step=0.05,
                 initial_upper=None):
        _positive_integer(max_delay, "max_delay")
        _positive_integer(window, "window")
        if not 0 < alpha < 1 or not math.isfinite(step) or step <= 0:
            raise ValueError("alpha must be in (0, 1) and step must be finite and positive")
        self.alpha = alpha
        self.step = step
        self.overflow = max_delay + 1
        self._initial_upper = self.overflow if initial_upper is None else initial_upper
        _positive_integer(self._initial_upper, "initial_upper")
        if self._initial_upper > self.overflow:
            raise ValueError("initial_upper exceeds the overflow marker")
        self.level = alpha
        self._scores = deque(maxlen=window)
        self._pending = set()
        self._last_tick = -1
        self.n_observed = 0
        self.n_misses = 0
        self.peak_pending = 0

    @property
    def pending_count(self):
        return len(self._pending)

    def _advance(self, tick):
        if isinstance(tick, bool) or not isinstance(tick, int) or tick < 0:
            raise ValueError("tick must be a nonnegative integer")
        if tick < self._last_tick:
            raise ValueError("process events in nondecreasing tick order")
        self._last_tick = tick

    def issue(self, tick):
        self._advance(tick)
        if not self._scores and self.level > 0:
            upper = self._initial_upper
        else:
            upper = rank_upper(self._scores, self.level, self.overflow)
        ticket = Ticket(tick, upper)
        self._pending.add(ticket)
        self.peak_pending = max(self.peak_pending, self.pending_count)
        return ticket

    def observe(self, ticket, label, *, tick=None):
        """Resolve an issued ticket with its capped positive integer gap."""
        if ticket not in self._pending:
            raise ValueError("ticket has already resolved or belongs to another stream")
        _positive_integer(label, "label")
        if label > self.overflow:
            raise ValueError("use the explicit overflow marker for a longer gap")
        if tick is not None:
            if tick < ticket.tick + label:
                raise ValueError("gap label is unavailable at this tick")
            self._advance(tick)
        self._pending.remove(ticket)
        missed = label > ticket.upper
        self._scores.append(label)
        self.level = min(1.0, self.level + self.step * (self.alpha - int(missed)))
        self.n_misses += int(missed)
        self.n_observed += 1
        return missed

    def miss_count_bound(self):
        """Finite-prefix theorem bound on misses amongst resolved tickets."""
        return min(self.n_observed, self.alpha * self.n_observed
                   + self.alpha / self.step + (1 - self.alpha) * self.peak_pending)
