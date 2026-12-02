"""Track D common-plant gap estimator. Units at the API are 40 ms ticks."""
from collections import deque
from .navigation import DT, MAX_DELAY


class TailLead:
    """D's corrected rank and upper-quarter empirical CVaR plus 4 rho.

    The reference stores positive residuals against a four-grant cycle. Rho is
    4 ms and delivered gaps are capped at the registered 14-tick design limit.
    This transfers D's estimator to the reservation planner, with the lead
    rounded upward to a whole slot. The radio scheduler belongs to Track B.
    """
    def __init__(self, n):
        self.samples = [deque(maxlen=16) for _ in range(n)]
        self.lead = [MAX_DELAY] * n
        self.slot_ms = round(DT * 1000)
        self.base = n * self.slot_ms

    def delivery(self, link, elapsed_ticks):
        capped = self.slot_ms * min(MAX_DELAY, elapsed_ticks)
        scores = self.samples[link]
        scores.append(max(0, capped - self.base))
        desc = sorted(scores, reverse=True)
        n = len(desc)
        rank = (3*(n+1)+3)//4
        if rank > n:
            self.lead[link] = MAX_DELAY
            return
        whole, partial = divmod(n, 4)
        mass = 4*sum(desc[:whole]) + partial*desc[whole]
        dro = (mass+n-1)//n + 16
        bound_ms = self.base + max(dro, desc[n-rank])
        self.lead[link] = min(MAX_DELAY, (bound_ms+self.slot_ms-1)//self.slot_ms)


class TrackDService:
    """v=8 virtual-queue scheduler from Track D's public common-plant adapter."""
    def __init__(self, n):
        self.slot_ms = round(DT * 1000)
        self.queues = [0] * n
        self.costs = [0] * n

    def grant(self, samples, ages_s, last_success, prob, clearance_m, eligible=None):
        import math
        age_ms = [self.slot_ms + round(1000*age) for age in ages_s]
        progress = [round(p*age*(.20+math.hypot(vx,vy)))
                    for p,age,(_,_,vx,vy) in zip(prob,age_ms,samples)]
        self.costs = [min(60,max(1,round(age/(15*(.25+max(0.,gap))))))
                      for age,gap in zip(age_ms,clearance_m)]
        expected_service = [round(p*c) for p,c in zip(prob,self.costs)]
        candidates = range(len(samples)) if eligible is None else (i for i, flag in enumerate(eligible) if flag)
        return max(candidates,key=lambda i:8*progress[i]+self.queues[i]*expected_service[i])

    def feedback(self, chosen, ok):
        for i,cost in enumerate(self.costs):
            self.queues[i] = max(0,self.queues[i]+(0 if i==chosen and ok else cost)-6)
