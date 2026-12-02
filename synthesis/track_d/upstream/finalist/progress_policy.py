"""Follow-up service policy. Inputs are the same causal certificate fields for every arm."""
from native.reference import schedule


def outcome_fields(row):
    """Drop the old lead's offline ticket labels, retaining terminal-brake telemetry."""
    return {k:v for k,v in row.items() if k.startswith("post_cap_") or not k.startswith(("pre_","post_"))}


class ProgressPolicy:
    def __init__(self, mode, model, reserved, weight=12, switch="empirical"):
        self.mode = mode
        self.model = model
        self.reserved = reserved
        self.weight = weight
        self.switch = switch

    def plan(self, context):
        # Grant value prices service gaps. Region requests always use the same
        # physical lookahead and do not let a far-away request monopolize an exit.
        return {"reservation": self.reserved, "lead_ms": 0}

    def grant(self, c):
        mode = self.mode
        if mode == "switch":
            mode = self.switch if c["probe_bad"] else "fixed"
        if mode == "fifo":
            return min(range(len(c["p"])),key=lambda i:(c["last_slot"][i],i))
        horizon = min(2000, self.model.get("robust" if mode=="score" else mode,0))
        gains, services = [], []
        for i, (lo,hi) in enumerate(zip(c["lower"],c["upper"])):
            # Congestion evidence from last tick's certified extensions. A
            # waiting peer benefits from service to its blocker as well as itself.
            demand = c["blocking"].count(i) + int(c["blocking"][i]>=0)
            age = min(c["ages"][i],c["local_age"][i])
            width = int(max(0,hi-lo))
            until_gate = int(max(0,c["entries"][i]-hi))
            if hi >= c["entries"][i]:
                until_gate = int(max(0,c["exits"][i]-hi))
            horizon_mm = (horizon*c["vmax"])//1000
            excess = max(0,horizon_mm-until_gate)
            if lo>c["exits"][i] and not demand:
                excess=0
            if lo>=c["lengths"][i]-12:
                gains.append(0)
                services.append(0)
                continue
            # A more recent local observation already pays for this reduction.
            service = (c["p"][i]*min(127,age+1)+50)//100
            loss = width + (1+demand)*min(horizon_mm,excess) + 16*(1+demand)
            services.append(service)
            gains.append(service*loss)
        queues = [0]*len(gains) if mode=="score" else c["queues"]
        return schedule(queues,gains,services,self.weight)
