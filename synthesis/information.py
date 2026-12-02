"""Exact probabilities on a charged, codec-checked two-world experiment."""
from dataclasses import replace
from fractions import Fraction as F
from itertools import product

from native.protocol import Frame, LeaseReceiver, PROBE, STATE, COMMAND, FRAME_BYTES, MAX_LEASE_NS
from native.final_kernel import Kernel

SLOT = 40_000_000


def codec(frame):
    return Frame.decode(frame.encode())


def run_trial(n, k, hidden, hazard, revealed, delivery, arm, gamble):
    receivers = [LeaseReceiver(i) for i in range(n)]
    attempts, retry, observed = 0, None, hazard if revealed else None
    for j in range(k):
        actor = retry.robot if retry else j
        now = (j+1)*SLOT
        if retry:
            state = retry
        else:
            probe=codec(Frame(PROBE,actor,1,1,j+1,t0=now-2,flags=1))
            state=codec(replace(probe,kind=STATE,s1=now-1,s2=now,
                                ax=(1 if hazard else -1) if actor==hidden else 0))
        # Replayed packets carry the original sample, and still pay for the slot.
        assert receivers[actor].offer(codec(state),now)
        attempts+=1
        if delivery[j]:
            if state.ax:
                observed=state.ax>0
        retry=state if arm=="retry" and not delivery[j] and retry is None else None
    move = not observed if observed is not None else gamble
    # Fair common terminal commitment has a separately charged slot, the same
    # guaranteed delivery in every world, and a real receiver and speed step.
    now = (k+1)*SLOT
    s=codec(Frame(STATE,0,1,1,k+1,t0=now-2,s1=now-1,s2=now,flags=1))
    assert receivers[0].offer(s)
    c=codec(replace(s,kind=COMMAND,valid_until=now+MAX_LEASE_NS,endpoint_mm=50,
                    speed_limit_mm_s=300 if move else 0))
    assert receivers[0].apply(c,now) and receivers[0].covers(now,now+SLOT)
    w=Kernel().speed_step(0.,.05,c.speed_limit_mm_s/1000,1.,.04)
    moving=w>0
    return int(hazard and moving),int(not hazard and not moving), (attempts+1)*3*FRAME_BYTES


def exact_game():
    rows=[]
    for n,k,v,p in product((2,4,6),(1,2,3),(F(0),F(1,3),F(1)),(F(0),F(2,3),F(1))):
        if k>n:
            continue
        bound=(1-v)*(1-p*F(k,n))
        for arm in ("distinct","retry"):
            risk=lost=F(0)
            charged=set()
            # Uniform rotation (equivalently, uniform location under any
            # fixed rotation here) keeps every hidden stream symmetric.
            for hidden, hazard, reveal, gamble in product(range(n),(False,True),(False,True),(False,True)):
                for delivered in product((False,True),repeat=k):
                    probability=(v if reveal else 1-v)*p**sum(delivered)*(1-p)**(k-sum(delivered))/(2*n)
                    if not probability:
                        continue
                    rr,ll,used=run_trial(n,k,hidden,hazard,reveal,delivered,arm,gamble)
                    risk+=probability*rr
                    lost+=probability*ll
                    charged.add(used)
            assert risk+lost>=bound and (arm!="distinct" or risk+lost==bound)
            assert charged=={(k+1)*3*FRAME_BYTES}
            rows.append(dict(n=n,k=k,v=str(v),p=str(p),arm=arm,R=str(risk),L_over_d=str(lost),
                             bound=str(bound),reserved_bytes=charged.pop()))
    return rows
