"""Exclusive region plus downstream exit. Expiry quarantines its holder."""
from collections import deque


class Reservation:
    def __init__(self):
        self.holder = -1
        self.queue = deque()
        self.done = set()
        self.expires = -1
        self.last_observation = -1
        self.streak = 0
        self.expired = False
        self.last_exit = -1
        self.grants = self.releases = self.denied = self.quarantines = 0
        self.blocker = -1
        self.requested = {}
        self.max_wait = 0

    def tick(self,t,request,exit_clear,fresh,admit,lease):
        for i in request:
            if i not in self.done and i != self.holder and i not in self.queue:
                self.queue.append(i)
                self.requested[i]=t
        if self.holder>=0:
            i=self.holder
            if t>=self.expires and not self.expired:
                self.expired=True
                self.quarantines+=1
            # Two different generation epochs above the release line. A fresh
            # negative resets the run. Absence of observation cannot release it.
            if fresh[i]>=0 and fresh[i]>self.last_observation:
                self.last_observation=fresh[i]
                self.streak=self.streak+1 if exit_clear[i] else 0
                if self.streak>=2:
                    self.done.add(i)
                    self.last_exit=i
                    self.releases+=1
                    self.holder=-1
        if self.queue:
            self.max_wait=max(self.max_wait,t-self.requested[self.queue[0]])
        if self.holder<0 and self.queue:
            i=self.queue[0]
            self.blocker=admit(i)
            if self.blocker<0:
                self.queue.popleft()
                self.holder=i
                self.streak=0
                self.last_observation=-1
                self.expires=t+lease
                self.expired=False
                self.grants+=1
            else:
                self.denied+=1


def _exhaustive(n):
    # Quotient of issued/seen generation IDs to {no new generation,new}. An
    # already seen generation is equivalent to no new observation for release.
    # Enumerate the projected automaton, with explicit request order, blocked
    # exits, fresh observations and lease expiry nondeterministically per step.
    from itertools import permutations,product
    from collections import deque
    initial=(-1,(),0,False,0)
    seen={initial}
    todo=deque([initial])
    checks=0
    while todo:
        owner,queue,streak,expired,mask=todo.popleft()
        available=[i for i in range(n) if not mask>>i&1 and i!=owner and i not in queue]
        requests=[r for k in range(len(available)+1) for r in permutations(available,k)]
        for req,obs,deny,timeout in product(requests,range(3),range(2),range(2)):
            m=Reservation()
            m.holder=owner
            m.queue=deque(queue)
            m.done={i for i in range(n) if mask>>i&1}
            m.requested={i:0 for i in queue}
            m.streak=streak
            m.expired=expired
            m.expires=0 if timeout or expired else 20
            m.tick(1,req,[obs==2]*n,[1 if obs else -1]*n,lambda _:0 if deny else -1,10)
            done=sum(1<<i for i in m.done)
            state=(m.holder,tuple(m.queue),m.streak if m.holder>=0 else 0,
                   m.expired if m.holder>=0 else False,done)
            assert len(set(m.queue))==len(m.queue) and m.holder not in m.queue
            assert not (m.done & set(m.queue)) and m.holder not in m.done
            released=owner>=0 and owner in m.done
            assert released==(owner>=0 and obs==2 and streak==1)
            if owner>=0 and not released:
                assert m.holder==owner
            if m.grants:
                assert m.holder==(queue+req)[0] and not deny
            checks+=1
            if state not in seen:
                seen.add(state)
                todo.append(state)
    return dict(actors=n,reachable_states=len(seen),transitions=checks)

def exhaustive():
    three=_exhaustive(3)
    four=_exhaustive(4)
    return dict(**three,four_robot=four)
