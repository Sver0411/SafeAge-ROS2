"""Primary finalist-B comparison. All policies use one common route and plant adapter."""
from dataclasses import dataclass
from functools import lru_cache
import math
import random

from native.protocol import LeaseReceiver, age_upper_ns, Frame, PROBE, STATE, COMMAND, NS, FRAME_BYTES
from .calibration import DelayedCalibrator
from .final_routes import world, Reservation, A, V
from .final_score import Scores
from .navigation import clearance_values, predicted, DT, RADIUS, CLEARANCE, HORIZON, MAX_DELAY, ALPHA, DRIFT
from .wireless import tape, REGIMES

LEASE_NS=800_000_000
DT_NS=40_000_000
PPB=math.ceil(DRIFT*NS)
STEPS=round(HORIZON/DT)
SPEED_MM=math.floor(V*1000)


@dataclass(frozen=True)
class Policy:
    reserve: bool
    forecast: bool
    critical: bool
    copy: str="off"
    lead: int=-1
    legacy: str=""
    local: bool=False
    tail: bool=False


POLICIES={f"R{r}-F{f}-{name}":Policy(bool(r),bool(f),name=="Critical")
          for r in (0,1) for f in (0,1) for name in ("FIFO","Critical")}
POLICIES.update({"B-Full":Policy(True,True,True,"selective"),
                 "B-BlindCopy":Policy(True,True,True,"blind"),
                 "Local-B-Full":Policy(True,True,True,"selective",local=True),
                 "Local-FIFO":Policy(True,False,False,local=True),
                 "D-TailLead":Policy(True,True,True,tail=True), "D-QueueTail":Policy(True,True,True,tail=True)})
POLICIES.update({f"Lead-{v}":Policy(True,True,True,lead=v) for v in (0,4,10)})
for _arm in ("SafeAge-ROS2","SafeAge-NoConf","SafeAge-NoSched","Static-WorstCase-CBF",
             "Vanilla-CBF+FIFO","Vanilla-CBF+EDF","Vanilla-CBF+MaxWeight-AoI","Oracle-ZeroDelay"):
    POLICIES[_arm]=Policy(False,False,_arm not in ("SafeAge-NoSched","Vanilla-CBF+FIFO"),
                         legacy=_arm,local=_arm=="Oracle-ZeroDelay")


@lru_cache(maxsize=8)
def downlink(seed,regime):
    rng=random.Random(183313+seed*7727)
    p={"light":.985,"bursty":.94,"outage":.84,"shifted-multipath":.92}[regime]
    return [tuple(rng.random()<p for _ in range(4)) for _ in range(STEPS)]


def max_forward(v,t):
    """Positive directional support of speed/acceleration-limited velocity."""
    ramp=min(t,max(0.,(V-v)/A))
    return v*ramp+.5*A*ramp*ramp+V*(t-ramp)


class Stream:
    def __init__(self,kernel):
        self.kernel=kernel
        self.sample=None
        self.low=0
        self.progress=0
        self.velocity=0.
        self.age0=0
        self.arrival=0
        self.authorized=0
        self.valid_through=0
        self.prob=.85
        self.rescue=.60
        self.cal=DelayedCalibrator(ALPHA,MAX_DELAY,initial_upper=4)
        self.ticket=self.cal.issue(0)
        self.upper=self.ticket.upper
        self.success_tick=0
        self.overflow=0
        self.timeouts=0

    def ticket_event(self,tick,delivered,active=True):
        if self.ticket is not None and (delivered or tick-self.ticket.tick>=self.cal.overflow):
            label=min(tick-self.ticket.tick,self.cal.overflow)
            self.cal.observe(self.ticket,label,tick=tick)
            self.timeouts+=int(label==self.cal.overflow)
            self.ticket=None
        if delivered and active:
            self.ticket=self.cal.issue(tick)
            self.upper=self.ticket.upper
            self.overflow+=int(self.upper==self.cal.overflow)

    def reachable(self,tick):
        # Four-stamp upper at receipt plus outward worst-rate elapsed time.
        # In the route direction the support of p+eta*v is the acceleration
        # ramp followed by speed saturation. eta is a conservative entire
        # grid-brake tail. Monotone polyline progress tightens the lower end.
        elapsed_ns=max(0,tick*DT_NS-self.arrival)
        upper_age=(self.age0+(elapsed_ns*NS+(NS-PPB)-1)//(NS-PPB))/NS
        lower_age=max(0.,(elapsed_ns-2)/(NS+PPB))
        hold_left=max(0,self.valid_through-tick*DT_NS)/NS
        return self.kernel.reachable(self.progress,self.velocity,self.authorized,lower_age,
                                     upper_age,hold_left,A,V,DT)


def _wire_state(i,tick,q,v,seg,x,y,ux,uy,intent,offset_ns,drift,ack):
    now=tick*DT_NS
    # Probe/turnaround/radio delay are subslot; report samples the boundary,
    # following an opened poll. A retry preserves the ORIGINAL four stamps.
    remote=lambda t:round(t*(1+drift))+offset_ns
    return Frame(STATE,i,1,1,tick+1,ack=ack,t0=now-2_000_000,s1=remote(now-1_000_000),
                 s2=remote(now),x=round(1000*x),y=round(1000*y),vx=round(1000*v*ux),
                 vy=round(1000*v*uy),ax=round(1000*intent*ux),ay=round(1000*intent*uy),
                 progress_mm=math.floor(q*1000),segment=seg,flags=1)


@lru_cache(maxsize=1)
def legacy_filters():
    from native.safeage import Kernel
    from .evaluation import Evaluation
    return Kernel(),Evaluation()


def legacy_speed(name,links,w,tick,i,exact=None):
    kernel,ev=legacy_filters()
    if exact is None:
        samples=[(s.sample.x*.001,s.sample.y*.001,s.sample.vx*.001,s.sample.vy*.001)
                 if s.sample else (*p.points[0],0.,0.) for p,s in zip(w.paths,links)]
        ages=[(tick*DT_NS-s.arrival+s.age0)*1e-9 for s in links]
    else:
        samples=exact
        ages=[0.]*4
    desired=[(s.sample.ax*.001,s.sample.ay*.001) if s.sample else (0.,0.) for s in links]
    # Quantized component velocity carries <=.71 mm/s error and may just
    # exceed the inward reference cap. Project transmitted values onto V.
    samples=[(x,y,vx*k,vy*k) for x,y,vx,vy in samples
             for k in [min(1.,V/max(1.e-12,math.hypot(vx,vy)))]]
    if name.startswith("Vanilla"):
        pred=[(x+a*vx,y+a*vy,vx,vy) for (x,y,vx,vy),a in zip(samples,ages)]
        cmd,ok=ev.vanilla(pred,samples,desired,w.obstacles,w.bounds,DT,A,V,RADIUS,CLEARANCE)
    else:
        guard=[0.]*4
        if name in ("SafeAge-ROS2","SafeAge-NoSched"):
            guard=[min(MAX_DELAY,s.upper)*DT for s in links]
        if name=="Static-WorstCase-CBF":
            guard=[MAX_DELAY*DT]*4
        cmd,_,_=kernel.filter(samples,samples,ages,desired,w.obstacles,w.bounds,DT,A,V,
                              RADIUS,CLEARANCE,guard_ages=guard)
    stream=links[i]
    seg=stream.sample.segment if stream.sample else 0
    dx,dy=w.paths[i].unit[seg]
    # Keep the inner safety and validity of a lease. The old command is only
    # an extra pacing recommendation, projected onto the public route axis.
    projected=cmd[i][0]*dx+cmd[i][1]*dy
    return max(0,min(SPEED_MM,round(1000*(stream.velocity+.24*projected))))


def run(scene,regime,seed,policy,*,backend="native",audit=None,blackout_ticks=None,
        clock_offset_s=0,wire_roundtrip=True,frame_sink=None, service=None, tail_mode=None):
    cfg=POLICIES[policy] if isinstance(policy,str) else policy
    w=world(scene,seed,backend)
    if service is not None and cfg.reserve and not service.compound(w):
        from dataclasses import replace
        cfg=replace(cfg,reserve=False)
    kernel=w.safety.kernel
    paths=w.paths
    env,offset,drift=tape(seed,regime,STEPS+MAX_DELAY+4,4,DT)
    down=downlink(seed,regime)
    off=[round((o+clock_offset_s)*NS) for o in offset]
    tail=None
    if cfg.tail:
        from .d_lead import TailLead
        tail=TailLead(4)
    dservice=None
    if policy=="D-QueueTail":
        from .d_lead import TrackDService
        dservice=TrackDService(4)
    receivers=[LeaseReceiver(i) for i in range(4)]
    streams=[Stream(kernel) for _ in paths]
    if service is not None:
        for stream in streams:
            stream.confirmed_install_tick=0
    token=getattr(service,"reservation",Reservation)(scene,w)
    q,v,endpoint,expiry,vcap,ack=([0.]*4,[0.]*4,[0]*4,[0]*4,[0]*4,[0]*4)
    last_attempt=[0]*4
    delivered_done=[False]*4
    finish=[None]*4
    minscore=Scores(w)
    retry=None
    total_bytes=ncopy=nreport=ncommand=napplied=abstain=paced=0
    denied=stopped=expired=0
    min_block=(-1,-1)
    edges=[set() for _ in range(4)]
    cycle_ticks=missed_brake_endpoints=0
    all_q=[]
    age_max=0
    control_effort=0.
    region_denials=0
    decisions=0
    last_install=[0]*4
    max_install_gap=0
    for tick in range(1,STEPS+1):
        now=tick*DT_NS
        t=(tick-1)*DT
        # The plant configuration at this decision boundary includes the
        # completed previous hold. The common 0.04 s epoch shift is arbitrary.
        segs=[p.segment(qi) for p,qi in zip(paths,q)]
        axes=[p.unit[k] for p,k in zip(paths,segs)]
        state=[(*p.position(qi,k),vi*dx,vi*dy) for p,qi,vi,k,(dx,dy) in zip(paths,q,v,segs,axes)]
        windows=[s.reachable(tick) for s in streams]
        low,hi=map(list,zip(*windows))
        if cfg.local:
            # Ideal-local stratum: all four positions and velocities are read
            # at this boundary; no command delivery information is revealed.
            for i,stream in enumerate(streams):
                low[i]=math.floor(q[i]*1000)
                after=max(0.,(stream.valid_through-now)/NS)
                top=min(V,v[i]+A*after)
                stop=top**2/(2*A)+A*DT**2/8
                hi[i]=min(hi[i],math.ceil(1000*(q[i]+max_forward(v[i],after)+stop)))
                if cfg.reserve:
                    token.observe(i,tick+1,low[i])
        for i in range(4):
            hi[i]=max(hi[i],low[i])
            # No future command can re-enable an earlier retired allowance.
            # This bound encloses all old branches through their full stop.
            streams[i].authorized=hi[i]
        active=[not delivered_done[i] for i in range(4)]
        if not any(active):
            active=[True]*4
        lead=[]
        for s in streams:
            # An overflow abstains on the uncapped time. No static reserve is
            # added to the current braking set in the new policy.
            lead.append(cfg.lead if cfg.lead>=0 else s.upper if s.upper<=MAX_DELAY else 0)
        if tail is not None:
            lead=list(tail.lead)
        target=[token.target(i) if cfg.reserve else paths[i].last_mm for i in range(4)]
        if cfg.reserve:
            token.step(tick,low,hi,kernel,lead if cfg.forecast else None)
            if any(now>streams[i].valid_through for g in token.active_owners for i in token.groups[g]):
                token.expired_owner_ticks+=1
            target=[token.target(i) for i in range(4)]
        lag=[max(0,tick-s.success_tick) for s in streams]
        values=[]
        for i,s in enumerate(streams):
            # Millimetres lost if this lease stops/brakes before service
            # returns, discounted by the admissible remaining route length.
            remaining=max(0,s.valid_through-now)
            goal_gap=max(0,target[i]-low[i])
            owns_exit=cfg.reserve and token.status[token.group_of[i]]=="active" and s.progress<w.exit_mm[i]+50
            values.append(kernel.progress_value(lag[i],lead[i] if cfg.forecast else 0,remaining,
                          goal_gap,owns_exit,delivered_done[i],V,DT_NS))
        rewards=[round(x*s.prob) for x,s in zip(values,streams)]
        chosen=kernel.grant(last_attempt,rewards,active,tick,cfg.critical)
        if service is not None:
            chosen=service.choose(now,tick,active,last_attempt,streams,token,target,values,cfg.reserve)
        if cfg.legacy or dservice is not None:
            samples=[(z.sample.x*.001,z.sample.y*.001,z.sample.vx*.001,z.sample.vy*.001)
                     if z.sample else (*p.points[0],0.,0.) for z,p in zip(streams,paths)]
            ages=[(now-z.arrival+z.age0)*1e-9 for z in streams]
            eligible=[j for j,flag in enumerate(active) if flag]
            if dservice is not None:
                clear=clearance_values(predicted(samples,ages),w.obstacles,w.bounds)
                chosen=dservice.grant(samples,ages,[z.success_tick for z in streams],
                                      [z.prob for z in streams],clear,active)
            elif cfg.legacy in ("Vanilla-CBF+FIFO","SafeAge-NoSched"):
                chosen=min(eligible,key=lambda j:streams[j].success_tick)
            elif cfg.legacy=="Vanilla-CBF+EDF":
                chosen=min(eligible,key=lambda j:(streams[j].success_tick+(4,6,5,7)[j],
                                                   streams[j].success_tick,j))
            elif cfg.legacy=="Vanilla-CBF+MaxWeight-AoI":
                chosen=max(eligible,key=lambda j:streams[j].prob*(ages[j]+DT)**2)
            else:
                clear=clearance_values(predicted(samples,ages,.5),w.obstacles,w.bounds)
                scale=max(DT,V/A)+DT/2
                chosen=max(eligible,key=lambda j:streams[j].prob*A*(ages[j]+DT)*
                           ((ages[j]+DT)/2+scale)/(.25+max(0.,clear[j])))
        copied=False
        if retry is not None:
            j,old=retry
            # Limit to one repeat. A deferred retry must not displace another
            # stream's mandatory oldest-service slot.
            spare=(tick-last_attempt[chosen]<8 or chosen==j)
            spare=spare and (service is None or service.permit_copy(old,now,sum(active)))
            if active[j] and spare and kernel.copy(values[chosen],values[j],round(1000*streams[chosen].prob),
                                                     round(1000*streams[j].rescue),cfg.copy):
                chosen=j
                copied=True
        i=chosen
        last_attempt[i]=tick
        s=streams[i]
        dx,dy=axes[i]
        x,y,_,_=state[i]
        nominal_acc=max(-A,min(A,(V-v[i])/.24))
        report=(old if copied else _wire_state(i,tick,q[i],v[i],segs[i],x,y,dx,dy,nominal_acc,
                                              off[i],drift[i],ack[i]))
        if wire_roundtrip:
            Frame.decode(Frame(PROBE,i,1,1,report.seq,t0=report.t0,flags=1).encode())
            report=Frame.decode(report.encode())
        remote_now=round(now*(1+drift[i]))+off[i]
        if not receivers[i].offer(report,remote_now):
            raise AssertionError("local sample did not match its poll or epoch")
        ncopy+=int(copied)
        deny=blackout_ticks is not None and blackout_ticks[0]<=tick<blackout_ticks[1]
        ok=bool(env[tick][i]) and not deny
        applied=False
        cmd=None
        if dservice is not None:
            dservice.feedback(chosen,ok)
        retry=(i,report) if not ok and not copied else None
        total_bytes+=2*FRAME_BYTES
        if copied:
            s.rescue=.9*s.rescue+.1*int(ok)
        else:
            s.prob=.90*s.prob+.10*int(ok)
        for j,stream in enumerate(streams):
            stream.ticket_event(tick,j==i and ok)
        if ok:
            nreport+=1
            fresh_age=age_upper_ns(report.t0,report.s1,report.s2,now,report.s2,now,now,PPB)
            if fresh_age is None:
                raise AssertionError("four-stamp enclosure failed")
            if tail is not None:
                tail.delivery(i,tick-s.success_tick)
            if service is not None and report.ack:
                s.confirmed_install_tick=max(s.confirmed_install_tick,report.ack)
            s.success_tick=tick
            s.sample=report
            s.age0=fresh_age
            s.arrival=now
            s.progress=report.progress_mm
            s.velocity=math.hypot(report.vx,report.vy)/1000
            if cfg.reserve and not cfg.local and fresh_age<=2*DT_NS:
                lower=report.progress_mm if service is None else max(0, report.progress_mm-2)
                token.observe(i,report.seq,lower)
            if report.progress_mm>=paths[i].last_mm-3 and s.velocity<=.006:
                delivered_done[i]=True
            low[i],hi[i]=s.reachable(tick)
            if cfg.local:
                low[i]=math.floor(q[i]*1000)
            floors,occupied=token.footprint(low,hi) if cfg.reserve else (list(low),hi)
            floors[i]=low[i]
            # A grant promises no more distance than can become relevant over
            # its validity and complete discrete brake. Whole authorities may
            # extend beyond the knot; the local servo stops before changing axis.
            horizon=LEASE_NS/NS
            vmax=min(V,s.velocity+.002+A*horizon)
            ask=min(paths[i].last_mm,s.progress+math.ceil(1000*(max_forward(
                    min(V,s.velocity+.002),horizon)+vmax*vmax/(2*A)+.016)))
            new_end=w.safety.authorize(i,floors,occupied,min(target[i],ask),ask)
            edges[i].clear()
            if new_end<min(target[i],ask)-2:
                denied+=1
                # Diagnose all individually conflicting peers on this requested
                # extension. The latest causal denial per actor defines the
                # observed wait-for graph until its next successful report.
                disabled=[p.last_mm+1000 for p in paths]
                for other in range(4):
                    if other==i:
                        continue
                    test_lo=disabled.copy()
                    test_hi=disabled.copy()
                    test_lo[i],test_lo[other]=floors[i],floors[other]
                    test_hi[i],test_hi[other]=occupied[i],occupied[other]
                    if w.safety.authorize(i,test_lo,test_hi,min(target[i],ask),ask)<min(target[i],ask)-2:
                        edges[i].add(other)
                        min_block=(i,other)
            elif cfg.reserve and target[i]<ask:
                region_denials+=1
                for other in range(4):
                    if other==i:
                        continue
                    masked=[p.last_mm+1000 for p in paths]
                    test_lo=masked.copy()
                    test_hi=masked.copy()
                    test_lo[i],test_lo[other]=floors[i],floors[other]
                    test_hi[i],test_hi[other]=occupied[i],occupied[other]
                    if w.safety.authorize(i,test_lo,test_hi,w.exit_mm[i]+60,w.exit_mm[i]+60)<w.exit_mm[i]+60:
                        edges[i].add(other)
                        min_block=(i,other)
            # Retaining the previous decision and adopting this one are both
            # possible. A new valid report can retire physically unreachable
            # old endpoints. Future expansions require fresh cell admission.
            s.authorized=max(hi[i],new_end)
            new_speed=SPEED_MM
            if cfg.forecast and (target[i]<paths[i].last_mm or new_end<min(target[i],ask)-2):
                if cfg.lead<0 and not cfg.tail and s.upper>MAX_DELAY:
                    abstain+=1
                elif lead[i]>0:
                    d=max(0.,(min(new_end,target[i])-s.progress)*.001)
                    # Pace the final approach to a busy bay to retain a finite
                    # stopping option through the predicted next service gap.
                    delay=lead[i]*DT
                    new_speed=min(new_speed,math.floor(1000*max(.18,math.sqrt((A*delay)**2+2*A*d)-A*delay)))
                    paced+=int(new_speed<SPEED_MM)
            if cfg.legacy:
                new_speed=legacy_speed(cfg.legacy,streams,w,tick,i,state if cfg.local else None)
            cmd=Frame(COMMAND,i,1,1,report.seq,ack=report.seq,t0=report.t0,s1=report.s1,s2=report.s2,
                      valid_until=report.s2+LEASE_NS,endpoint_mm=new_end,
                      speed_limit_mm_s=new_speed,segment=report.segment,flags=1)
            if wire_roundtrip:
                cmd=Frame.decode(cmd.encode())
            if frame_sink is not None:
                frame_sink(report,cmd)
            # Outward slow-clock mapping to a controller-time lease bound.
            s.valid_through=now+math.ceil(LEASE_NS*NS/(NS-PPB))+4
            ncommand+=1
            total_bytes+=FRAME_BYTES
            if down[tick-1][i]:
                u=v[i]/(A*DT)
                f=u-math.floor(u)
                stop_distance=v[i]**2/(2*A)+.5*A*DT**2*f*(1-f)
                local_ok=q[i]+stop_distance<=min(paths[i].length,new_end*.001)+1e-10
                if not local_ok:
                    missed_brake_endpoints+=1
                elif receivers[i].apply(cmd,remote_now):
                    endpoint[i]=cmd.endpoint_mm
                    vcap[i]=cmd.speed_limit_mm_s
                    expiry[i]=cmd.valid_until
                    ack[i]=cmd.seq
                    applied=True
                    napplied+=1
                    if tail_mode is not None:
                        max_install_gap=max(max_install_gap,tick-last_install[i])
                        last_install[i]=tick
        actions=[]
        mask=0
        for j,(p,seg,(ux,uy)) in enumerate(zip(paths,segs,axes)):
            # Check the complete following physical hold against the local
            # watchdog. Early braking tightens the 0.8 s deployment deadline.
            local_now=round(now*(1+drift[j]))+off[j]
            live=receivers[j].covers(local_now,round((now+DT_NS)*(1+drift[j]))+off[j])
            if not live:
                mask|=1<<j
            cap=vcap[j]/1000 if live and t>=w.release[j] else 0.
            d=min(p.knots[seg+1],endpoint[j]*.001)-q[j]
            nv=kernel.speed_step(v[j],d,cap,A,DT)
            actual_acc=(nv-v[j])/DT
            actions.append((ux*actual_acc,uy*actual_acc))
            control_effort+=DT*actual_acc**2
            q[j]+=.5*(v[j]+nv)*DT
            v[j]=nv
            if q[j]>min(p.knots[seg+1],endpoint[j]*.001)+1e-8:
                raise AssertionError("unrecoverable endpoint overrun")
            dist=math.dist(p.position(q[j]),p.points[-1])
            if finish[j] is None and dist<=.15 and nv<=.22:
                finish[j]=tick*DT
            stopped+=int(nv<.05)
            expired+=int(not live)
            silence=tick-streams[j].success_tick
            age_max=max(age_max,silence)
        minscore.step(state,actions)
        all_q.append(tuple(q))
        if audit is not None:
            audit((tick,chosen,int(copied),tuple(token.active_owners),tuple(token.exit_count),mask,
                   tuple(endpoint),tuple(vcap),tuple(ack),int(ok),int(applied),tuple(actions),
                   (cmd.seq,cmd.endpoint_mm,cmd.speed_limit_mm_s,cmd.valid_until) if cmd else None,
                   tuple(expiry),tuple(token.requested)))
        decisions+=1
        if any(edges):
            front=[set(row) for row in edges]
            for k in range(4):
                for j in range(4):
                    if k in front[j]:
                        front[j].update(front[k])
            cycle_ticks+=int(any(j in front[j] for j in range(4)))
        if all(f is not None for f in finish):
            break
    # The mission stops collecting labels at termination. Each live ticket
    # is administratively right-censored and excluded from the miss rate.
    censored=sum(s.ticket is not None for s in streams)
    elapsed=decisions*DT
    done=sum(v is not None for v in finish)
    complete=int(done==4)
    tail_result={}
    if tail_mode is not None:
        # Mission credit and radio allocation remain frozen at the original
        # stop. Every path is subsequently scored until the reference rests.
        cutoff_q,cutoff_v,cutoff_ack=tuple(q),tuple(v),tuple(ack)
        post_arrival=finish.copy()
        rest_at=[elapsed if vi==0 else None for vi in v]
        tail_steps=0
        while any(vi>0 for vi in v):
            tail_steps+=1
            if tail_steps>math.ceil((LEASE_NS/NS+V/A)/DT)+2:
                raise AssertionError("terminal braking failed to achieve rest")
            now=(decisions+tail_steps)*DT_NS
            segs=[p.segment(pos) for p,pos in zip(paths,q)]
            axes=[p.unit[k] for p,k in zip(paths,segs)]
            state=[(*p.position(pos,k),vi*dx,vi*dy)
                   for p,pos,vi,k,(dx,dy) in zip(paths,q,v,segs,axes)]
            actions=[]
            for i,(p,k,(dx,dy)) in enumerate(zip(paths,segs,axes)):
                local=lambda t:round(t*(1+drift[i]))+off[i]
                live=tail_mode=="retain" and receivers[i].covers(local(now),local(now+DT_NS))
                distance=min(p.knots[k+1],endpoint[i]*.001)-q[i]
                nv=kernel.speed_step(v[i],distance,vcap[i]*.001 if live else 0.,A,DT)
                acc=(nv-v[i])/DT
                actions.append((dx*acc,dy*acc))
                q[i]+=.5*(v[i]+nv)*DT
                v[i]=nv
                if q[i]>min(p.knots[k+1],endpoint[i]*.001)+1e-8:
                    raise AssertionError("terminal brake crossed authorized endpoint")
                second=(decisions+tail_steps)*DT
                if post_arrival[i] is None and math.dist(p.position(q[i]),p.points[-1])<=.15 and nv<=.22:
                    post_arrival[i]=second
                rest_at[i]=second if nv==0 and rest_at[i] is None else rest_at[i] if nv==0 else None
            minscore.step(state,actions)
        tail_result=dict(rest_s=max(rest_at),tail_ticks=tail_steps,
                         post_arrivals=sum(z is not None for z in post_arrival),
                         remaining_overlays=len(token.active_owners),
                         max_observed_install_gap_s=max_install_gap*DT)
        for i,p in enumerate(paths):
            tail_result.update({f"cutoff_goal_gap_{i}_m":math.dist(p.position(cutoff_q[i]),p.points[-1]),
                                f"cutoff_speed_{i}_m_s":cutoff_v[i],f"last_install_seq_{i}":cutoff_ack[i],
                                f"arrival_{i}_s":post_arrival[i] if post_arrival[i] is not None else "",
                                f"rest_{i}_s":rest_at[i]})
        # Stall metrics retain the preregistered within-cap displacement window.
        q=list(cutoff_q)
    safe=int(minscore.minimum[0]>=CLEARANCE-1e-9)
    reached_window=all_q[max(0,len(all_q)-round(3/DT))]
    deadlock=int(not complete and all(q[i]-reached_window[i]<.12 for i in range(4) if finish[i] is None))
    starvation=int(any(q[i]-reached_window[i]<.02 for i in range(4) if finish[i] is None))
    result=dict(policy=policy,method=policy,scene=scene,regime=regime,seed=seed,steps=decisions,
                n_agents=4,all_completed=complete,safe_completed=int(complete and safe),
                completed_agents=done,throughput_agents_min=60*done/elapsed,
                violation=1-safe,collision=int(minscore.minimum[0]<-1e-9),min_clearance=minscore.minimum[0],
                min_pair_clearance_m=minscore.minimum[1],deadlock=deadlock,
                censored_time_s=elapsed,completion_time_s=elapsed if complete else "",
                stopped_fraction=stopped/(4*decisions),stop_time_agent_s=stopped*DT,
                watchdog_fraction=expired/(4*decisions),control_effort=control_effort/4,
                tx_bytes=total_bytes,reserved_bytes=decisions*3*FRAME_BYTES,tx_slots=decisions*3,
                tx_attempts=decisions,rx_success=nreport,command_sent=ncommand,command_applied=napplied,
                copy_attempts=ncopy,primary_attempts=decisions-ncopy,overflow_forecasts=sum(s.overflow for s in streams),
                terminal_censored=censored,coverage_trials=sum(s.cal.n_observed for s in streams),coverage_misses=sum(s.cal.n_misses for s in streams),
                timeout_labels=sum(s.timeouts for s in streams),forecast_abstentions=abstain,paced_grants=paced,
                max_age_s=age_max*DT,starvation=starvation,max_wait_s=max(token.wait)*DT,
                unresolved_reservations=sum(st in ("waiting","active") for st in token.status),
                last_certified_exit_tick=token.last_exit,last_certified_exit_group=token.last_exit_group,
                owner_at_end=token.owner,owner_expired_ticks=token.expired_owner_ticks,
                blocking_robot=min_block[0],blocking_peer=min_block[1],
                wait_for_cycle_ticks=cycle_ticks,concurrent_owner_ticks=token.concurrent_ticks,
                peak_concurrent_owners=token.peak_concurrent,unrecoverable_retractions=missed_brake_endpoints,
                tube_denied=denied,bay_denied=region_denials)
    result.update(tail_result)
    for (i,j),clearance in zip(((i,j) for i in range(4) for j in range(i+1,4)),minscore.minimum[2:]):
        result[f"min_pair_{i}_{j}_m"]=clearance
    return {k:round(x,9) if isinstance(x,float) else x for k,x in result.items()}
