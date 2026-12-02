"""Sampled route-coordinate double integrators with independently executable backup."""
from collections import deque
from functools import lru_cache
from math import ceil, floor, sqrt
from native import finalist_reference as core
from comparison.reference.experiments.evaluation import Evaluation
from .geometry import CELL, course
from .radio import CAP, PROBE_PERIOD, radio, tickets
from .reservation import Reservation

ACCEL = 1350   # outward historical acceleration envelope, including disturbance
HEADROOM = 70  # mm/s² allocated to cancelling the adverse part during braking
LEASE_MS = 6000
POSITION_ERROR_MM = 5
SPEED_ERROR_MM_S = 10
FRESH_TICKS = 3
# One complete map cell plus the peak-to-peak observation error over
# the longest fresh window. This parameterizes the frozen 45 mm setting.
HYST_MM = CELL + 2*POSITION_ERROR_MM + ceil(2*SPEED_ERROR_MM_S*FRESH_TICKS*50/1000)
TAIL_MS = 2000


@lru_cache(maxsize=1)
def evaluator():
    return Evaluation()


def observe(s,v,t,i,ideal=False):
    if ideal:
        return (s,v,t,0,0,0)
    # Bounded deterministic sensing error, present identically for every arm.
    ep,ev=POSITION_ERROR_MM,SPEED_ERROR_MM_S
    return (s+((t*13+i*7)%(2*ep+1))-ep,v+((t*3+i*11)%(2*ev+1))-ev,t,ep,ev,6)


def limits(sample,t,dt,vmax,length):
    s,v,gen,ep,ev,clock=sample
    age=(t-gen)*dt
    amin=max(0,age-clock)*.001
    amax=age+clock
    vmin=max(0,v-ev)
    h=min(amin,vmin/ACCEL)
    lower=s-ep+vmin*h-.5*ACCEL*h*h
    vi=min(vmax,max(0,ceil(v+ev)))
    # Upper endpoint maximizes v*r + A*r²/2 for forward-only motion.
    upper=s+ep+min(vmax*amax/1000,core.outward_support_mm(vi,amax,ACCEL))
    return max(0.,lower), min(length,upper), min(vmax,vi+ceil(ACCEL*amax/1000))


def conflict(c,i,low,high,lows,highs,table):
    if high>c.limits[i]+1e-6:
        return len(lows)
    a,b=c.routes[i].cell(low),c.routes[i].cell(high)
    for j,rt in enumerate(c.routes):
        if i==j:
            continue
        d,e=rt.cell(lows[j]),rt.cell(highs[j])
        if i>j:
            hit=table[i,j].blocked(a,b,d,e)
        else:
            hit=table[j,i].blocked(d,e,a,b)
        if hit:
            return j
    return -1


def motion(s,v,rt,k,brake,vmax,dt,allowed,t,i):
    """One straight held acceleration; truncate braking at zero speed."""
    rem=max(0.,rt.ends[k+1]-s)
    if allowed:
        # Net forward acceleration includes an exogenous bounded perturbation.
        forward=ACCEL-HEADROOM+((17*t+31*i)% (2*HEADROOM+1))-HEADROOM
        v1=min(vmax,v+forward*dt)
        # Largest terminal speed still permitting an exact full brake at the
        # next heading change. For negative root, braking reaches rest mid-slot.
        sd=brake*dt/2
        bound=-sd+sqrt(max(0.,sd*sd+2*brake*rem-brake*v*dt))
        v1=min(v1,bound)
    else:
        v1=-1.
    acceleration=-brake if v1<0 else max(-brake,(v1-v)/dt)
    duration=dt if acceleration>=0 or v+acceleration*dt>=0 else v/-acceleration
    ds=v*duration+.5*acceleration*duration**2
    nxt=min(rt.ends[k+1],s+max(0.,ds))
    endv=max(0.,v+acceleration*duration)
    if rt.ends[k+1]-nxt<1e-6 and endv<1e-4:
        nxt=rt.ends[k+1]
        endv=0.
        if k+1<len(rt.directions):
            k+=1
    return nxt,endv,k,acceleration,duration


def swept_tick(c,kin,dt):
    # Exact reference quartic-minimum solver between every brake-stop event.
    # Static geometry is scored once on all executed signed-monotone segments.
    split=sorted({0.,dt,*(u[-1] for u in kin if 1e-12<u[-1]<dt-1e-12)})
    best=float("inf")
    for start,end in zip(split,split[1:]):
        states=[]
        us=[]
        for x,y,dx,dy,v,a,stop in kin:
            z=min(start,stop)
            d=v*z+.5*a*z*z
            w=max(0.,v+a*z) if start<stop else 0.
            acc=a if start<stop else 0.
            states.append((x+dx*d,y+dy*d,w*dx,w*dy))
            us.append((acc*dx,acc*dy))
        _,pair=evaluator().swept(states,us,[],(-1e7,1e7,-1e7,1e7),c.radius,end-start)
        best=min(best,pair)
    return best


def run(suite,scene,regime,seed,visibility,method,model,switch="local",split="test",
        return_trace=False,gate_delta_mm=0,policy=None):
    c=course(suite,scene,seed,split,gate_delta_mm) if gate_delta_mm else course(suite,scene,seed,split)
    tr=radio(suite,regime,seed)
    n=len(c.routes)
    dt=c.dt
    h=c.horizon
    sec=dt/1000
    braking=[900+90*i for i in range(n)]
    r=Reservation()
    s=[0.]*n
    v=[0.]*n
    seg=[0]*n
    initial=[observe(0.,0.,0,i,True) for i in range(n)]
    remote=initial[:]
    local=initial[:]
    recent=[[] for _ in range(h+20)]
    local_pipe=deque()
    lows=[0.]*n
    highs=[0.]*n
    queues=[0]*n
    p=[80]*n
    last_slot=[-1]*n
    attempts=ack=one_slot=0
    command_acks=lost_commands=expired_commands=0
    qerror=qerror_peak=feedback_n=0
    minpair=float("inf")
    pair_event=physical_event=False
    wall_event=False
    failed_backup=invalid_cache=stopped=stale_local=occluded_local=0
    cycles=0
    blockers=[-1]*n
    last_move=[0]*n
    trace=[]
    snapshots=deque(maxlen=1+3000//dt)
    done_at=[None]*n
    initial_infeasible=any(conflict(c,i,0.,0.,lows,highs,c.physical)>=0 for i in range(n))
    old_grant=-1
    old_success=False
    oracle=method=="clairvoyant"
    reservation=method!="robust-noreserve"
    mbase=method.split("-")[0]
    scheduler=method.split("-")[-1]
    if scheduler not in ("fifo","score","edf","aoi"):
        scheduler="queue"
    last_probe_bad=False
    tail=0
    for t in range(h+TAIL_MS//dt):
        in_horizon=t<h
        # Extension is a mandated terminal braking observation (no mission credit).
        # Stop once all reference velocities are zero, with arrival outcomes frozen.
        if not in_horizon and max(v)<1e-8:
            break
        for i,sample in (recent[t] if t<len(recent) else []):
            if sample[2]>remote[i][2]:
                remote[i]=sample
            if in_horizon:
                ack+=1
        if old_grant>=0:
            p[old_grant]=(7*p[old_grant]+100*int(old_success)+4)//8
            if (t-1)%PROBE_PERIOD==0:
                last_probe_bad=not old_success
        old_grant=-1
        while local_pipe and local_pipe[0][0]<=t:
            _,i,sample=local_pipe.popleft()
            local[i]=sample
        fresh=[-1]*n
        ub=[]
        vh=[]
        samples=[]
        for i,rt in enumerate(c.routes):
            x,y=rt.at(s[i])
            if visibility=="ideal" or oracle:
                local[i]=observe(s[i],v[i],t,i,True)
            elif visibility!="radio-only" and t%4==0 and x*x+y*y<=3300**2 and not (
                visibility=="occluded" and abs(x)<1200 and abs(y)<1250):
                local_pipe.append((t+2,i,observe(s[i],v[i],t,i)))
            if in_horizon:
                occluded_local+=int(visibility=="occluded" and abs(x)<1200 and abs(y)<1250)
                stale_local+=int(local[i][2]<t)
            sample=max((remote[i],local[i]),key=lambda a:(a[2],-a[3]))
            samples.append(sample)
            if t-sample[2]<=FRESH_TICKS:
                fresh[i]=sample[2]
            l,u,w=limits(sample,t,dt,c.vmax,rt.length)
            lows[i]=max(lows[i],l)
            # Previously certified terminal positions bound every prefix,
            # including mixed independently braking actuators.
            ub.append(min(highs[i],u))
            vh.append(w)
        if method=="causal-switch":
            # Frozen validation choice determines primary lead in bad observed
            # context; good context requests with zero lead.
            mode=switch if last_probe_bad else "local"
        else:
            mode=mbase if mbase not in ("clairvoyant",) else "local"
        lead=model.get(mode,0)
        if policy is not None:
            context=dict(t=t,dt_ms=dt,suite=suite,scene=scene,visibility=visibility,
                         entries=tuple(c.entries),exits=tuple(c.exits),vmax=c.vmax,
                         lengths=tuple(rt.length for rt in c.routes),blocking=tuple(blockers),
                         ages=tuple(max(0,t-remote[i][2]) for i in range(n)),
                         last_slot=tuple(last_slot),queues=tuple(queues),p=tuple(p),
                         upper=tuple(ub),lower=tuple(lows),vhi=tuple(vh),holder=r.holder,
                         waiting=tuple(r.queue),done=tuple(sorted(r.done)),
                         local_age=tuple(t-local[i][2] for i in range(n)),probe_bad=last_probe_bad)
            plan=policy.plan(context)
            use_token=bool(plan["reservation"])
            if t and use_token!=reservation and (r.holder>=0 or r.queue):
                raise ValueError("cannot change admission protocol while a reservation is outstanding")
            reservation=use_token
            lead=plan["lead_ms"]
        # Reserve-matched forecasting only moves token request time earlier.
        # Every arm applies the same public margin and stored physical brake.
        leads=lead if isinstance(lead,(list,tuple)) else (lead,)*n
        request=[i for i in range(n) if ub[i]+300+c.vmax*leads[i]/1000 >= c.entries[i]]
        clear=[samples[i][0]-samples[i][3]>=c.exits[i]+HYST_MM for i in range(n)]
        if reservation and in_horizon:
            def admit(i):
                return conflict(c,i,c.entries[i],c.exits[i]+HYST_MM,lows,highs,c.protected)
            r.tick(t,request,clear,fresh,admit,LEASE_MS//dt)
        # Scores and estimates use prior accepted packets and selected-link
        # one-slot ACK history. Only the evaluator sees other latent outcomes.
        ages=[max(0,t-remote[i][2]) for i in range(n)]
        gains=[]
        services=[]
        for i in range(n):
            queues[i]=min(1024,max(0,queues[i]+min(31,ages[i])-6))
            urgency=1+int(i==r.holder)+2*int(abs(ub[i]-c.entries[i])<800)
            service=min(127,ages[i]+1)
            services.append((p[i]*service+50)//100)
            gains.append(urgency*services[-1])
        if in_horizon:
            probe=t%PROBE_PERIOD==0
            if probe:
                chosen=(t//PROBE_PERIOD)%n
            elif policy is not None:
                context.update(queues=tuple(queues),holder=r.holder,waiting=tuple(r.queue),
                               done=tuple(sorted(r.done)),gains=tuple(gains),services=tuple(services))
                chosen=policy.grant(context)
                if type(chosen) is not int or not 0<=chosen<n:
                    raise ValueError("invalid grant from causal policy")
            elif scheduler=="fifo":
                chosen=min(range(n),key=lambda j:(last_slot[j],j))
            elif scheduler=="edf":
                chosen=min(range(n),key=lambda j:(remote[j][2]+(4,6,5,7)[j],j))
            elif scheduler=="aoi":
                chosen=max(range(n),key=lambda j:(p[j]*(1+ages[j])**2,-j))
            else:
                chosen=core.grant(queues if scheduler=="queue" else [0]*n,gains,services,12)
            d=tr[t][chosen]
            # Clairvoyant gets all true present poses and can see same-slot
            # potentials when choosing the economic grant (separate resource class).
            if oracle and not probe:
                chosen=max(range(n),key=lambda j:(int(tr[t][j]==1)*(12*gains[j]+queues[j]*services[j]),-j))
                d=tr[t][chosen]
            if d:
                recent[t+d].append((chosen,observe(s[chosen],v[chosen],t,chosen)))
            predicted=services[chosen]
            actual=min(127,ages[chosen]+1)*int(d==1)
            err=queues[chosen]*abs(predicted-actual)
            qerror+=err
            qerror_peak=max(qerror_peak,err)
            feedback_n+=1
            one_slot+=int(d==1)
            old_grant,old_success=chosen,d==1
            attempts+=1
            last_slot[chosen]=t
        allowed=[False]*n
        order=sorted(range(n),key=lambda i:(i!=r.holder,i))
        for i in order:
            rt=c.routes[i]
            if initial_infeasible or not in_horizon or t<c.release[i]:
                continue
            limit=rt.length
            if reservation and i!=r.holder and i not in r.done:
                limit=min(limit,c.entries[i])
            v0=vh[i]
            v1=min(c.vmax,v0+ceil(ACCEL*sec))
            end=min(rt.length,ub[i]+core.stopping_mm(v0,v1,dt,braking[i]))
            blocker=conflict(c,i,lows[i],end,lows,highs,c.protected)
            if end<=limit+1e-6 and blocker<0:
                highs[i]=end
                allowed[i]=True
                blockers[i]=-1
            else:
                blockers[i]=blocker if blocker>=0 else r.holder
                # Fresh recomputation can fail under stale observations; the
                # installed branch already covers the complete individual stop.
                stop=min(rt.length,ub[i]+ceil(v0*v0/(2*braking[i])))
                failed_backup+=int(conflict(c,i,lows[i],stop,lows,highs,c.physical)>=0)
        # Independent per-actor command erasures and delayed (expired) packets.
        # This exogenous tape is applied after the controller commits every bound.
        # An omitted extension always selects the old certified brake.
        applied=allowed[:]
        if in_horizon:
            for i in range(n):
                code=(seed*11+t*17+i*29)%97
                if code<3:
                    applied[i]=False
                    lost_commands+=1
                elif code==3:
                    applied[i]=False
                    expired_commands+=1
                else:
                    command_acks+=1
        kin=[]
        for i,rt in enumerate(c.routes):
            x,y=rt.at(s[i])
            dx,dy=rt.directions[seg[i]]
            ns,nv,k,a,duration=motion(s[i],v[i],rt,seg[i],braking[i],c.vmax,sec,
                                        applied[i],t,i)
            kin.append((x,y,dx,dy,v[i],a,duration))
            if ns>highs[i]+1e-5 or ns+nv*nv/(2*braking[i])>highs[i]+1e-5 or s[i]+1e-5<lows[i]:
                invalid_cache+=1
            if ns-s[i]>.1:
                last_move[i]=t+1
            s[i],v[i],seg[i]=ns,nv,k
            if in_horizon:
                stopped+=int(nv<50)
                if done_at[i] is None and rt.length-ns<=1e-5 and nv<=1e-5:
                    done_at[i]=t+1
        gap=swept_tick(c,kin,sec)
        minpair=min(minpair,gap)
        pair_event |= gap<c.reserve-1e-7
        physical_event |= gap<3-1e-7
        if in_horizon:
            snapshots.append(tuple(s))
            # Cycles in measured wait-for edges, counted once per slot.
            for i in range(n):
                chain=set()
                j=i
                while 0<=j<n and j not in chain:
                    chain.add(j)
                    j=blockers[j]
                if j in chain:
                    cycles+=1
                    break
        else:
            tail+=1
        if return_trace:
            trace.append((t,tuple(round(z,6) for z in s),tuple(allowed),tuple(applied),tuple(round(z,6) for z in highs),
                          r.holder,old_grant))
        if in_horizon and all(a is not None for a in done_at):
            break
    elapsed=max(done_at) if all(e is not None for e in done_at) else h
    num=sum(e is not None for e in done_at)
    wall=min(c.wall_clearance(i,z) for i,z in enumerate(s))
    wall_event=wall<c.wall_reserve-1e-7
    vio=pair_event or wall_event
    physical_event |= wall<3-1e-7
    # Calibration scored on the same full-horizon exogenous probe cohort for
    # every arm, even when a mission ends early; its continuation is offline.
    cohort=tickets(suite,scene,regime,seed,split)
    fields={}
    for phase in (0,1):
        part=[a for a in cohort if a[-1]==phase]
        prefix=("pre","post")[phase]
        def cutoff(t):
            if method=="causal-switch" and t>0:
                prev=(t-1)//PROBE_PERIOD*PROBE_PERIOD
                return model.get(switch,0) if tr[prev][(prev//PROBE_PERIOD)%n]!=1 else 0
            return model.get(mbase,0)
        fields.update({prefix+"_tickets":len(part),prefix+"_missing":sum(a[2] for a in part),
                       prefix+"_unresolved":sum(a[3] for a in part),
                       prefix+"_overflow":sum(a[2]-a[3] for a in part),
                       prefix+"_clipped":sum(a[2]-a[3] for a in part),
                       prefix+"_covered_observed":sum(a[1]<=cutoff(a[0]) and not a[2] for a in part),
                       prefix+"_covered_capped":sum(a[1]<=cutoff(a[0]) for a in part)})
    # Optimistic information-and-geometry-free upper bound. A k-agent finish
    # cannot precede its kth fastest independent bang/cruise/brake arrival.
    free=[]
    for i,rt in enumerate(c.routes):
        travel=c.release[i]*sec
        for a,b in zip(rt.ends,rt.ends[1:]):
            length=b-a
            peak=min(c.vmax,sqrt(2*length/(1/ACCEL+1/braking[i])))
            travel+=peak/ACCEL+peak/braking[i]+max(0.,length-.5*peak**2*(1/ACCEL+1/braking[i]))/peak
        free.append(travel)
    ceiling=max([0.]+[60*(j+1)/(travel if j==n-1 else h*sec)
                       for j,travel in enumerate(sorted(free)) if travel<=h*sec])
    row=dict(suite=suite,scene=scene,regime=regime,seed=seed,visibility=visibility,method=method,
             optimistic_agents_min=round(ceiling,7),free_all_time_s=round(max(free),7),
             violation=int(vio),physical_violation=int(physical_event),all_completed=int(num==n),
             safe_completed=int(num==n and not vio),completed_agents=num,
             throughput_agents_min=round(60000*num/(elapsed*dt),7),
             deadlock=int(num<n and max(snapshots[-1][i]-snapshots[0][i] for i in range(n) if done_at[i] is None)<120),
             tx_bytes=112*((2+n)*attempts+command_acks),budget_bytes=112*(2+2*n)*attempts,
             command_acks=command_acks,lost_commands=lost_commands,expired_commands=expired_commands,
             initial_infeasible=int(initial_infeasible),slots=attempts,ack=ack,one_slot_success=one_slot,
             min_pair_clearance_m=round(minpair/1000,8),min_clearance_m=round(min(wall,minpair)/1000,8),
             min_wall_clearance_m=round(wall/1000,8),elapsed_s=elapsed*sec,
             post_cap_braking_s=round(tail*sec,5),post_cap_residual_speed_mm_s=round(max(v),7),
             stopped_fraction=round(stopped/(n*elapsed),7),reservation_grants=r.grants,
             reservation_releases=r.releases,lease_quarantines=r.quarantines,
             denied_exit_slots=r.denied,last_certified_exit=r.last_exit,holder=r.holder,
             queue_at_end="|".join(map(str,r.queue)),blocked_by="|".join(map(str,blockers)),
             wait_cycle_slots=cycles,max_token_wait_s=round(r.max_wait*sec,5),
             fresh_brake_infeasible=failed_backup,stored_brake_breach=invalid_cache,
             stale_local_fraction=round(stale_local/(n*elapsed),7),
             occluded_local_fraction=round(occluded_local/(n*elapsed),7),
             q_weighted_abs_error_sum=qerror,q_weighted_abs_error_max=qerror_peak,
             service_trials=feedback_n,**fields)
    return (row,trace) if return_trace else row
