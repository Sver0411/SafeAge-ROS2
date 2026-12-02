"""Closed-loop sampled-data fleet and shared wireless channel, with paired seeds."""
import math
from .calibration import DelayedCalibrator
from .evaluation import Evaluation
from .navigation import (SCENES, DT, ACCEL, SPEED, RADIUS, CLEARANCE, HORIZON, MAX_DELAY,
                         ALPHA, CLOCK_BIAS, DRIFT, geometry, predicted, clearance_values, nominal)
from .wireless import tape

METHODS = ("SafeAge-ROS2","Vanilla-CBF+FIFO","Vanilla-CBF+EDF","Vanilla-CBF+MaxWeight-AoI",
           "Static-WorstCase-CBF","SafeAge-NoConf","SafeAge-NoSched","Oracle-ZeroDelay")
KERNEL = None
EVALUATOR = None


def scheduler(method, samples, ages, eps, last, prob, obs, bounds):
    n = len(ages)
    if method in ("Vanilla-CBF+FIFO","SafeAge-NoSched"):
        return min(range(n), key=lambda i:last[i])
    if method=="Vanilla-CBF+EDF":
        # One requests service immediately after its last successful broadcast;
        # keep-last payload replacement preserves that request's release/deadline.
        relative=(4,6,5,7)
        return min(range(n),key=lambda i:(last[i]+relative[i],last[i],i))
    if method=="Vanilla-CBF+MaxWeight-AoI":
        return max(range(n),key=lambda i:prob[i]*((ages[i]+DT)**2))
    clearance = clearance_values(predicted(samples,ages,.5),obs,bounds)
    scale = max(DT,SPEED/ACCEL)+DT/2
    def rho(h):
        return ACCEL*h*(h/2+scale)
    benefit = [rho(s+DT+eps)-rho(eps) for s in ages]
    return KERNEL.schedule([1/(.25+max(0.,c)) for c in clearance], benefit, prob,1)[0]


def simulate(scene,regime,seed,method,trace=None,*,opening_m=None,blackout_start_s=None,blackout_s=0.):
    global KERNEL,EVALUATOR
    vanilla=method.startswith("Vanilla")
    if KERNEL is None and not vanilla:
        from native.safeage import Kernel
        KERNEL=Kernel()
    if EVALUATOR is None:
        EVALUATOR=Evaluation()
    state, routes, release, bounds, obs = geometry(scene,seed)
    if opening_m is not None:
        if scene!="bottleneck" or opening_m<=0:
            raise ValueError("positive opening_m requires the bottleneck scene")
        # Fix the two circular obstacles' radii while moving their centers.
        obs=[(x,math.copysign(r+opening_m/2,y),r) for x,y,r in obs]
    n=len(state)
    steps=round(HORIZON/DT)
    env,off,drift=tape(seed,regime,steps+MAX_DELAY+4,n,DT)
    samples=list(state)
    last=[0]*n
    # Initialization is a synchronized bootstrap snapshot, available to every method.
    stamps=[0.]*n
    prob=[.8]*n
    cal=[DelayedCalibrator(ALPHA,MAX_DELAY,initial_upper=n) for _ in range(n)]
    tickets=[c.issue(0) for c in cal]
    upper=[ticket.upper for ticket in tickets]
    waypoint=[0]*n
    finished=[None]*n
    snapshots=[]
    age_hist={}
    energy=0.
    fleet_brakes=full_backup=stopped=rx=attempts=qp_fail=0
    min_all=min_pair=math.inf
    collisions=violations=0
    in_contact=in_violation=False
    overflow_issues=timeout_labels=0
    bound_tight=0.
    oracle=method=="Oracle-ZeroDelay"
    blackout_grants=blackout_losses=0
    end_tick=None
    for tick in range(steps+MAX_DELAY+2):
        t=tick*DT
        if tick==steps and end_tick is None:
            end_tick=tick
        active=end_tick is None
        eps=CLOCK_BIAS+DRIFT*t
        # A grant is chosen at slot opening from past packets. The granted
        # publisher samples its payload at the closing control boundary.
        decision_ages=[max(0.,t-DT-s) for s in stamps]
        ok=False
        chosen=-1
        if tick>0 and not oracle:
            chosen=scheduler(method,samples,decision_ages,eps,last,prob,obs,bounds)
            ok=env[tick][chosen]
            if blackout_start_s is not None and blackout_start_s<=t<blackout_start_s+blackout_s:
                if active:
                    blackout_grants+=1
                    blackout_losses+=int(ok)
                ok=False
            if active:
                attempts+=1
                rx+=int(ok)
            # Only the selected sender reveals an ACK. Unscheduled links have
            # no ACK observations and policy inputs never include latent states.
            prob[chosen]=.88*prob[chosen]+.12*int(ok)
        for i,c in enumerate(cal):
            delivered=oracle or (i==chosen and ok)
            if tick==0:
                continue
            ticket=tickets[i]
            elapsed=tick-last[i]
            if ticket is not None and (delivered or elapsed>=c.overflow):
                label=min(c.overflow,tick-ticket.tick)
                c.observe(ticket,label,tick=tick)
                timeout_labels+=int(label==c.overflow)
                tickets[i]=None
            if delivered:
                last[i]=tick
                samples[i]=state[i]
                stamps[i]=t if oracle else t+off[i]+drift[i]*t
                if active:
                    tickets[i]=c.issue(tick)
                    upper[i]=tickets[i].upper
                    overflow_issues+=int(upper[i]==c.overflow)
        if not active:
            # Continue service on the terminal configuration until every
            # prediction issued before termination has a success or timeout.
            if all(k is None for k in tickets):
                break
            continue
        ages=[max(0.,t-s) for s in stamps]
        estimate=predicted(samples,ages)
        cmd=nominal(state, estimate,routes,waypoint,release,t,scene)
        if vanilla:
            u,feasible=EVALUATOR.vanilla(estimate,state,cmd,obs,bounds,DT,ACCEL,SPEED,RADIUS,CLEARANCE)
            slack=None
            blend=None
            emergency=not feasible
            qp_fail+=int(emergency)
        else:
            if method=="Static-WorstCase-CBF":
                guard=[MAX_DELAY*DT]*n
            elif method in ("SafeAge-ROS2","SafeAge-NoSched"):
                # The overflow class is an abstention on the uncapped gap.
                # Use the static design guard; the native core always takes
                # max(guard, realized_age + clock_error), even past timeout.
                guard=[min(q,MAX_DELAY)*DT for q in upper]
            else:
                guard=[0.]*n
            u,blend,slack=KERNEL.filter(state,samples,ages,cmd,obs,bounds,DT,ACCEL,SPEED,
                                        RADIUS,CLEARANCE,guard_ages=guard,
                                        clock_errors=[0. if oracle else eps]*n)
            emergency=slack < -1e-9
            bound_tight+=1-blend
        fleet_brakes+=int(emergency)
        full_backup+=int(emergency if vanilla else blend==0.)
        for i in range(n):
            age=tick-last[i]
            age_hist[age]=age_hist.get(age,0)+1
        swept,pair=EVALUATOR.swept(state,u,obs,bounds,RADIUS,DT)
        min_all=min(min_all,swept)
        min_pair=min(min_pair,pair)
        touching=swept < -1e-9
        unsafe=swept < CLEARANCE-1e-9
        collisions+=int(touching and not in_contact)
        violations+=int(unsafe and not in_violation)
        in_contact,in_violation=touching,unsafe
        for i,((x,y,vx,vy),(ax,ay)) in enumerate(zip(state,u)):
            nx=x+vx*DT+.5*ax*DT**2
            ny=y+vy*DT+.5*ay*DT**2
            nvx,nvy=vx+ax*DT,vy+ay*DT
            state[i]=(nx,ny,nvx,nvy)
            energy+=DT*(ax*ax+ay*ay)
            gx,gy=routes[i][-1]
            if finished[i] is None and math.hypot(nx-gx,ny-gy)<=.15 and math.hypot(nvx,nvy)<=.22:
                finished[i]=(tick+1)*DT
            if math.hypot(nvx,nvy)<.05:
                stopped+=1
            if trace is not None:
                trace.writerow((tick,i,t+DT,nx,ny,nvx,nvy,ax,ay,chosen,int(ok),tick-last[i],upper[i],
                                blend,slack,swept,pair))
        snapshots.append([(x,y) for x,y,_,_ in state])
        if all(v is not None for v in finished):
            end_tick=tick+1
    if any(c.pending_count for c in cal):
        raise AssertionError("undrained prediction at termination")
    n_done=sum(v is not None for v in finished)
    elapsed=end_tick*DT
    window=max(0,end_tick-round(3./DT))
    # Any meaningful displacement within the final 3 s counts as motion.
    deadlock=int(n_done<n and all(
        max(math.dist(snapshots[window][i],frame[i]) for frame in snapshots[window:])<.12
        for i in range(n) if finished[i] is None))
    accum=0
    for quantile_age,num in sorted(age_hist.items()):
        accum+=num
        if accum>=.95*n*end_tick:
            break
    row=dict(suite="main",scene=scene,regime=regime,seed=seed,method=method,n_agents=n,
             collision=int(collisions>0),violation=int(violations>0),min_clearance=min_all,
             min_pair_clearance_m=min_pair,completed_agents=n_done,all_completed=int(n_done==n),
             completion_time_s=elapsed if n_done==n else "",censored_time_s=elapsed,
             throughput_agents_min=60*n_done/elapsed,deadlock=deadlock,control_effort=energy/n,
             emergency_fraction=fleet_brakes/end_tick,safe_stop_fraction=full_backup/end_tick,
             full_backup_steps=full_backup,stopped_fraction=stopped/(n*end_tick),
             rx_success=rx,max_age_s=max(age_hist)*DT,p95_age_s=quantile_age*DT,qp_failures=qp_fail,
             coverage_misses=sum(c.n_misses for c in cal),coverage_trials=sum(c.n_observed for c in cal),
             overflow_forecasts=overflow_issues,timeout_labels=timeout_labels,tx_attempts=attempts,
             collision_episodes=collisions,violation_episodes=violations,braking_steps=fleet_brakes,
             mean_blend_loss="" if vanilla else bound_tight/end_tick,
             unfinished_agents=n-n_done,coverage_miss_bound=sum(c.miss_count_bound() for c in cal),
             steps=end_tick)
    if blackout_start_s is not None:
        row.update(suite="boundary",opening_m="" if opening_m is None else abs(obs[0][1]-obs[1][1])-obs[0][2]-obs[1][2],
                   blackout_start_s=blackout_start_s,blackout_s=blackout_s,
                   blackout_grants=blackout_grants,blackout_suppressed_acks=blackout_losses)
    return {k:round(v,9) if isinstance(v,float) else v for k,v in row.items()}
