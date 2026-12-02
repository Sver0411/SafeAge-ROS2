"""Metric scenes and the common route-following policy."""
import math
import random

SCENES = ("crossing", "corridor", "bottleneck")
DT = .04
ACCEL = 1.35
SPEED = .86
RADIUS = .16
CLEARANCE = .06
HORIZON = 24.
MAX_DELAY = 14
ALPHA = .15
CLOCK_BIAS = .012
DRIFT = .00012


def geometry(name, seed):
    rng = random.Random(331321 + seed * 109 + SCENES.index(name))
    if name == "crossing":
        bounds = (-5.0, 5.0, -5.0, 5.0)
        routes = [
            [(-3.35, -.38), (3.35, -.38)], [(3.2, .38), (-3.2, .38)],
            [(.38, -3.22), (.38, 3.22)], [(-.38, 3.33), (-.38, -3.33)]]
        obs = [(-1.9, -1.9, .53), (1.7, 1.9, .46)]
    else:
        bounds = (-7., 7., -1.64, 1.64)
        obs = [(-.86, 1.54, .29), (.7, -1.54, .30)]
        routes = []
        if name == "bottleneck":
            bounds = (-7., 7., -2.05, 2.05)
            obs = [(0., -1.36, .75), (0., 1.36, .75)]
        for direction, start, end in [(1, -3.35, 5.0), (-1, 3.42, -5.0),
                                       (1, -5., 3.35), (-1, 5.05, -3.42)]:
            lane = -.58 * direction
            points = [(start, lane)]
            if name == "bottleneck":
                points += [(-1.35*direction, lane), (-.52*direction, -.26*direction),
                           (.52*direction, -.26*direction), (1.35*direction, lane)]
            points.append((end, lane))
            routes.append(points)
    state, goals, release = [], [], []
    for i, points in enumerate(routes):
        sx, sy = points[0]
        state.append((sx + rng.uniform(-.16,.16), sy + rng.uniform(-.09,.09), 0., 0.))
        goals.append(points[1:])
        release.append(rng.uniform(0., .8) + (.45 if i >= 2 else 0.))
    return state, goals, release, bounds, obs


def predicted(samples, ages, lookahead=0.):
    return [(x+(a+lookahead)*vx, y+(a+lookahead)*vy, vx, vy)
            for (x,y,vx,vy), a in zip(samples,ages)]


def clearance_values(estimate, obs, bounds):
    clearances = []
    for i,(x,y,_,_) in enumerate(estimate):
        c = min(x-bounds[0], bounds[1]-x, y-bounds[2], bounds[3]-y) - RADIUS
        for ox,oy,r in obs:
            c = min(c, math.hypot(ox-x,oy-y)-r-RADIUS)
        for j,(xx,yy,_,_) in enumerate(estimate):
            if i != j:
                c = min(c, math.hypot(xx-x,yy-y)-2*RADIUS)
        clearances.append(c)
    return clearances


def nominal(states, estimate, routes, waypoints, release, t, scene):
    actions = []
    for i,(x,y,vx,vy) in enumerate(states):
        route = routes[i]
        k = waypoints[i]
        while k+1 < len(route) and math.hypot(route[k][0]-x,route[k][1]-y)<.24:
            k+=1
        waypoints[i]=k
        dx, dy = route[k][0]-x, route[k][1]-y
        length = math.hypot(dx,dy)
        speed = min(SPEED, 1.5*length) if k==len(route)-1 else SPEED
        # Perpendicular flows use a fixed priority at the crossing. A lower
        # priority unit may enter once the opposing stream has passed.
        if scene=="crossing" and i>=2 and .58<abs(y)<1.55 and y*dy<0:
            for j in (0,1):
                xx,_,vxx,_ = estimate[j]
                direction = 1 if j==0 else -1
                if -.9 < xx*direction < .70 and vxx*direction >= -.02:
                    speed = 0.
        if t < release[i]:
            speed = 0.
        factor = speed / max(1e-9,length)
        ux, uy = (factor*dx-vx)/.40, (factor*dy-vy)/.40
        clip = min(1., ACCEL / max(1e-9, math.hypot(ux,uy)))
        actions.append((clip*ux,clip*uy))
    return actions
