"""Integer-millimetre routes, deterministic seeded geometry, and swept distance."""
from dataclasses import dataclass
from math import ceil, hypot
from random import Random

DT = 50
RADIUS = 180
PHYSICAL = 2 * RADIUS + 3
TARGET_CLEARANCE = 80
SPEED = 720  # rigorous Euclidean mm/s upper bound including waypoint rounding
SCENARIOS = ("crossing", "narrow-corridor", "bottleneck")
HORIZON = 500  # 25 s


@dataclass(frozen=True)
class Scene:
    paths: list
    walls: list
    precedence: list
    wall_clearances: list


def point_segment_distance(p, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    t = max(0, min(1, ((p[0]-a[0])*dx + (p[1]-a[1])*dy) / (dx*dx+dy*dy)))
    return hypot(p[0]-a[0]-t*dx, p[1]-a[1]-t*dy)


def segment_distance(a, b, c, d):
    def side(p, q, r):
        return (q[0]-p[0])*(r[1]-p[1]) - (q[1]-p[1])*(r[0]-p[0])
    if side(a,b,c)*side(a,b,d) < 0 and side(c,d,a)*side(c,d,b) < 0:
        return 0
    return min(point_segment_distance(a,c,d), point_segment_distance(b,c,d),
               point_segment_distance(c,a,b), point_segment_distance(d,a,b))


def swept_distance(p, q, r, s):
    dx, dy = p[0]-r[0], p[1]-r[1]
    vx, vy = q[0]-p[0]-s[0]+r[0], q[1]-p[1]-s[1]+r[1]
    vv = vx*vx + vy*vy
    t = max(0, min(1, -(dx*vx+dy*vy)/vv)) if vv else 0
    return hypot(dx+t*vx, dy+t*vy)


def route(vertices, speed):
    points = [vertices[0]]
    for end in vertices[1:]:
        start = points[-1]
        dx, dy = end[0]-start[0], end[1]-start[1]
        steps = ceil(hypot(dx,dy) / (speed*DT/1000))
        points.extend((round(start[0]+dx*i/steps), round(start[1]+dy*i/steps)) for i in range(1,steps+1))
    assert all(hypot(b[0]-a[0],b[1]-a[1]) <= SPEED*DT/1000 for a,b in zip(points,points[1:]))
    return points


def make_scene(name, seed):
    rng = Random(880000 + seed*17 + SCENARIOS.index(name))
    # Every agent follows a piecewise linear route in one of these physical arenas.
    jitter = [rng.randrange(-180, 181) for _ in range(3)]
    if name == "crossing":
        vertices = [[(-2600+jitter[0],0),(2700,0)], [(0,-2650+jitter[1]),(0,2700)],
                    [(-2200+jitter[2],2100),(2200,-2100)]]
        height = 3200
    elif name == "narrow-corridor":
        lane = rng.randrange(201, 320)
        vertices = [[(-2400+jitter[0],lane),(3400,lane)],
                    [(2650+jitter[1],-lane),(-3400,-lane)],
                    [(-3500,int(lane*1.04)),(2350,int(lane*1.04))]]
        height = lane + rng.randrange(235, 300)
    else:
        # Three branching routes share one physical opening in the partition x=0.
        vertices = [[(-2750+jitter[0],1250),(-1050,950),(0,0),(1050,900),(2650,1300)],
                    [(-2950+jitter[1],-1400),(-1050,-920),(0,0),(1150,-900),(2700,-1250)],
                    [(2800+jitter[2],0),(1100,0),(0,0),(-1200,0),(-2900,0)]]
        height = 1950
    corners = [(-3900,-height),(3900,-height),(3900,height),(-3900,height)]
    walls = list(zip(corners, corners[1:]+corners[:1]))
    if name == "bottleneck":
        walls.extend([((0,-height),(0,-445)), ((0,445),(0,height))])
    paths = [route(v, rng.randrange(615, 686)) for v in vertices]
    # Indexed mutual exclusion only where two intersecting routes actually overlap.
    # A lower-ranked robot may enter after the higher-ranked robot ACKs its exit.
    precedence = [[] for _ in paths]
    if name != "narrow-corridor":
        guard = rng.randrange(555, 735)
        for i, path in enumerate(paths):
            for j in range(i):
                conflict = [(a,b) for a,p in enumerate(path) for b,q in enumerate(paths[j])
                            if (p[0]-q[0])**2+(p[1]-q[1])**2 < guard**2]
                if conflict:
                    precedence[i].append((j, min(a for a,b in conflict), max(b for a,b in conflict)))
    clearance = []
    for path in paths:
        vals = [min(segment_distance(a,b,w,z) for w,z in walls)-RADIUS for a,b in zip(path,path[1:])]
        assert min(vals) >= 0
        clearance.append(vals)
    return Scene(paths, walls, precedence, clearance)
