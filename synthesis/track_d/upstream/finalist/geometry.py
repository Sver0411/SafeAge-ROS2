"""Frozen metric routes and conservative rectangular occupancy queries (millimetres)."""
from bisect import bisect_right
from dataclasses import dataclass
from functools import lru_cache
from math import ceil, dist, hypot
from safeage.scenes import make_scene, point_segment_distance, segment_distance
from comparison.reference.experiments.navigation import geometry

CELL = 32
SUITES = ("stress20", "common25", "tail25")
SCENES = ("crossing", "corridor", "bottleneck")
CHANNELS = {
    "stress20": ("gilbert-elliott", "pareto-fades", "sudden-shift", "clock-skew"),
    "common25": ("light", "bursty", "outage", "shifted-multipath"),
    "tail25": ("pareto-shift",),
}


class Route:
    def __init__(self, points):
        self.points = points
        self.ends = [0.]
        self.directions = []
        for a, b in zip(points, points[1:]):
            length = dist(a, b)
            self.ends.append(self.ends[-1]+length)
            self.directions.append(((b[0]-a[0])/length, (b[1]-a[1])/length))
        self.length = self.ends[-1]
        self.cells = ceil(self.length/CELL)
        self.centers = [self.at(min(self.length,(k+.5)*CELL)) for k in range(self.cells)]

    def seg(self, s):
        return min(len(self.directions)-1, bisect_right(self.ends,s)-1)

    def at(self, s):
        k = self.seg(s)
        x,y = self.points[k]
        dx,dy = self.directions[k]
        t = s-self.ends[k]
        return x+t*dx, y+t*dy

    def cell(self, s):
        return min(self.cells-1, max(0, int(s//CELL)))


class Conflict:
    """Rectangle-sum index over cell pairs whose clearance lower bound fails."""
    def __init__(self, a, b, diameter):
        rows = [[0]*(1+b.cells)]
        # Euclidean points within a cell are at most CELL/2 from its sample,
        # including a shortened final cell whose sample can be its endpoint.
        limit = (diameter+CELL)**2
        for x,y in a.centers:
            prev = rows[-1]
            count = 0
            row = [0]
            for k,(u,v) in enumerate(b.centers):
                count += (x-u)**2+(y-v)**2 < limit
                row.append(prev[k+1]+count)
            rows.append(row)
        self.rows = rows

    def blocked(self, a,b,c,d):
        row,prev = self.rows[b+1],self.rows[a]
        return row[d+1]-row[c]-prev[d+1]+prev[c] > 0


@dataclass
class Course:
    suite: str
    scene: str
    routes: list
    segments: list
    discs: list
    radius: int
    reserve: int
    wall_reserve: int
    vmax: int
    dt: int
    horizon: int
    release: list
    limits: list
    protected: dict
    physical: dict
    entries: list
    exits: list

    def wall_clearance(self, i, s):
        route = self.routes[i]
        best = float("inf")
        for k,a in enumerate(route.points[:-1]):
            if s < route.ends[k]:
                break
            b = route.at(min(route.ends[k+1],s))
            for c,d in self.segments:
                best = min(best, segment_distance(a,b,c,d) if a != b else point_segment_distance(a,c,d))
            for x,y,r in self.discs:
                best = min(best, (point_segment_distance((x,y),a,b) if a != b else dist(a,(x,y)))-r)
        return best-self.radius


@lru_cache(maxsize=3)
def course(suite, scene, seed, split="test", gate_delta_mm=0):
    if scene == "impossible-swap":
        vertices=[[(-2000,0),(2000,0)],[(2000,0),(-2000,0)],[(-2100,1100),(2100,1100)]]
        corners=[(-3200,-1200),(3200,-1200),(3200,2000),(-3200,2000)]
        segments=list(zip(corners,corners[1:]+corners[:1]))
        discs=[]
        radius,reserve,wall_reserve,vmax,dt,horizon=180,80,3,680,50,500
        release=[0]*3
    elif suite == "stress20":
        original = make_scene("narrow-corridor" if scene=="corridor" else scene, seed)
        mids = [[(-1050,950),(0,0),(1050,900)], [(-1050,-920),(0,0),(1150,-900)],
                [(1100,0),(0,0),(-1200,0)]] if scene=="bottleneck" else [[],[],[]]
        vertices = [[p[0],*mid,p[-1]] for p,mid in zip(original.paths,mids)]
        segments,discs = original.walls,[]
        radius,reserve,wall_reserve,vmax,dt,horizon = 180,80,3,680,50,500
        release = [0]*3
    else:
        start,goals,release_s,bounds,obs = geometry(scene, seed)
        vertices = [[(s[0],s[1]),*g] for s,g in zip(start,goals)]
        vertices = [[(1000*x,1000*y) for x,y in v] for v in vertices]
        l,r,b,t = [1000*z for z in bounds]
        corners = [(l,b),(r,b),(r,t),(l,t)]
        segments = list(zip(corners,corners[1:]+corners[:1]))
        discs = [(1000*x,1000*y,1000*z) for x,y,z in obs]
        radius,reserve,wall_reserve,vmax,dt,horizon = 160,60,60,860,40,600
        release = [ceil(t*1000/dt) for t in release_s]
    # Development routes are geometrically distinct, including conflict lengths
    # and releases. The historical test geometries are untouched.
    scale = {"train":1.25, "cal":1.15, "validation":1.08, "test":1.0}[split]
    def stretch(p):
        return (p[0]*scale,p[1]*scale)
    routes = [Route([stretch(p) for p in points]) for points in vertices]
    segments = [(stretch(p),stretch(q)) for p,q in segments]
    discs = [(x*scale,y*scale,z*scale) for x,y,z in discs]
    # Shared entrance and downstream exit in route coordinates. The reserved
    # segment includes an exit buffer; occupied queries use both absolute bounds.
    entries, exits = [], []
    for rt in routes:
        near = [k for k,p in enumerate(rt.centers) if abs(p[0]) <= 820*scale and abs(p[1])<=820*scale]
        entries.append(max(0,(min(near)*CELL if near else rt.length*.40)-200))
        exits.append(min(rt.length,((max(near)+1)*CELL if near else rt.length*.60)+240))
    args = Course(suite,scene,routes,segments,discs,radius,reserve,wall_reserve,vmax,dt,horizon,
                  release,[],{},{},entries,exits)
    for i,r in enumerate(routes):
        # Static obstacles are exact on the geometric path. If a prefix hits the
        # floor, binary search the first unsafe arc length; equality is allowed.
        lo,hi = 0., r.length
        if args.wall_clearance(i,hi) < wall_reserve:
            for _ in range(38):
                mid = (lo+hi)/2
                if args.wall_clearance(i,mid) >= wall_reserve:
                    lo=mid
                else:
                    hi=mid
            hi=lo
        args.limits.append(hi)
        for j in range(i):
            args.protected[i,j] = Conflict(r,routes[j],2*radius+reserve+gate_delta_mm)
            args.physical[i,j] = Conflict(r,routes[j],2*radius+3)
    return args
