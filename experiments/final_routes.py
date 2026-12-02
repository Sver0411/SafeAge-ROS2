"""Arc-length authorities, robust cell conflicts and a fair compound reservation."""
from bisect import bisect_right
from dataclasses import dataclass
from functools import lru_cache
import math

from native.tracking import tracking_envelope
from native.final_kernel import Kernel
from .navigation import ACCEL, SPEED, CLEARANCE, RADIUS, geometry

DISTURBANCE = .02
OMEGA = 4.
TRACK = tracking_envelope(SPEED, ACCEL, CLEARANCE, DISTURBANCE, OMEGA)
A = TRACK.reference_accel
V = TRACK.reference_speed
CELL_MM = 40


class Path:
    def __init__(self, points):
        self.points = tuple(points)
        self.knots = [0.]
        self.unit = []
        for (x,y), (xx,yy) in zip(points,points[1:]):
            d = math.hypot(xx-x, yy-y)
            self.knots.append(self.knots[-1]+d)
            self.unit.append(((xx-x)/d, (yy-y)/d))
        self.length = self.knots[-1]
        self.last_mm = math.ceil(1000*self.length)

    def segment(self, s):
        return min(len(self.unit)-1, max(0, bisect_right(self.knots,s+1e-11)-1))

    def position(self, s, seg=None):
        seg = self.segment(s) if seg is None else seg
        delta = min(self.length,s)-self.knots[seg]
        x,y = self.points[seg]
        dx,dy = self.unit[seg]
        return x+delta*dx, y+delta*dy

    def at_axis(self, axis, direction, value):
        for k,(start,end) in enumerate(zip(self.points,self.points[1:])):
            a,b = direction*start[axis], direction*end[axis]
            if a <= value <= b and b>a:
                return self.knots[k]+(value-a)/(b-a)*(self.knots[k+1]-self.knots[k])
        raise ValueError("route fails to span the reservation plane")


def cell_geometry(path):
    result = []
    for k in range(path.last_mm//CELL_MM+1):
        lo,hi = .001*k*CELL_MM, min(path.length,.001*(k+1)*CELL_MM)
        x,y = path.position((lo+hi)/2)
        result.append((round(x*1000),round(y*1000)))
    return result


def conflicts_for(i, centers, obstacles, bounds):
    # Every route point in cell k is within 20 mm (arc) + 1 mm (XY
    # quantization) of its integer midpoint, including a corner inside k.
    pair_r = math.ceil(1000*(2*RADIUS+TRACK.reference_clearance))+CELL_MM+2
    obstacle_r = math.ceil(1000*(RADIUS+TRACK.reference_clearance))+CELL_MM//2+1
    n = len(centers)
    result = []
    for x,y in centers[i]:
        triples = []
        for j,other in enumerate(centers):
            if i == j:
                continue
            conflict = [k for k,(xx,yy) in enumerate(other)
                        if abs(x-xx)<=pair_r and abs(y-yy)<=pair_r and
                        (x-xx)**2+(y-yy)**2<=pair_r**2]
            if conflict:
                triples.append((j,conflict[0],conflict[-1]))
        if (min(x-bounds[0]*1000, bounds[1]*1000-x, y-bounds[2]*1000, bounds[3]*1000-y)
                <= obstacle_r or any((x-round(ox*1000))**2+(y-round(oy*1000))**2 <=
                    (obstacle_r+math.ceil(1000*r)+1)**2 for ox,oy,r in obstacles)):
            triples.append((n,0,0))
        result.append(triples)
    return result


class RouteSafety:
    def __init__(self, paths, obstacles, bounds, backend):
        self.kernel = Kernel(backend)
        self.paths = paths
        centers = [cell_geometry(p) for p in paths]
        self.conflicts = [self.kernel.prepare_conflicts(conflicts_for(i,centers,obstacles,bounds))
                          for i in range(len(paths))]

    def authorize(self, i, lower_mm, upper_mm, target_mm, ask_mm):
        """Highest permitted integer endpoint without crossing any occupied cell.

        Start at the selected stream's known lower bound, so a full reservation
        also validates the entire route between that observation and the exit.
        """
        start = max(0,lower_mm[i])
        target = min(self.paths[i].last_mm,max(start,target_mm))
        lo = [v//CELL_MM for v in lower_mm]+[0]
        hi = [v//CELL_MM for v in upper_mm]+[0]
        return self.kernel.authorize(start,target,ask_mm,CELL_MM,lo,hi,self.conflicts[i])


@dataclass(frozen=True)
class World:
    paths: tuple
    release: tuple
    bounds: tuple
    obstacles: tuple
    safety: RouteSafety
    bay_mm: tuple
    exit_mm: tuple


@lru_cache(maxsize=12)
def world(scene, seed, backend):
    if scene=="order-swap":
        # Reuse corridor longitudinal jitters and releases; the wall spacing
        # makes every longitudinal order inversion physically impossible.
        start,ends,release,_,_=geometry("corridor",seed)
        state=[(x,0.,0.,0.) for x,_,_,_ in start]
        goals=[[(route[-1][0],0.)] for route in ends]
        bounds,obs=(-7.,7.,-.32,.32),[]
    else:
        state, goals, release, bounds, obs = geometry(scene,seed)
    paths = tuple(Path([s[:2],*g]) for s,g in zip(state,goals))
    bays,exits = [],[]
    for i,p in enumerate(paths):
        axis = int(scene=="crossing" and i>=2)
        direction = 1 if p.points[-1][axis]>p.points[0][axis] else -1
        bound = {"crossing":.84,"bottleneck":.52,"corridor":.42,"order-swap":.42}[scene]
        bays.append(math.floor(1000*p.at_axis(axis,direction,-bound)))
        exits.append(math.ceil(1000*p.at_axis(axis,direction,bound+.06)))
    return World(paths,tuple(release),tuple(bounds),tuple(obs),RouteSafety(paths,obs,bounds,backend),
                 tuple(bays),tuple(exits))


class Reservation:
    """Fair, possibly concurrent compound grants over entire independently swept sets."""
    def __init__(self, scene, w, groups=((0,),(1,),(2,),(3,))):
        self.w = w
        self.scene = scene
        self.groups = groups
        self.group_of = {i:g for g,members in enumerate(groups) for i in members}
        self.status = ["idle"]*len(groups)
        self.requested = [-1]*len(groups)
        self.exit_count = [0]*4
        self.last_seq = [-1]*4
        self.confirmed = [0]*4
        self.last_exit = -1
        self.last_exit_group = -1
        self.wait = [0]*len(groups)
        self.expired_owner_ticks = 0
        self.active_owners = []
        self.concurrent_ticks = 0
        self.peak_concurrent = 0

    @property
    def owner(self):
        return self.active_owners[0] if self.active_owners else -1

    def observe(self,i,seq,q_mm):
        g=self.group_of[i]
        if self.status[g]!="active" or seq<=self.last_seq[i]:
            return
        self.last_seq[i]=seq
        self.exit_count[i]=self.exit_count[i]+1 if q_mm>=self.w.exit_mm[i]+40 else 0
        self.confirmed[i]=max(self.confirmed[i],q_mm)

    def footprint(self,low,high):
        floor=list(low)
        ceiling=list(high)
        for g in self.active_owners:
            for i in self.groups[g]:
                if self.exit_count[i]<2:
                    # Only authenticated observations retire prefix. Keep the
                    # exit occupied through two qualifying fresh observations.
                    floor[i]=min(floor[i],self.confirmed[i],self.w.exit_mm[i])
                    ceiling[i]=max(ceiling[i],self.w.exit_mm[i]+60)
        return floor,ceiling

    def step(self,tick,low,high,kernel,lead=None):
        for g in self.active_owners[:]:
            if all(self.exit_count[i]>=2 for i in self.groups[g]):
                self.active_owners.remove(g)
                self.status[g]="done"
                self.last_exit=tick
                self.last_exit_group=g
        for g,members in enumerate(self.groups):
            # Request a travel appointment before reaching the bay. A finite
            # causal forecast moves the request forward by V times its lead.
            if self.status[g]=="idle" and any(low[i]>=self.w.bay_mm[i]-800-
                    (math.floor(1000*V*.04*lead[i]) if lead else 0) for i in members):
                self.status[g]="waiting"
                self.requested[g]=tick
            if self.status[g]=="waiting":
                self.wait[g]=max(self.wait[g],tick-self.requested[g])
        # In request order, acquire all feasible disjoint compounds. Failed
        # requests keep their original timestamp. An owner never waits for a
        # second resource, and younger overlapping requests cannot bypass an
        # older feasible one.
        candidates=[st=="waiting" for st in self.status]
        while any(candidates):
            g=kernel.token(self.requested,candidates)
            candidates[g]=False
            members=self.groups[g]
            floor,proposed=self.footprint(low,high)
            for i in members:
                proposed[i]=max(proposed[i],self.w.exit_mm[i]+60)
            if any(self.w.safety.authorize(i,floor,proposed,self.w.exit_mm[i]+60,
                      self.w.exit_mm[i]+60)<self.w.exit_mm[i]+60 for i in members):
                continue
            self.active_owners.append(g)
            self.status[g]="active"
            for i in members:
                self.exit_count[i]=0
                self.last_seq[i]=tick
                self.confirmed[i]=low[i]
        self.concurrent_ticks+=int(len(self.active_owners)>1)
        self.peak_concurrent=max(self.peak_concurrent,len(self.active_owners))

    def target(self,i):
        return (self.w.paths[i].last_mm if self.status[self.group_of[i]] in ("active","done")
                else self.w.bay_mm[i])
