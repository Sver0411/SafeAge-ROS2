"""Fixed SafeAge v2 wire and outward integer physical-age bounds. Units are ns/mm."""
from dataclasses import dataclass
import math
import struct
from zlib import crc32

PROBE, STATE, COMMAND, BRAKE = 1, 2, 3, 4
WIRE = struct.Struct(">4sBBBB4Q4q7iHHiI")
FRAME_BYTES = WIRE.size
assert FRAME_BYTES == 112
NS = 1_000_000_000
MAX_LEASE_NS = 800_000_000
STAMP_LIMIT = 1 << 60


@dataclass(frozen=True)
class Frame:
    kind: int
    robot: int
    controller_epoch: int
    robot_epoch: int
    seq: int
    ack: int = 0
    t0: int = 0
    s1: int = 0
    s2: int = 0
    valid_until: int = 0
    x: int = 0
    y: int = 0
    vx: int = 0
    vy: int = 0
    ax: int = 0
    ay: int = 0
    endpoint_mm: int = 0
    segment: int = 0
    speed_limit_mm_s: int = 0
    progress_mm: int = 0
    flags: int = 0

    def valid(self):
        if (self.kind not in (PROBE, STATE, COMMAND, BRAKE) or not 0 <= self.robot < 64
                or not 0 <= self.flags <= 1 or min(self.controller_epoch, self.seq) <= 0
                or (self.kind != PROBE and self.robot_epoch == 0)
                or any(abs(v) > STAMP_LIMIT for v in (self.t0,self.s1,self.s2,self.valid_until))):
            return False
        if self.kind == PROBE:
            return self.s1 == self.s2 == self.valid_until == 0
        if self.s1 > self.s2:
            return False
        if self.kind == STATE:
            return self.valid_until == 0
        return 0 < self.valid_until - self.s2 <= MAX_LEASE_NS

    def encode(self):
        if not self.valid():
            raise ValueError("invalid v2 frame")
        raw = WIRE.pack(b"SAB2", 2, self.kind, self.flags, self.robot,
                        self.controller_epoch, self.robot_epoch, self.seq, self.ack,
                        self.t0, self.s1, self.s2, self.valid_until, self.x, self.y,
                        self.vx, self.vy, self.ax, self.ay, self.endpoint_mm,
                        self.segment, self.speed_limit_mm_s, self.progress_mm, 0)
        return raw[:-4] + struct.pack(">I", crc32(raw[:-4]))

    @classmethod
    def decode(cls, data):
        if len(data) != FRAME_BYTES:
            raise ValueError("wrong frame length")
        magic, version, kind, flags, robot, *fields, checksum = WIRE.unpack(data)
        if magic != b"SAB2" or version != 2 or checksum != crc32(data[:-4]):
            raise ValueError("invalid header or checksum")
        result = cls(kind, robot, *fields, flags=flags)
        if not result.valid():
            raise ValueError("invalid v2 frame")
        return result


def age_upper_ns(t0, s1, s2, t3, sample, arrival, now, ppb=100_000):
    """Return None for inconsistent causality, otherwise an upper bound in physical ns."""
    if (not 0 <= ppb <= 10_000_000 or not t0 <= t3 <= now or s1 > s2 or arrival > now
            or any(abs(s) > STAMP_LIMIT for s in (t0,s1,s2,t3,sample,arrival,now))):
        return None
    slow, fast = NS - ppb, NS + ppb
    if (s2-s1)*slow > (t3-t0+4)*fast:
        return None
    a, b = sample-s1, sample-s2
    lo = t0 - 4 + (a*(slow if a >= 0 else fast))//(fast if a >= 0 else slow)
    hi = min(arrival+1, t3 + 4 - ((-b*(fast if b >= 0 else slow))//(slow if b >= 0 else fast)))
    if lo > hi:
        return None
    return (max(0,now+1-lo)*NS + slow-1)//slow


def _up(x, scale):
    if not math.isfinite(x) or abs(x) > 1e6:
        raise ValueError("SI quantity out of range")
    n, d = x.as_integer_ratio()
    return -((-n*scale)//d)


def _center(x):
    # Truncation on each coordinate; 2 mm Euclidean envelope is added below.
    if not math.isfinite(x) or abs(x) > 1e6:
        raise ValueError("position outside supported arena")
    n,d = x.as_integer_ratio()
    return (1 if n >= 0 else -1)*(abs(n)*1000//d)


def _ceildiv(n,d):
    return (n+d-1)//d


def mixed_ok(samples, ages, obs, bounds, accel, speed, radius, clearance, *,
             hold=.04, lag=.002, brake=None, error=.001, moving=None):
    """Conservative swept stopping disks, all directions and any command switches.

    Ages, hold and lag are upper bounds in physical seconds. A False moving flag
    requires an observed park and proof that no outstanding command can move it.
    The brake provides constant guaranteed deceleration until speed is zero.
    """
    if not 1 <= len(samples) <= 64 or len(ages) != len(samples) or len(bounds) != 4:
        return False
    if brake is None:
        brake = accel
    if moving is None:
        moving = [True]*len(samples)
    if (len(moving) != len(samples) or min(accel,speed,brake) <= 0
            or min(radius,clearance,error,hold,lag,*ages) < 0):
        return False
    try:
        A,V = _up(accel,1000), _up(speed,1000)
        B = -_up(-brake,1000)
        if not B:
            return False
        horizon = _up(hold,1000) + _up(lag,1000)
        R,C,E = _up(radius,1000),_up(clearance,1000),_up(error,1000)
        walls = (_up(bounds[0],1000), -_up(-bounds[1],1000),
                 _up(bounds[2],1000), -_up(-bounds[3],1000))
        obstacles = [(_center(x),_center(y),_up(r,1000)+2) for x,y,r in obs]
        disks = []
        for (x,y,vx,vy),age,active in zip(samples,ages,moving):
            reach = R+E+2
            if active:
                t = _up(age,1000)+horizon
                u,w = _up(abs(vx),1000),_up(abs(vy),1000)
                v = min(V, _ceil_sqrt(u*u+w*w))
                top = min(V,v+_ceildiv(A*t,1000))
                reach += min(_ceildiv(V*t,1000), _ceildiv(2000*v*t+A*t*t,2_000_000))
                reach += _ceildiv(top*top,2*B)
            elif vx != 0 or vy != 0:
                return False
            cx,cy = _center(x),_center(y)
            if min(cx-walls[0],walls[1]-cx,cy-walls[2],walls[3]-cy) < reach+C:
                return False
            if any((cx-ox)**2+(cy-oy)**2 < (reach+r+C)**2
                   for ox,oy,r in (*disks,*obstacles)):
                return False
            disks.append((cx,cy,reach))
        return True
    except (OverflowError, ValueError):
        return False


def _ceil_sqrt(x):
    r = math.isqrt(x)
    return r + (r*r < x)

class LeaseReceiver:
    """Actuator admission for a robot that emitted Frame STATE; clock in robot-local ns."""
    def __init__(self, robot, robot_epoch=1):
        self.robot=robot
        self.robot_epoch=robot_epoch
        self.controller_epoch=0
        self.offered=None
        self.accepted=0
        self.current=None
        self.last=-STAMP_LIMIT
        self.clock_fault=False

    def _clock(self,now):
        self.clock_fault |= abs(now)>STAMP_LIMIT or now<self.last
        self.last=now
        if self.clock_fault:
            self.current=None
        return not self.clock_fault

    def offer(self,report,now=None):
        """Register a local sample before attempted transmission; repeats return the cached sample."""
        if now is None:
            now=report.s2
        if (not self._clock(now) or not report.valid() or report.kind!=STATE
                or report.robot!=self.robot or report.robot_epoch!=self.robot_epoch
                or report.controller_epoch<self.controller_epoch or report.s2>now):
            return False
        if report.controller_epoch!=self.controller_epoch:
            self.controller_epoch=report.controller_epoch
            self.accepted=0
            self.offered=None
            self.current=None
        if self.offered and report.seq<=self.offered.seq:
            return report==self.offered
        self.offered=report
        return True

    def apply(self,cmd,now):
        z=self.offered
        if (not self._clock(now) or z is None or not cmd.valid() or cmd.kind not in (COMMAND,BRAKE)
                or cmd.robot!=self.robot or cmd.robot_epoch!=self.robot_epoch
                or cmd.controller_epoch!=self.controller_epoch or cmd.seq!=z.seq
                or cmd.seq<=self.accepted or cmd.flags!=z.flags
                or (cmd.t0,cmd.s1,cmd.s2)!=(z.t0,z.s1,z.s2) or not z.s2<=now<cmd.valid_until):
            return False
        self.accepted=cmd.seq
        self.current=cmd if cmd.kind==COMMAND else None
        return True

    def covers(self,now,end):
        """A look-ahead for a whole sampled hold; equality at its right endpoint permits braking there."""
        if not self._clock(now) or self.current is None:
            return False
        if now>=self.current.valid_until:
            self.current=None
            return False
        return now<=end<=self.current.valid_until
