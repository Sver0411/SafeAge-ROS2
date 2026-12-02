"""Primary reservation and radio decisions with an independent Python backend."""
import ctypes as C
from functools import lru_cache
import hashlib
import math
import os
from pathlib import Path
import platform
import shlex
import subprocess
import tempfile

from .build_identity import FLAGS, ROOT


class Interval(C.Structure):
    _fields_ = [(field, C.c_uint16) for field in ("peer", "first", "last")]


@lru_cache(maxsize=1)
def _library():
    compiler = shlex.split(os.environ.get("CXX", "c++"))
    source = ROOT / "native/final_kernel.cpp"
    digest = hashlib.sha256()
    for item in (source.read_bytes(), source.with_suffix(".h").read_bytes(),
                 repr([compiler, FLAGS, platform.machine(), platform.system()]).encode(),
                 subprocess.check_output([*compiler, "--version"])):
        digest.update(item)
    darwin = platform.system() == "Darwin"
    directory = ROOT / "build/final_native"
    directory.mkdir(exist_ok=True, parents=True)
    path = directory / (digest.hexdigest() + (".dylib" if darwin else ".so"))
    if not path.is_file():
        with tempfile.TemporaryDirectory(dir=directory) as tmp:
            output = Path(tmp) / path.name
            subprocess.run([*compiler, *FLAGS, "-dynamiclib" if darwin else "-shared",
                            str(source), "-o", str(output)], check=True)
            os.replace(output, path)
    lib = C.CDLL(str(path))
    i32, mask = C.c_int32, C.POINTER(C.c_uint8)
    arr = C.POINTER(i32)
    lib.fb_grant.argtypes = [i32, arr, arr, mask, i32, i32]
    lib.fb_token.argtypes = [i32, arr, mask]
    lib.fb_copy.argtypes = [i32] * 5
    lib.fb_limit.argtypes = [i32, i32]
    lib.fb_safe_end.argtypes = [i32, i32, C.c_uint32, C.POINTER(C.c_uint32), C.c_uint32,
                                C.POINTER(Interval), i32, arr, arr]
    lib.fb_authorize.argtypes = [i32, i32, *lib.fb_safe_end.argtypes]
    lib.fb_speed_step.argtypes = [C.c_double] * 5
    lib.fb_speed_step.restype = C.c_double
    lib.fb_reachable.argtypes = [i32, C.c_double, i32, *([C.c_double]*6), arr, arr]
    lib.fb_reachable.restype = i32
    lib.fb_progress_value.argtypes = [i32, i32, C.c_int64, i32, i32, i32, C.c_double, C.c_int64]
    lib.fb_progress_value.restype = i32
    for fn in (lib.fb_grant, lib.fb_token, lib.fb_copy, lib.fb_limit, lib.fb_safe_end, lib.fb_authorize):
        fn.restype = i32
    return lib


def _integer(x):
    if not isinstance(x, int) or not -(1 << 31) <= x < (1 << 31):
        raise ValueError("expected a signed 32-bit integer")
    return x


def _values(rows, eligible):
    if len(rows) > 64 or len(rows) != len(eligible) or any(x not in (0, 1) for x in eligible):
        raise ValueError("expected matching inputs for at most 64 actors and a binary mask")
    for x in rows:
        _integer(x)


class Kernel:
    def __init__(self, backend="native"):
        if backend not in ("python", "native"):
            raise ValueError("backend must be python or native")
        self.lib = _library() if backend == "native" else None

    def grant(self, last_attempt, reward, eligible, tick, critical):
        _values(last_attempt, eligible)
        _values(reward, eligible)
        _integer(tick)
        if tick < 0 or critical not in (0, 1) or any(t > tick for t in last_attempt) or any(x < 0 for x in reward):
            raise ValueError("invalid grant input")
        n = len(eligible)
        if self.lib:
            arr = C.c_int32 * n
            return self.lib.fb_grant(n, arr(*last_attempt), arr(*reward),
                                     (C.c_uint8 * n)(*eligible), tick, critical)
        candidates = [i for i in range(n) if eligible[i]]
        if not candidates:
            return -1
        oldest = min(candidates, key=lambda i: (last_attempt[i], i))
        if critical and tick - last_attempt[oldest] < 8:
            return min(candidates, key=lambda i: (-reward[i], last_attempt[i], i))
        return oldest

    def token(self, request_ticks, eligible):
        _values(request_ticks, eligible)
        n = len(eligible)
        if self.lib:
            return self.lib.fb_token(n, (C.c_int32 * n)(*request_ticks), (C.c_uint8 * n)(*eligible))
        return min((i for i in range(n) if eligible[i]), key=lambda i: (request_ticks[i], i), default=-1)

    def copy(self, primary_value, retry_value, success_permille, conditional_rescue_permille, mode):
        for x in (primary_value, retry_value, success_permille, conditional_rescue_permille):
            _integer(x)
        if min(primary_value, retry_value) < 0 or not 0 <= success_permille <= 1000 or not 0 <= conditional_rescue_permille <= 1000:
            raise ValueError("invalid progress value or probability")
        code = ("off", "selective", "blind").index(mode)
        if self.lib:
            return bool(self.lib.fb_copy(primary_value, retry_value, success_permille,
                                         conditional_rescue_permille, code))
        return mode == "blind" or (mode == "selective" and
                                  retry_value * conditional_rescue_permille > primary_value * success_permille)

    def limit(self, free_mm, ask_mm):
        _integer(free_mm)
        _integer(ask_mm)
        if self.lib:
            return self.lib.fb_limit(free_mm, ask_mm)
        return min(max(ask_mm, 0), max(free_mm, 0))

    def prepare_conflicts(self, conflicts):
        rows = tuple(tuple(row) for row in conflicts)
        if not 1 <= len(rows) <= 65535:
            raise ValueError("expected one to 65535 path cells")
        offsets = [0]
        for row in rows:
            for peer, first, last in row:
                if not (0 <= peer <= 64 and 0 <= first <= last <= 65535):
                    raise ValueError("invalid conflict interval")
            offsets.append(offsets[-1] + len(row))
        if not self.lib:
            return rows
        if offsets[-1] >= 1 << 32:
            raise ValueError("too many conflict intervals")
        data = (Interval * offsets[-1])(*(Interval(*r) for row in rows for r in row))
        return (C.c_uint32 * len(offsets))(*offsets), data

    def speed_step(self, v, distance, v_set, accel, dt):
        if self.lib:
            w = self.lib.fb_speed_step(v, distance, v_set, accel, dt)
            if w < 0:
                raise ValueError("invalid local speed state")
            return w
        if not all(map(math.isfinite, (v, distance, v_set, accel, dt))) or min(v,v_set) < 0 or min(accel,dt) <= 0:
            raise ValueError("invalid local speed state")
        q = max(0., (distance - .5*v*dt) / (accel*dt*dt))
        n = math.floor((math.sqrt(1+8*q)-1)/2)
        w_limit = accel*dt*(q+.5*n*(n+1))/(n+1)
        return min(v+accel*dt, max(v-accel*dt, min(v_set, w_limit)))

    def reachable(self, progress, velocity, authorized, age_lo, age_hi, hold_left, accel, speed, dt):
        _integer(progress)
        _integer(authorized)
        if (not all(map(math.isfinite,(velocity,age_lo,age_hi,hold_left,accel,speed,dt))) or
                min(progress,velocity,authorized,age_lo,hold_left)<0 or age_hi<age_lo or min(accel,speed,dt)<=0):
            raise ValueError("invalid age or reachability bounds")
        if self.lib:
            low, high = C.c_int32(), C.c_int32()
            status = self.lib.fb_reachable(progress, velocity, authorized, age_lo, age_hi, hold_left,
                                          accel, speed, dt, C.byref(low), C.byref(high))
            if status:
                raise ValueError("invalid age or reachability bounds")
            return low.value, high.value
        slow = max(0.,velocity-.002)
        b = min(age_lo,slow/accel)
        low = max(0,progress+math.floor(1000*(slow*b-.5*accel*b*b))-1)
        t = age_hi+hold_left
        v = min(speed,velocity+.002)
        ramp = min(t,max(0.,(speed-v)/accel))
        forward = v*ramp+.5*accel*ramp*ramp+speed*(t-ramp)
        top = min(speed,v+accel*t)
        high = math.ceil(progress+2+1000*(forward+top*top/(2*accel)+accel*dt*dt/8))
        low = min(low,authorized)
        return low,max(low,min(high,authorized))

    def progress_value(self, lag_ticks, lead_ticks, remaining_ns, goal_gap_mm, owns_exit, done, speed, dt_ns):
        for x in (lag_ticks,lead_ticks,goal_gap_mm):
            _integer(x)
        if (min(lag_ticks,lead_ticks,goal_gap_mm,remaining_ns)<0 or not 0<dt_ns<=10**9 or
                remaining_ns >= 1<<63 or owns_exit not in (0,1) or done not in (0,1) or
                not math.isfinite(speed) or speed<=0):
            raise ValueError("invalid progress value inputs")
        if self.lib:
            value = self.lib.fb_progress_value(lag_ticks,lead_ticks,remaining_ns,goal_gap_mm,
                                               owns_exit,done,speed,dt_ns)
            if value < 0:
                raise ValueError("invalid progress value inputs")
            return value
        dt = dt_ns/1e9
        shortage = max(0,(6+lead_ticks)*dt_ns-remaining_ns)/1e9
        value = round(1000*speed*(lag_ticks*dt+.75*shortage))+5
        if owns_exit:
            value += round(1000*min(shortage,.4)*speed)
        return min(value,max(8,goal_gap_mm))+int(not done)

    def safe_end(self, start_cell, target_cell, lower_cells, upper_cells, conflicts):
        for x in (*lower_cells, *upper_cells, start_cell, target_cell):
            _integer(x)
        n = len(lower_cells)
        if not 1 <= n <= 65 or len(upper_cells) != n:
            raise ValueError("invalid occupied cell interval vectors")
        if self.lib:
            offsets, data = conflicts
            arr = C.c_int32 * n
            result = self.lib.fb_safe_end(start_cell, target_cell, len(offsets)-1, offsets,
                                          len(data), data, n, arr(*lower_cells), arr(*upper_cells))
            if result < 0:
                raise ValueError("invalid path cells or conflict table")
            return result
        if not 0 <= start_cell <= target_cell < len(conflicts):
            raise ValueError("invalid path cells")
        for cell in range(start_cell, target_cell + 1):
            if any(max(first, lower_cells[peer]) <= min(last, upper_cells[peer])
                   for peer, first, last in conflicts[cell]):
                return cell
        return target_cell + 1

    def authorize(self, start_mm, target_mm, ask_mm, cell_mm, lower_cells, upper_cells, conflicts):
        """Permit a closed integer endpoint up to the first obstructed path cell."""
        for x in (start_mm, target_mm, ask_mm, cell_mm, *lower_cells, *upper_cells):
            _integer(x)
        n = len(lower_cells)
        if cell_mm < 1 or start_mm < 0 or target_mm < start_mm or not 1 <= n <= 65 or len(upper_cells) != n:
            raise ValueError("invalid requested path")
        if self.lib:
            offsets, data = conflicts
            arr = C.c_int32 * n
            result = self.lib.fb_authorize(start_mm, target_mm, ask_mm, cell_mm, len(offsets)-1, offsets,
                                           len(data), data, n, arr(*lower_cells), arr(*upper_cells))
            if result < 0:
                raise ValueError("invalid path cells or conflict table")
            return result
        first = self.safe_end(start_mm//cell_mm,target_mm//cell_mm,lower_cells,upper_cells,conflicts)
        return start_mm + self.limit(min(target_mm,first*cell_mm-1)-start_mm,ask_mm-start_mm)
