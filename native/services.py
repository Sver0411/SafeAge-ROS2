"""Python access to the bounded-state native delayed calibrator and grant policy."""
import ctypes as C

from .safeage import Config, Kernel, Obstacle, State, _array, _doubles


class CalibratorState(C.Structure):
    _fields_ = [
        (name, C.c_uint64) for name in ("issue_tick", "last_tick", "resolved", "misses")
    ] + [(name, C.c_double) for name in ("target", "level", "step")] + [
        ("ring", C.c_uint8 * 128), ("histogram", C.c_uint8 * 256)
    ] + [(name, C.c_uint8) for name in ("used", "next", "upper", "overflow", "initial", "pending")]


class Services:
    def __init__(self, kernel=None):
        self.kernel = kernel or Kernel()
        self.lib = self.kernel.lib
        ptr = C.POINTER
        self.lib.sa_calibration_init.argtypes = [
            ptr(CalibratorState), C.c_double, C.c_double, C.c_uint32, C.c_uint32]
        self.lib.sa_calibration_step.argtypes = [ptr(CalibratorState), C.c_uint64, C.c_int]
        self.lib.sa_priority.argtypes = [
            C.c_size_t, ptr(State), ptr(C.c_double), ptr(C.c_double), ptr(C.c_double),
            ptr(Obstacle), C.c_size_t, ptr(Config), C.c_double, C.c_double,
            C.c_size_t, ptr(C.c_uint32)]

    def calibrator(self, target, step, max_delay, initial_upper):
        state = CalibratorState()
        if not 1 <= max_delay <= 254 or not 1 <= initial_upper <= max_delay + 1:
            raise ValueError("native calibration needs a horizon in [1, 254] and a bounded initial forecast")
        if self.lib.sa_calibration_init(C.byref(state), target, step, max_delay, initial_upper):
            raise ValueError("invalid calibration target or adaptation step")
        return state

    def advance(self, state, tick, delivered):
        if not isinstance(tick, int) or not 0 <= tick < 2**64 or delivered not in (False, True):
            raise ValueError("invalid feedback")
        upper = self.lib.sa_calibration_step(C.byref(state), tick, delivered)
        if upper < 0:
            raise ValueError("feedback ticks must strictly increase from bootstrap")
        return upper

    def priority(self, samples, ages, errors, probability, obstacles, config,
                 *, lookahead=.5, regularizer=.25, budget=1):
        n = len(samples)
        if not 1 <= n <= 64 or not all(len(x) == n for x in (ages, errors, probability)) or budget < 0:
            raise ValueError("invalid scheduler dimensions")
        selected = (C.c_uint32 * n)()
        count = self.lib.sa_priority(n, _array(State, samples), _doubles(ages), _doubles(errors),
                                     _doubles(probability), _array(Obstacle, obstacles), len(obstacles),
                                     C.byref(Config(*config)), lookahead, regularizer, budget, selected)
        if count < 0:
            raise ValueError("invalid geometry or channel inputs")
        return list(selected[:count])
