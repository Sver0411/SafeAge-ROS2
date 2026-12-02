"""Common random numbers. Grants select from latent, never-observed counterfactual outcomes."""
import cmath
from functools import lru_cache
import math
import random
from .navigation import CLOCK_BIAS, DRIFT

# Common and local GE chains use (P_good_to_bad, P_bad_to_good). Each slot
# also has an independent competing background transmission (a collision).
REGIMES = {
    "light": {"common": (.008,.65), "local": (.02,.52), "fade_pass": .33,
              "link_pass": (.993,.70), "contention": .025},
    "bursty": {"common": (.045,.23), "local": (.043,.29), "fade_pass": .17,
               "link_pass": (.98,.32), "contention": .095},
    "outage": {"common": (.11,.105), "local": (.08,.19), "fade_pass": .065,
               "link_pass": (.96,.19), "contention": .215},
    "shifted-multipath": {"common": (.045,.23), "local": (.043,.29), "fade_pass": .17,
               "link_pass": (.98,.32), "contention": .095, "taps": (.8,.2),
               "complex_ar": .94, "shared_power": .65, "delay_phase_rad": 1.94,
               "power_thresholds": (.055,.65), "shift_s": 12.},
}


def multipath(seed, config, length, agents, dt):
    """Narrow-band frequency response of two complex Rayleigh-fading taps.

    Each tap mixes a shared circular Gaussian AR(1) process with a separate
    independent AR(1) process for each transmitter. The taps interfere
    coherently at the modeled frequency. Unit mean pre-threshold power.
    """
    rng = random.Random(983711 + seed * 4877)
    ar = config["complex_ar"]
    innovation = math.sqrt(1-ar*ar)
    shared = math.sqrt(config["shared_power"])
    local = math.sqrt(1-config["shared_power"])
    gains = (math.sqrt(config["taps"][0]),
             math.sqrt(config["taps"][1])*cmath.exp(-1j*config["delay_phase_rad"]))
    def normal():
        return complex(rng.gauss(0.,1.),rng.gauss(0.,1.))/math.sqrt(2.)
    common = [normal(),normal()]
    individual = [[normal(),normal()] for _ in range(agents)]
    for tick in range(length):
        common = [ar*x+innovation*normal() for x in common]
        clear = []
        threshold = config["power_thresholds"][int(tick*dt >= config["shift_s"])]
        for taps in individual:
            for j in range(2):
                taps[j] = ar*taps[j]+innovation*normal()
            response = sum(g*(shared*c+local*x) for g,c,x in zip(gains,common,taps))
            clear.append(abs(response)**2 >= threshold)
        yield clear


@lru_cache(maxsize=4)
def tape(seed, regime, length, n, dt):
    # Paired by time/link across methods. The same uniforms even couple the
    # severity levels. Initial Markov states have the stationary distribution.
    cfg = REGIMES[regime]
    rng = random.Random(217645 + seed * 11077)
    off = [rng.uniform(-CLOCK_BIAS,CLOCK_BIAS) for _ in range(n)]
    drift = [rng.uniform(-DRIFT,DRIFT) for _ in range(n)]
    def initial(params):
        return rng.random() < params[0]/sum(params)
    def step(old, params):
        z = rng.random()
        return z>=params[1] if old else z<params[0]
    common = initial(cfg["common"])
    local = [initial(cfg["local"]) for _ in range(n)]
    rows = []
    extra = multipath(seed,cfg,length,n,dt) if "taps" in cfg else None
    for _ in range(length):
        common = step(common, cfg["common"])
        local = [step(s,cfg["local"]) for s in local]
        fade = rng.random() < (cfg["fade_pass"] if common else 1.)
        free = rng.random() >= cfg["contention"]
        link = [rng.random() < cfg["link_pass"][int(s)] for s in local]
        if extra is not None:
            link = [a and b for a,b in zip(link,next(extra))]
        rows.append([fade and free and ok for ok in link])
    return rows,off,drift
