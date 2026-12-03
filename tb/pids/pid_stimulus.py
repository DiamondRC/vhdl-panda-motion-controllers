"""
Randomised PID stimulus shared by the oracle and rewrite tests: parameters
(realistic, full 32-bit and extreme values of both signs, or quiet ones that
keep the output inside its limits) and trajectories (holds, steps, ramps,
sines, full-range noise).

Author: richard.cunningham@diamond.ac.uk
"""

from __future__ import annotations

import math
import random

import pid_model as model

PORT_TOP = (1 << 31) - 1
PORT_BOTTOM = -(1 << 31)
FORMATS = model.Formats()
UNIT_GAIN = 1 << FORMATS.kp_frac
UNIT_K_TOT = 1 << FORMATS.k_tot_frac
TICK_HZ = 200_000 # 200 kHz
DT = round(2**FORMATS.dt_frac / TICK_HZ)
DT_INV = TICK_HZ << FORMATS.dt_inv_frac
DAC_MAX = (1 << 15) - 1
# Encoder counts per nm (counts are 256 pm).
COUNTS_PER_NM = 1 / 0.256


def word(rng: random.Random, typical: int) -> int:
    """
    A 32-bit parameter: mostly near 'typical', sometimes anything.
    """

    kind = rng.random()
    if kind < 0.45:
        return round(typical * rng.uniform(-2, 2))
    if kind < 0.6:
        return rng.randint(-1024, 1024)
    if kind < 0.7:
        return 0
    if kind < 0.85:
        return rng.randint(PORT_BOTTOM, PORT_TOP)

    return rng.choice((PORT_TOP, PORT_BOTTOM, -1, 1))


def random_params(rng: random.Random) -> model.Params:
    p = model.Params(
        k_tot=word(rng, UNIT_K_TOT),
        kp=word(rng, UNIT_GAIN >> 4),
        kv=word(rng, UNIT_GAIN >> 10),
        ki=word(rng, UNIT_GAIN),
        kd=word(rng, UNIT_GAIN >> 12),
        kvff=word(rng, UNIT_GAIN >> 10),
        kaff=word(rng, 1 << (FORMATS.kaff_frac - 8)),
        kpff0=word(rng, 1 << 4),
        kpff1=word(rng, UNIT_GAIN >> 8),
        dir_toggle=rng.choice((0, 1, 0xFFFE, -1)),
        do_vel_diff=rng.choice((0, 1)),
        dt=word(rng, DT),
        dt_inv=word(rng, DT_INV),
        max_integral=word(rng, DAC_MAX),
        max_output=word(rng, DAC_MAX),
    )
    # Realistic segments keep the limits positive and the timing right.
    if rng.random() < 0.5:
        p.dt, p.dt_inv = DT, DT_INV
        p.max_output = rng.choice((DAC_MAX, rng.randint(1, DAC_MAX)))
        p.max_integral = rng.randint(0, DAC_MAX)
        p.k_tot = UNIT_K_TOT

    return p


def quiet_params(rng: random.Random) -> model.Params:
    """
    Realistic gains and limits: the output stays inside its limits.
    """

    return model.Params(
        k_tot=UNIT_K_TOT,
        kp=rng.randint(1, UNIT_GAIN >> 8),
        ki=rng.randint(0, UNIT_GAIN >> 4),
        dir_toggle=rng.choice((0, 1)),
        do_vel_diff=rng.choice((0, 1)),
        dt=DT,
        dt_inv=DT_INV,
        max_integral=DAC_MAX,
        max_output=DAC_MAX,
    )


def trajectory(rng: random.Random, n: int) -> list[tuple[int, int]]:
    """
    'n' ticks of (position counts, setpoint nm).
    """

    kind = rng.choice(("hold", "step", "ramp", "sine", "noise", "extreme"))
    base = rng.randint(-(10**6), 10**6)
    error = rng.choice((0, rng.randint(-50, 50), rng.randint(-(10**4), 10**4)))
    rate = rng.randint(-200, 200)
    amp = rng.randint(1, 10**5)
    period = rng.randint(8, 200)
    out = []

    for k in range(n):
        if kind == "hold":
            sp = base
        elif kind == "step":
            sp = base + (amp if k >= n // 2 else 0)
        elif kind == "ramp":
            sp = base + rate * k
        elif kind == "sine":
            sp = base + round(amp * math.sin(2 * math.pi * k / period))
        elif kind == "noise":
            sp = rng.randint(PORT_BOTTOM, PORT_TOP)
        else:
            sp = rng.choice((PORT_TOP, PORT_BOTTOM, 0))
        if kind in ("noise", "extreme"):
            pos = rng.randint(PORT_BOTTOM, PORT_TOP)
        else:
            nm = sp - error + rng.randint(-3, 3)
            pos = max(PORT_BOTTOM, min(PORT_TOP, round(nm * COUNTS_PER_NM)))
        out.append((pos, max(PORT_BOTTOM, min(PORT_TOP, sp))))

    return out
