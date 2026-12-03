"""
The rewrite's PID model, with the deltabot feedforward in its socket,
against the CK3M C reference in double precision.

The C works per servo cycle; the block in physical units with dt and dt_inv.
Its gains map as kv = Kvfb dt, kvff = Kvff dt, kaff = Kaff dt and
ki = Ki / dt, and the block's squared position feedforward carries an extra
2^DES_FRAC.

The C's gate reads its last output, which this port keeps
(the C reads an uninitialised local),
without SwZvInt it integrates whenever that output is under MaxDac.

Author: richard.cunningham@diamond.ac.uk
"""

from __future__ import annotations

import random
import sys
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pid_model as model  # noqa: E402
from pid_stimulus import COUNTS_PER_NM  # noqa: E402

TICK_HZ = 200_000
SEGMENTS = 60
SEGMENT_TICKS = 400
# Counts the block may differ from the C by: its final rounding and its
# quantised gains and positions.
TOLERANCE = 1.0
MAX_DAC = (1 << 15) - 1
# Outputs further than this inside the limits count as unsaturated.
SATURATION_MARGIN = 0.9


@dataclass
class CGains:
    """
    PIDpositionalFF's gains, per servo cycle, output in DAC counts.
    """

    kp: float
    kvfb: float
    ki: float
    kvff: float
    kaff: float
    kpff1: float
    kpff0: float
    max_int: float
    max_dac: float


class CPid:
    """
    A double-precision port of PIDpositionalFF for one motor.
    """

    def __init__(self, gains: CGains) -> None:
        self.gains = gains
        self.integrator = 0.0
        self.prev_des_vel = 0.0
        self.ctrl_out = 0.0

    def tick(
        self, pos_error: float, act_vel: float, des_vel: float, des_pos: float
    ) -> float:
        g = self.gains
        if self.ctrl_out < g.max_dac:
            self.integrator += g.ki * pos_error
            self.integrator = max(-g.max_int, min(g.max_int, self.integrator))
        ff = (
            g.kvff * des_vel
            + g.kaff * (des_vel - self.prev_des_vel)
            + g.kpff1 * des_pos
            + g.kpff0 * abs(des_pos) * des_pos
        )
        out = g.kp * pos_error - g.kvfb * act_vel + self.integrator + ff
        self.ctrl_out = max(-g.max_dac, min(g.max_dac, out))
        self.prev_des_vel = des_vel

        return self.ctrl_out


def dt_param(f: model.Formats) -> int:
    return round(2**f.dt_frac / TICK_HZ)


def block_params(g: CGains, f: model.Formats) -> model.Params:
    """
    The block's integer parameters for the C's gains:
    the velocity terms through dt_inv (exact),
    the integral through dt (on its grid).
    """

    dt = dt_param(f)

    def q(value: float, frac: int) -> int:
        return round(value * 2**frac)

    return model.Params(
        kp=q(g.kp, f.kp_frac),
        kv=q(g.kvfb / TICK_HZ, f.kv_frac),
        ki=q(g.ki * 2**f.dt_frac / dt, f.ki_frac),
        kvff=q(g.kvff / TICK_HZ, f.kvff_frac),
        kaff=q(g.kaff / TICK_HZ, f.kaff_frac),
        kpff1=q(g.kpff1, f.kpff1_frac),
        kpff0=q(g.kpff0 / 2**f.des_frac, f.kpff0_frac),
        dt=dt,
        dt_inv=TICK_HZ << f.dt_inv_frac,
        max_integral=round(g.max_int),
        max_output=round(g.max_dac),
    )


def represented(g: CGains, p: model.Params, f: model.Formats) -> CGains:
    """
    The C's gains the block's parameters actually represent.
    """

    dt_real = dt_param(f) / 2**f.dt_frac

    return CGains(
        kp=p.kp / 2**f.kp_frac,
        kvfb=p.kv / 2**f.kv_frac * TICK_HZ,
        ki=p.ki / 2**f.ki_frac * dt_real,
        kvff=p.kvff / 2**f.kvff_frac * TICK_HZ,
        kaff=p.kaff / 2**f.kaff_frac * TICK_HZ,
        kpff1=p.kpff1 / 2**f.kpff1_frac,
        kpff0=p.kpff0 / 2**f.kpff0_frac * 2**f.des_frac,
        max_int=g.max_int,
        max_dac=g.max_dac,
    )


def random_gains(rng: random.Random) -> CGains:
    return CGains(
        kp=rng.uniform(0.01, 0.5),
        kvfb=rng.uniform(0.0, 2.0),
        ki=rng.uniform(0.0, 1e-3),
        kvff=rng.uniform(0.0, 1.0),
        kaff=rng.uniform(0.0, 5.0),
        kpff1=rng.uniform(-1e-4, 1e-4),
        kpff0=rng.uniform(-1e-11, 1e-11),
        max_int=rng.uniform(1000, 20000),
        max_dac=MAX_DAC,
    )


def trajectory(rng: random.Random, n: int) -> list[tuple[int, int]]:
    """
    Smooth moves and holds: (position counts, setpoint nm) per tick.
    """

    base = rng.randint(-(10**6), 10**6)
    rate = rng.uniform(-200, 200)
    error = rng.uniform(-500, 500)
    out = []

    for k in range(n):
        sp = round(base + rate * k)
        out.append(
            (round((sp - error + rng.uniform(-3, 3)) * COUNTS_PER_NM), sp)
        )

    return out


def test_model_matches_the_c():
    rng = random.Random(1)
    f = model.Formats()
    scale = f.pos_mult / 2**f.pos_frac
    compared = 0

    for _ in range(SEGMENTS):
        drawn = random_gains(rng)
        params = block_params(drawn, f)
        gains = represented(drawn, params, f)
        block = model.Pid(formats=f, fixes=model.Fixes.rewrite())
        ff = model.DeltabotFF(formats=f)
        c = CPid(gains)
        path = trajectory(rng, SEGMENT_TICKS)
        prev_pos, prev_set = path[0][0] * scale, path[0][1]

        for counts, sp in path:
            pos = counts * scale
            want = c.tick(sp - pos, pos - prev_pos, sp - prev_set, sp)
            got = block.tick(
                counts, sp, params, ff=ff.tick(sp, params.dt_inv, params)
            )
            prev_pos, prev_set = pos, sp
            if abs(want) > SATURATION_MARGIN * MAX_DAC:
                break
            assert abs(got - want) <= TOLERANCE, (got, want, gains)
            compared += 1

    assert compared > SEGMENTS * SEGMENT_TICKS // 2, compared


def test_takeover_continues_from_held():
    rng = random.Random(2)
    f = model.Formats()

    for _ in range(SEGMENTS):
        gains = random_gains(rng)
        # Room for the preload to reach any held output.
        gains.max_int = MAX_DAC
        params = block_params(gains, f)
        block = model.Pid(formats=f, fixes=model.Fixes.rewrite())
        held = rng.randint(-MAX_DAC // 2, MAX_DAC // 2)
        counts, sp = trajectory(rng, 1)[0]

        for _ in range(5):
            assert block.tick(counts, sp, params, False, held) == held
        out = block.tick(counts, sp, params)
        # The first enabled tick adds one integral step to the held sum.
        step = abs(gains.ki * (sp - counts / COUNTS_PER_NM))
        assert abs(out - held) <= step + TOLERANCE, (out, held, step)
