"""
cocotb test of pid_core (src/pids/pid) against the PID model with every
deliberate change on (pid_model.Fixes.rewrite), over random configurations:
axes, rounding mode, integral gate and, for some seeds, the formats.

Each axis runs its own segments of random parameters and trajectories
(pid_stimulus.py), random feedforward terms in ff_i and sometimes a held
output.

The timing comes from the parameters or is measured,
the tick gap often repeating so the measured timing's cache hits.
Between ticks init_i is sometimes pulsed and during some ticks a second
tick_i must be dropped with an overrun_o pulse.

Author: richard.cunningham@diamond.ac.uk
"""

from __future__ import annotations

import json
import os
import random
import sys
from pathlib import Path

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge
from cocotb.utils import get_sim_time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import cocotb_common as common  # noqa: E402
import pid_model as model  # noqa: E402
from pid_stimulus import quiet_params, random_params, trajectory  # noqa: E402

CLK_NS = common.CLK_NS
CLK_HZ = common.BOARD.clk_hz
SEEDS = (1, 2, 3, 4, 5, 6)
# Seeds whose formats are random
RANDOM_FORMATS = (4, 5, 6)
FORMATS_SALT = 31
# Ticks times axes per run, so every configuration covers as much.
AXIS_TICKS = 2400
SEGMENT_TICKS = (10, 60)
QUIET_EVERY = 4
INIT_CHANCE = 0.01
OVERRUN_CHANCE = 0.02
# Cycles into a tick at which the overrun check ticks again.
OVERRUN_AT = 5
TIMEOUT_CYCLES = 10_000
PORT_W = model.PORT_W
TOP = (1 << (PORT_W - 1)) - 1
DAC_MAX = (1 << 15) - 1
# The board's DSP operand widths (mac_lane chunks by them).
DSP_A_W = common.BOARD.dsp_coeff_w
DSP_B_W = common.BOARD.dsp_data_w
# pid_types: per axis, products, the groups waiting for them and steps
# per tick, the start and the valid edge.
PRODUCTS, GROUPS, STEPS, TICK_STEPS = 8, 3, 9, 3
# The width of the feedforward term the test drives, and the whole units
# its typical terms span.
FF_W = 48
FF_UNITS = 12
# Chance a segment holds its axis, a tick measures its timing, a tick's gap
# repeats the last (so its measured timing is cached) and a term is large.
HELD_CHANCE = 0.25
MEASURED_CHANCE = 0.5
REPEAT_GAP_CHANCE = 0.5
LARGE_FF_CHANCE = 0.1
# Idle cycles between ticks, so the measured period varies.
TICK_GAP = (0, 120)
# The core's formats: the model's, less those the core does not take.
NOT_CORE = ("k_tot_frac", "kvff_frac", "kaff_frac", "kpff0_frac", "kpff1_frac")
ARRAY_PARAMS = ("kp", "kv", "ki", "kd", "max_integral", "max_output")
BIT_PARAMS = ("dir_toggle", "do_vel_diff")
PORT_ARRAYS = ("pos", "set", "held", *ARRAY_PARAMS)
REQUIRED = (
    "gate open",
    "gate closed",
    "integral clamp high",
    "integral clamp low",
    "output clamp high",
    "output clamp low",
    "output toggled",
    "output toggle clamped",
    "error limited",
    "primed tick",
    "velocity derivative",
    "negative rounding",
    "held",
)


def chunks(w: int, p: int) -> int:
    """
    num_utils.num_chunks: signed chunks of a 'w'-bit operand.
    """

    return 1 if w <= p else 1 + (w - 2) // (p - 1)


def timing_divide(f: model.Formats) -> int:
    """
    pid_timing's longer division, in cycles.
    """

    dt_num = PORT_W + f.dt_frac + 2
    dti_num = max(CLK_HZ.bit_length() + f.dt_inv_frac + 1, PORT_W) + 1

    return max(dt_num, dti_num)


def tick_cycles(axes: int, miss: bool, f: model.Formats) -> int:
    """
    pid_formats.pid_tick_cycles for pid_core at these formats.
    """

    w = model.Widths.of(f)
    a_w = max(w.vel, 2 * PORT_W)
    b_w = max(model.bits_for(f.pos_mult), PORT_W, w.ri)
    cells = chunks(a_w, DSP_A_W) * chunks(b_w, DSP_B_W)
    capture = 2 + (cells - 1).bit_length() + 2
    n = TICK_STEPS + axes * (PRODUCTS + GROUPS * capture + STEPS)

    return n + (timing_divide(f) + 2 if miss else 0)


def valid(f: model.Formats) -> bool:
    """
    The formats pid_core accepts (its asserts).
    """

    w = model.Widths.of(f)
    shifts = (w.pm_shift, w.p_shift, w.v_shift, w.i_shift, w.d_shift)

    return min(shifts) >= 0 and PORT_W + f.des_frac <= w.ri and w.max_i <= w.i


def random_formats(rng: random.Random) -> model.Formats:
    while True:
        des_frac = rng.randint(4, 14)
        pos_frac = des_frac + rng.randint(0, 8)
        f = model.Formats(
            dt_frac=rng.randint(16, 30),
            dt_inv_frac=rng.randint(4, 16),
            kp_frac=rng.randint(12, 28),
            kv_frac=rng.randint(12, 28),
            ki_frac=rng.randint(12, 28),
            kd_frac=rng.randint(12, 28),
            kvff_frac=rng.randint(12, 28),
            kaff_frac=rng.randint(12, 28),
            kpff0_frac=rng.randint(12, 28),
            kpff1_frac=rng.randint(12, 28),
            pos_mult=rng.randint(1 << (pos_frac - 1), (1 << pos_frac) - 1),
            pos_frac=pos_frac,
            des_frac=des_frac,
            integral_headroom=rng.randint(2, 10),
        )
        if valid(f):
            return f


def error_can_saturate(f: model.Formats) -> bool:
    """
    Whether setpoint less position can exceed the position width.
    """

    w = model.Widths.of(f)
    top_set = 1 << (PORT_W - 1 + f.des_frac)
    top_pos = ((1 << (PORT_W - 1)) * f.pos_mult) >> w.pm_shift

    return top_set + top_pos > 1 << (w.ri - 1)


def random_config(seed: int) -> dict:
    rng = random.Random(seed)
    if seed in RANDOM_FORMATS:
        formats = random_formats(random.Random(seed * FORMATS_SALT))
    else:
        formats = model.Formats()

    return {
        "seed": seed,
        "axes": rng.randint(1, 4),
        "rounding": rng.choice(model.ROUNDINGS),
        "gate": rng.choice(model.GATES),
        "formats": vars(formats),
    }


def wrapper(cfg: dict) -> str:
    n = cfg["axes"]
    formats = model.Formats(**cfg["formats"])
    generics = {k: v for k, v in cfg["formats"].items() if k not in NOT_CORE}
    generics["sum_frac"] = model.Widths.of(formats).max_frac
    generics["ff_w"] = FF_W
    arrays = "\n".join(
        f"    signal {p} : pid_words(0 to {n - 1});" for p in PORT_ARRAYS
    )
    unpack = "\n".join(
        f"        {p}(k) <= signed({p}_i((k + 1) * {PORT_W} - 1 downto "
        f"k * {PORT_W}));"
        for p in PORT_ARRAYS
    )
    ports = ", ".join(f"{p}_i" for p in PORT_ARRAYS)
    maps = ",\n".join(f"            {p}_i => {p}" for p in PORT_ARRAYS)
    generic_map = ",\n".join(
        f"            {k.upper()} => {v}" for k, v in generics.items()
    )

    return f"""
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.fp_utils.all;
use work.matrix_consts.all;
use work.pid_types.all;

entity pid_core_rtw is
    port (
        clk_i, init_i, tick_i, dt_source_i : in std_logic;
        {ports} : in std_logic_vector({n * PORT_W - 1} downto 0);
        dir_toggle_i, do_vel_diff_i, enable_i, ff_valid_i :
            in std_logic_vector({n - 1} downto 0);
        ff_i : in std_logic_vector({n * FF_W - 1} downto 0);
        dt_i, dt_inv_i : in std_logic_vector({PORT_W - 1} downto 0);
        out_o : out std_logic_vector({n * PORT_W - 1} downto 0);
        valid_o, busy_o, overrun_o : out std_logic
    );
end entity;

architecture rtl of pid_core_rtw is
{arrays}
    signal outs : pid_words(0 to {n - 1});
    signal ffs : acc_array(0 to {n - 1})({FF_W - 1} downto 0);
    signal toggles, vel_diffs, enables, ff_valids :
        std_logic_vector(0 to {n - 1});
begin
    gen_axes : for k in 0 to {n - 1} generate
{unpack}
        ffs(k) <= signed(ff_i((k + 1) * {FF_W} - 1 downto k * {FF_W}));
        toggles(k) <= dir_toggle_i(k);
        vel_diffs(k) <= do_vel_diff_i(k);
        enables(k) <= enable_i(k);
        ff_valids(k) <= ff_valid_i(k);
        out_o((k + 1) * {PORT_W} - 1 downto k * {PORT_W}) <=
            std_logic_vector(outs(k));
    end generate;

    uut : entity work.pid_core
        generic map (
            N_AXES => {n},
{generic_map},
            ROUNDING => {cfg["rounding"]},
            GATE => GATE_{cfg["gate"].upper()},
            CLK_HZ => {CLK_HZ}
        )
        port map (
            clk_i => clk_i,
            init_i => init_i,
            tick_i => tick_i,
{maps},
            enable_i => enables,
            dir_toggle_i => toggles,
            do_vel_diff_i => vel_diffs,
            dt_source_i => dt_source_i,
            dt_i => signed(dt_i),
            dt_inv_i => signed(dt_inv_i),
            ff_i => ffs,
            ff_valid_i => ff_valids,
            step_o => open,
            set_o => open,
            dt_inv_o => open,
            out_o => outs,
            valid_o => valid_o,
            busy_o => busy_o,
            overrun_o => overrun_o
        );
end architecture;
"""


def drive(
    dut,
    params: list[model.Params],
    inputs: list[tuple],
    holds: list[int | None],
    ffs: list[int],
) -> None:
    """
    One tick's inputs: 'holds' gives each held axis' output (None runs).
    """

    dut.enable_i.value = common.flatten([h is None for h in holds], 1)
    dut.held_i.value = common.flatten([h or 0 for h in holds], PORT_W)
    dut.ff_i.value = common.flatten(ffs, FF_W)

    for name in ARRAY_PARAMS:
        values = [getattr(p, name) for p in params]
        getattr(dut, f"{name}_i").value = common.flatten(values, PORT_W)

    for name in BIT_PARAMS:
        bits = [getattr(p, name) & 1 for p in params]
        getattr(dut, f"{name}_i").value = common.flatten(bits, 1)

    # One tick for every axis: the first axis' timing.
    dut.dt_i.value = params[0].dt & 0xFFFFFFFF
    dut.dt_inv_i.value = params[0].dt_inv & 0xFFFFFFFF
    dut.pos_i.value = common.flatten([x[0] for x in inputs], PORT_W)
    dut.set_i.value = common.flatten([x[1] for x in inputs], PORT_W)


def random_ff(rng: random.Random, sum_frac: int) -> int:
    """
    A feedforward term: mostly a few thousand counts, sometimes huge.
    """

    if rng.random() < LARGE_FF_CHANCE:
        top = (1 << (FF_W - 1)) - 1

        return rng.randint(-top - 1, top)
    span = 1 << (FF_UNITS + sum_frac)

    return rng.randint(-span, span)


async def pulse(dut, name: str) -> None:
    getattr(dut, name).value = 1
    await RisingEdge(dut.clk_i)
    getattr(dut, name).value = 0


async def run_tick(dut, overrun: bool) -> tuple[int, int]:
    """
    Tick, optionally tick again mid-way.

    Finds the cycles to valid_o and the edge that took the tick.
    """

    await pulse(dut, "tick_i")
    edge = round(get_sim_time("ns") / CLK_NS)
    # Edges after the one that took the tick.
    cycles, overran = 0, False

    while True:
        await FallingEdge(dut.clk_i)
        overran |= bool(int(dut.overrun_o.value))
        if int(dut.valid_o.value):
            break
        if overrun and cycles == OVERRUN_AT:
            dut.tick_i.value = 1
            await RisingEdge(dut.clk_i)
            dut.tick_i.value = 0
            cycles += 1
            continue
        await RisingEdge(dut.clk_i)
        cycles += 1
        assert cycles < TIMEOUT_CYCLES, "The tick did not finish"
    assert overran == overrun, "overrun_o did not match the extra tick"

    return cycles, edge


@cocotb.test()
async def rewrite_ticks(dut):
    cfg = json.loads(Path(os.environ["PID_CONFIG"]).read_text())
    rng = random.Random(cfg["seed"] * 7)
    n = cfg["axes"]
    fixes = model.Fixes.rewrite(cfg["rounding"], cfg["gate"])
    formats = model.Formats(**cfg["formats"])
    sum_frac = model.Widths.of(formats).max_frac
    pids = [model.Pid(formats=formats, fixes=fixes) for _ in range(n)]

    cocotb.start_soon(Clock(dut.clk_i, CLK_NS, unit="ns").start())

    for name in ("tick_i", "init_i", "dt_source_i"):
        getattr(dut, name).value = 0

    dut.ff_valid_i.value = (1 << n) - 1
    drive(dut, [model.Params()] * n, [(0, 0)] * n, [None] * n, [0] * n)
    await pulse(dut, "init_i")

    plans: list[list] = [[] for _ in range(n)]
    params = [model.Params() for _ in range(n)]
    holds: list[int | None] = [None] * n
    segments = [0] * n

    # The edge of the last accepted tick since init_i, the last gap, and the
    # period the measured timing has cached.
    last_edge: int | None = None
    gap = 0
    cached: int | None = None

    for t in range(AXIS_TICKS // n):
        inputs = []

        for a in range(n):
            if not plans[a]:
                quiet = segments[a] % QUIET_EVERY == 0
                params[a] = quiet_params(rng) if quiet else random_params(rng)
                plans[a] = trajectory(rng, rng.randint(*SEGMENT_TICKS))
                holds[a] = None
                if rng.random() < HELD_CHANCE:
                    holds[a] = rng.choice(
                        (rng.randint(-DAC_MAX, DAC_MAX), rng.randint(-TOP, TOP))
                    )
                segments[a] += 1
            inputs.append(plans[a].pop(0))

        # The axes share one dt.
        for p in params[1:]:
            p.dt, p.dt_inv = params[0].dt, params[0].dt_inv

        ffs = [random_ff(rng, sum_frac) for _ in range(n)]
        measure = rng.random() < MEASURED_CHANCE
        dut.dt_source_i.value = int(measure)
        drive(dut, params, inputs, holds, ffs)

        if rng.random() > REPEAT_GAP_CHANCE:
            gap = rng.randint(*TICK_GAP)
        await ClockCycles(dut.clk_i, gap)
        await FallingEdge(dut.clk_i)

        cycles, edge = await run_tick(dut, rng.random() < OVERRUN_CHANCE)
        miss = False
        if measure and last_edge is not None:
            period = edge - last_edge
            miss = period != cached
            cached = period
            dt, dt_inv = model.measured_timing(period, formats, CLK_HZ)
            for p in params:
                p.dt, p.dt_inv = dt, dt_inv

        last_edge = edge
        got = common.unflatten(int(dut.out_o.value), n, PORT_W)
        want = [
            pid.tick(pos, sp, p, enable=h is None, held=h or 0, ff=f)
            for pid, (pos, sp), p, h, f in zip(
                pids, inputs, params, holds, ffs, strict=True
            )
        ]

        assert got == want, f"{cfg} tick {t}: {got} != {want}"
        expected = tick_cycles(n, miss, formats)
        assert cycles == expected, f"{cycles} cycles, expected {expected}"
        await RisingEdge(dut.clk_i)
        if rng.random() < INIT_CHANCE:
            await pulse(dut, "init_i")
            last_edge = None
            cached = None
            for pid in pids:
                pid.reset()

    counts: dict[str, int] = {}

    for pid in pids:
        for name, c in pid.coverage.counts.items():
            counts[name] = counts.get(name, 0) + c
    cocotb.log.info("Coverage: %s", counts)
    required = [
        name
        for name in REQUIRED
        if name != "error limited" or error_can_saturate(formats)
    ]
    missing = [name for name in required if name not in counts]
    assert not missing, f"Paths never exercised: {missing}"


@pytest.mark.parametrize("seed", SEEDS)
def test_pid_core(seed):
    cfg = random_config(seed)
    out = common.config_dir(f"pid_core_{seed}")
    (out / "config.json").write_text(json.dumps(cfg))
    (out / "pid_core_rtw.vhd").write_text(wrapper(cfg))
    common.run(
        "pid_core_rtw",
        "test_pid_core",
        [
            *common.GLOBAL,
            *common.MATRIX_ENGINE,
            *common.PID,
            out / "pid_core_rtw.vhd",
        ],
        Path(__file__).parent,
        build_name=f"pid_core_{seed}",
        extra_env={"PID_CONFIG": str(out / "config.json")},
    )
