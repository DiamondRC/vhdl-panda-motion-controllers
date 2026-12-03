"""
cocotb test of the feedforward socket.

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

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import cocotb_common as common  # noqa: E402
import pid_model as model  # noqa: E402
from pid_stimulus import random_params, trajectory, word  # noqa: E402
from test_pid_core import chunks, random_formats  # noqa: E402

CLK_NS = common.CLK_NS
SEEDS = (1, 2, 3, 4)
# Seeds whose formats are random; the rest are the original's.
RANDOM_FORMATS = (3, 4)
FORMATS_SALT = 37
TICKS = 400
SEGMENT_TICKS = (10, 60)
INIT_CHANCE = 0.02
PORT_W = model.PORT_W
WORD = (1 << PORT_W) - 1
# pid_ff_types:
# per axis, products, the groups waiting for them and steps.
FF_PRODUCTS, FF_GROUPS, FF_STEPS = 6, 2, 4
GAINS = ("kvff", "kaff", "kpff0", "kpff1")
# A 200 kHz tick's dt_inv on the original's grid.
TYPICAL_DT_INV = 200_000 << model.Formats().dt_inv_frac


def term_width(f: model.Formats) -> int:
    """
    pid_ff_types' deltabot term width.
    """

    w = model.Widths.of(f)
    wide = PORT_W + w.vel
    widths = (
        wide - w.vff_shift,
        wide - w.a_shift,
        PORT_W + w.ri - w.p1_shift,
        PORT_W + 2 * w.ri,
    )

    return max(widths) + 3


def axis_cycles(f: model.Formats) -> int:
    """
    pid_ff_types.deltabot_axis_cycles.
    """

    w = model.Widths.of(f)
    a_w, b_w = PORT_W + w.ri, max(PORT_W, w.ri)
    cells = chunks(a_w, common.BOARD.dsp_coeff_w) * chunks(
        b_w, common.BOARD.dsp_data_w
    )
    capture = 2 + (cells - 1).bit_length() + 2

    return FF_PRODUCTS + FF_GROUPS * capture + FF_STEPS


def ff_formats(rng: random.Random) -> model.Formats:
    """
    Random formats pid_ff(deltabot) accepts, as well as pid_core.
    """

    while True:
        f = random_formats(rng)
        w = model.Widths.of(f)
        if min(w.vff_shift, w.a_shift, w.p1_shift, w.p0_shift) >= 0:
            return f


def random_config(seed: int) -> dict:
    rng = random.Random(seed)
    if seed in RANDOM_FORMATS:
        formats = ff_formats(random.Random(seed * FORMATS_SALT))
    else:
        formats = model.Formats()

    return {
        "seed": seed,
        "axes": rng.randint(1, 4),
        "rounding": rng.choice(model.ROUNDINGS),
        "formats": vars(formats),
    }


def wrapper(cfg: dict) -> str:
    n = cfg["axes"]
    f = model.Formats(**cfg["formats"])
    w = model.Widths.of(f)
    ff_w = term_width(f)
    fracs = (f.kvff_frac, f.kaff_frac, f.kpff0_frac, f.kpff1_frac)

    return f"""
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.fp_utils.all;
use work.matrix_consts.all;
use work.pid_types.all;

entity pid_ff_rtw is
    port (
        clk_i, init_i, start_i : in std_logic;
        set_i : in std_logic_vector({n * PORT_W - 1} downto 0);
        dt_inv_i : in std_logic_vector({PORT_W - 1} downto 0);
        gains_i : in std_logic_vector({n * len(GAINS) * PORT_W - 1} downto 0);
        ff_o : out std_logic_vector({n * ff_w - 1} downto 0);
        valid_o : out std_logic_vector({n - 1} downto 0)
    );
end entity;

architecture rtl of pid_ff_rtw is
    signal sets : pid_words(0 to {n - 1});
    signal gains : pid_words(0 to {n * len(GAINS) - 1});
    signal ffs : acc_array(0 to {n - 1})({ff_w - 1} downto 0);
    signal valids : std_logic_vector(0 to {n - 1});
begin
    gen_axes : for k in 0 to {n - 1} generate
        sets(k) <= signed(set_i((k + 1) * {PORT_W} - 1 downto k * {PORT_W}));
        ff_o((k + 1) * {ff_w} - 1 downto k * {ff_w}) <=
            std_logic_vector(ffs(k));
        valid_o(k) <= valids(k);
    end generate;
    gen_gains : for k in 0 to {n * len(GAINS) - 1} generate
        gains(k) <= signed(
            gains_i((k + 1) * {PORT_W} - 1 downto k * {PORT_W})
        );
    end generate;

    uut : entity work.pid_ff(deltabot)
        generic map (
            N_AXES => {n},
            GAINS => {len(GAINS)},
            GAIN_FRAC => ({", ".join(str(x) for x in fracs)}),
            SET_W => {w.ri},
            DES_FRAC => {f.des_frac},
            DT_INV_FRAC => {f.dt_inv_frac},
            SUM_FRAC => {w.max_frac},
            FF_W => {ff_w},
            ROUNDING => {cfg["rounding"]}
        )
        port map (
            clk_i => clk_i,
            init_i => init_i,
            start_i => start_i,
            set_i => sets,
            dt_inv_i => signed(dt_inv_i),
            gains_i => gains,
            ff_o => ffs,
            valid_o => valids
        );
end architecture;
"""


@cocotb.test()
async def deltabot_terms(dut):
    cfg = json.loads(Path(os.environ["PID_CONFIG"]).read_text())
    rng = random.Random(cfg["seed"] * 11)
    n = cfg["axes"]
    f = model.Formats(**cfg["formats"])
    ff_w, per_axis = term_width(f), axis_cycles(f)
    ffs = [
        model.DeltabotFF(formats=f, rounding=cfg["rounding"]) for _ in range(n)
    ]
    cocotb.start_soon(Clock(dut.clk_i, CLK_NS, unit="ns").start())
    dut.start_i.value = 0
    dut.init_i.value = 1
    await ClockCycles(dut.clk_i, 2)
    dut.init_i.value = 0
    plans: list[list] = [[] for _ in range(n)]
    params = [model.Params() for _ in range(n)]

    for t in range(TICKS):
        for a in range(n):
            if not plans[a]:
                params[a] = random_params(rng)
                plans[a] = trajectory(rng, rng.randint(*SEGMENT_TICKS))
        sets = [plans[a].pop(0)[1] for a in range(n)]
        dt_inv = word(rng, TYPICAL_DT_INV)
        gains = [getattr(p, g) for p in params for g in GAINS]
        dut.set_i.value = common.flatten(sets, PORT_W)
        dut.dt_inv_i.value = dt_inv & WORD
        dut.gains_i.value = common.flatten(gains, PORT_W)
        await FallingEdge(dut.clk_i)
        dut.start_i.value = 1
        await RisingEdge(dut.clk_i)
        dut.start_i.value = 0
        seen = [None] * n

        # Edges after the start's at which each axis' valid_o is seen.
        for edges in range((n + 1) * per_axis):
            await FallingEdge(dut.clk_i)
            valid = int(dut.valid_o.value)
            for a in range(n):
                if valid >> a & 1:
                    seen[a] = edges
            await RisingEdge(dut.clk_i)
        await FallingEdge(dut.clk_i)
        got = common.unflatten(int(dut.ff_o.value), n, ff_w)
        want = [
            ff.tick(sp, dt_inv, p)
            for ff, sp, p in zip(ffs, sets, params, strict=True)
        ]
        assert got == want, f"{cfg} tick {t}: {got} != {want}"
        assert seen == [(a + 1) * per_axis for a in range(n)], seen
        if rng.random() < INIT_CHANCE:
            dut.init_i.value = 1
            await RisingEdge(dut.clk_i)
            dut.init_i.value = 0
            for ff in ffs:
                ff.reset()


@pytest.mark.parametrize("seed", SEEDS)
def test_pid_ff(seed):
    cfg = random_config(seed)
    out = common.config_dir(f"pid_ff_{seed}")
    (out / "config.json").write_text(json.dumps(cfg))
    (out / "pid_ff_rtw.vhd").write_text(wrapper(cfg))
    common.run(
        "pid_ff_rtw",
        "test_pid_ff",
        [
            *common.GLOBAL,
            *common.MATRIX_ENGINE,
            *common.PID,
            out / "pid_ff_rtw.vhd",
        ],
        Path(__file__).parent,
        build_name=f"pid_ff_{seed}",
        extra_env={"PID_CONFIG": str(out / "config.json")},
    )
