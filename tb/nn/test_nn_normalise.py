"""
cocotb test of nn_normalise over random configurations: input counts,
widths, means, multipliers, shifts and both rounding modes.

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
import cocotb_common as common  # noqa: E402

CLK_NS = common.CLK_NS
SEEDS = (1, 2, 3, 4)
# Input samples run through each configuration.
TRIALS = 6
ADDR_W = 8
MEAN_BITS = 31
MULT_MAX = (1 << 17) - 1


def random_config(seed: int) -> dict:
    rng = random.Random(seed)
    in_w = rng.randint(20, 48)
    out_bits = rng.randint(8, 20)
    n = rng.randint(3, 30)

    return {
        "n": n,
        "in_w": in_w,
        "out_bits": out_bits,
        "out_w": out_bits + rng.randint(0, 4),
        # Means fit the input (asserted) and a VHDL integer (32-bit).
        "mean": [
            rng.randint(-span, span)
            for span in [1 << (min(in_w, MEAN_BITS) - 2)] * n
        ],
        "mult": [
            rng.choice((-1, 1)) * rng.randint(1, MULT_MAX) for _ in range(n)
        ],
        "shift": [rng.randint(4, 30) for _ in range(n)],
        "round": rng.choice(("HALF_AWAY", "HALF_EVEN")),
        "seed": seed,
    }


def wrapper(cfg: dict) -> str:
    n, in_w, out_w = cfg["n"], cfg["in_w"], cfg["out_w"]

    return f"""
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.fp_utils.all;
use work.matrix_consts.all;

entity nn_normalise_rtw is
    port (
        clk_i, init_i, start_i : in std_logic;
        x_i : in std_logic_vector({n * in_w - 1} downto 0);
        wr_addr_o : out std_logic_vector({ADDR_W - 1} downto 0);
        wr_data_o : out std_logic_vector({out_w - 1} downto 0);
        wr_en_o, done_o : out std_logic
    );
end entity;

architecture rtl of nn_normalise_rtw is
    signal x : acc_array(0 to {n - 1})({in_w - 1} downto 0);
    signal addr : natural range 0 to {n - 1};
    signal data : signed({out_w - 1} downto 0);
begin
    gen : for k in 0 to {n - 1} generate
        x(k) <= signed(x_i((k + 1) * {in_w} - 1 downto k * {in_w}));
    end generate;
    wr_addr_o <= std_logic_vector(to_unsigned(addr, {ADDR_W}));
    wr_data_o <= std_logic_vector(data);

    uut : entity work.nn_normalise
        generic map (
            N_INPUTS => {n},
            IN_W => {in_w},
            OUT_BITS => {cfg["out_bits"]},
            OUT_W => {out_w},
            MEAN => {common.vhdl_ints(cfg["mean"])},
            MULT => {common.vhdl_ints(cfg["mult"])},
            SHIFT => {common.vhdl_ints(cfg["shift"])},
            ROUNDING => {cfg["round"]}
        )
        port map (
            clk_i => clk_i, init_i => init_i, start_i => start_i, x_i => x,
            wr_addr_o => addr, wr_data_o => data, wr_en_o => wr_en_o,
            done_o => done_o
        );
end architecture;
"""


def reference(cfg: dict, x: list[int]) -> list[int]:
    return [
        common.saturate(
            common.round_shift(
                (x[k] - cfg["mean"][k]) * cfg["mult"][k],
                cfg["shift"][k],
                cfg["round"],
            ),
            cfg["out_bits"],
        )
        for k in range(cfg["n"])
    ]


@cocotb.test()
async def random_inputs(dut):
    cfg = json.loads(Path(os.environ["NN_TEST_CONFIG"]).read_text())
    rng = random.Random(cfg["seed"] * 7)
    cocotb.start_soon(Clock(dut.clk_i, CLK_NS, unit="ns").start())
    dut.start_i.value = 0
    dut.init_i.value = 1
    await ClockCycles(dut.clk_i, 2)
    dut.init_i.value = 0
    span = 1 << (cfg["in_w"] - 2)

    for _ in range(TRIALS):
        x = [rng.randint(-span, span) for _ in range(cfg["n"])]
        dut.x_i.value = common.flatten(x, cfg["in_w"])
        dut.start_i.value = 1
        await RisingEdge(dut.clk_i)
        dut.start_i.value = 0
        got: dict[int, int] = {}

        while True:
            await FallingEdge(dut.clk_i)
            if int(dut.wr_en_o.value):
                got[int(dut.wr_addr_o.value)] = common.signed_of(
                    int(dut.wr_data_o.value), cfg["out_w"]
                )
            if int(dut.done_o.value):
                break
        want = reference(cfg, x)
        assert [got[k] for k in range(cfg["n"])] == want, cfg


@pytest.mark.parametrize("seed", SEEDS)
def test_nn_normalise(seed):
    cfg = random_config(seed)
    out = common.config_dir(f"normalise_{seed}")
    (out / "config.json").write_text(json.dumps(cfg))
    (out / "nn_normalise_rtw.vhd").write_text(wrapper(cfg))
    common.run(
        "nn_normalise_rtw",
        "test_nn_normalise",
        [
            *common.GLOBAL,
            *common.MATRIX_ENGINE,
            common.ROOT / "src/nn/nn_report.vhd",
            common.ROOT / "src/nn/nn_scale_pipe.vhd",
            common.ROOT / "src/nn/nn_normalise.vhd",
            out / "nn_normalise_rtw.vhd",
        ],
        Path(__file__).parent,
        build_name=f"nn_normalise_{seed}",
        extra_env={"NN_TEST_CONFIG": str(out / "config.json")},
    )
