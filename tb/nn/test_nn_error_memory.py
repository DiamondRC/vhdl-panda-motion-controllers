"""
cocotb test of nn_error_memory over random configurations: axes, taps,
widths, binary points, coefficients, integral limit, both rounding
modes and a clear.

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
UPDATES = 25


def random_config(seed: int) -> dict:
    rng = random.Random(seed)
    coef_frac = rng.randint(12, 20)
    taps = rng.randint(2, 5)
    decay = [rng.randint(1, (1 << coef_frac) - 1) for _ in range(taps - 1)]
    state_w = rng.randint(18, 30)

    return {
        "axes": rng.randint(1, 4),
        "taps": taps,
        "in_w": rng.randint(16, 42),
        "in_frac": rng.randint(4, 12),
        "state_w": state_w,
        "state_frac": rng.randint(4, 14),
        "coef_frac": coef_frac,
        "decay": decay,
        "gain": [(1 << coef_frac) - d for d in decay],
        "integral_gain": rng.randint(1, 1 << (coef_frac - 4)),
        "integral_limit": rng.randint(1, 1 << (state_w - 3)),
        "round": rng.choice(("HALF_AWAY", "HALF_EVEN")),
        "seed": seed,
    }


def wrapper(cfg: dict) -> str:
    axes, taps = cfg["axes"], cfg["taps"]
    in_w, state_w = cfg["in_w"], cfg["state_w"]

    return f"""
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.fp_utils.all;
use work.matrix_consts.all;

entity nn_error_memory_rtw is
    port (
        clk_i, init_i, clear_i, update_i : in std_logic;
        error_i : in std_logic_vector({axes * in_w - 1} downto 0);
        taps_o : out std_logic_vector({axes * taps * state_w - 1} downto 0);
        done_o : out std_logic
    );
end entity;

architecture rtl of nn_error_memory_rtw is
    signal err : acc_array(0 to {axes - 1})({in_w - 1} downto 0);
    signal taps : acc_array(0 to {axes * taps - 1})({state_w - 1} downto 0);
begin
    gen_in : for k in 0 to {axes - 1} generate
        err(k) <= signed(error_i((k + 1) * {in_w} - 1 downto k * {in_w}));
    end generate;
    gen_out : for k in 0 to {axes * taps - 1} generate
        taps_o((k + 1) * {state_w} - 1 downto k * {state_w}) <=
            std_logic_vector(taps(k));
    end generate;

    uut : entity work.nn_error_memory
        generic map (
            N_AXES => {axes},
            N_TAPS => {taps},
            IN_W => {in_w},
            IN_FRAC => {cfg["in_frac"]},
            STATE_W => {state_w},
            STATE_FRAC => {cfg["state_frac"]},
            COEF_FRAC => {cfg["coef_frac"]},
            DECAY => {common.vhdl_ints(cfg["decay"])},
            GAIN => {common.vhdl_ints(cfg["gain"])},
            INTEGRAL_GAIN => {cfg["integral_gain"]},
            INTEGRAL_LIMIT => {cfg["integral_limit"]},
            ROUNDING => {cfg["round"]}
        )
        port map (
            clk_i => clk_i, init_i => init_i, clear_i => clear_i,
            update_i => update_i, error_i => err, taps_o => taps,
            done_o => done_o
        );
end architecture;
"""


def update(cfg: dict, taps: list[int], errors: list[int]) -> list[int]:
    """
    One tick of the reference error memory.
    """

    in_frac, state_frac = cfg["in_frac"], cfg["state_frac"]
    state_up = max(in_frac - state_frac, 0)
    error_up = max(state_frac - in_frac, 0)
    drop = max(in_frac, state_frac) + cfg["coef_frac"] - state_frac
    out = list(taps)

    for a in range(cfg["axes"]):
        for k in range(cfg["taps"]):
            i = a * cfg["taps"] + k
            if k < cfg["taps"] - 1:
                term = (taps[i] * cfg["decay"][k] << state_up) + (
                    errors[a] * cfg["gain"][k] << error_up
                )
                value = common.round_shift(term, drop, cfg["round"])
            else:
                limit = cfg["integral_limit"]
                value = taps[i] + common.round_shift(
                    errors[a] * cfg["integral_gain"] << error_up,
                    drop,
                    cfg["round"],
                )
                value = max(-limit, min(limit, value))
            out[i] = common.saturate(value, cfg["state_w"])

    return out


@cocotb.test()
async def random_updates(dut):
    cfg = json.loads(Path(os.environ["NN_TEST_CONFIG"]).read_text())
    rng = random.Random(cfg["seed"] * 11)
    n_state = cfg["axes"] * cfg["taps"]
    cocotb.start_soon(Clock(dut.clk_i, CLK_NS, unit="ns").start())
    dut.update_i.value = 0
    dut.clear_i.value = 0
    dut.init_i.value = 1
    await ClockCycles(dut.clk_i, 2)
    dut.init_i.value = 0
    taps = [0] * n_state
    span = 1 << (cfg["in_w"] - 2)

    for n in range(UPDATES):
        errors = [rng.randint(-span, span) for _ in range(cfg["axes"])]
        dut.error_i.value = common.flatten(errors, cfg["in_w"])
        dut.update_i.value = 1
        await RisingEdge(dut.clk_i)
        dut.update_i.value = 0

        while True:
            await FallingEdge(dut.clk_i)
            if int(dut.done_o.value):
                break
        await RisingEdge(dut.clk_i)
        await FallingEdge(dut.clk_i)
        taps = update(cfg, taps, errors)
        got = common.unflatten(int(dut.taps_o.value), n_state, cfg["state_w"])
        assert got == taps, f"update {n}: {cfg}"

    dut.clear_i.value = 1
    await RisingEdge(dut.clk_i)
    dut.clear_i.value = 0
    await FallingEdge(dut.clk_i)
    assert int(dut.taps_o.value) == 0


@pytest.mark.parametrize("seed", SEEDS)
def test_nn_error_memory(seed):
    cfg = random_config(seed)
    out = common.config_dir(f"error_memory_{seed}")
    (out / "config.json").write_text(json.dumps(cfg))
    (out / "nn_error_memory_rtw.vhd").write_text(wrapper(cfg))
    common.run(
        "nn_error_memory_rtw",
        "test_nn_error_memory",
        [
            *common.GLOBAL,
            *common.MATRIX_ENGINE,
            common.ROOT / "src/nn/nn_report.vhd",
            common.ROOT / "src/nn/nn_error_memory.vhd",
            out / "nn_error_memory_rtw.vhd",
        ],
        Path(__file__).parent,
        build_name=f"nn_error_memory_{seed}",
        extra_env={"NN_TEST_CONFIG": str(out / "config.json")},
    )
