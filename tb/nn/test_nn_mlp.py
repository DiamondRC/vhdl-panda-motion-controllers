"""
cocotb test of nn_mlp over random networks: depth, layer sizes, lane count,
widths, activations, rescales and both rounding modes, the outputs
bit-exact against a forward pass of the same integer network.

Then a weight reload: a commit during a pass swaps only before the next one
and the loaded weights survive init_i.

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
SEEDS = (1, 2, 3, 4, 5)
INPUTS_SETS = 3
ACC_W = 48
OUT_W = 48
ADDR_W = 8
# Bits of the lane index on the wrapper's port.
LANE_W = 8
# Drain and capture cycles mac_core spends on each group.
MAC_GROUP_GAP = 5
# Bound on cycles for one pass before the test gives up.
TIMEOUT_CYCLES = 200_000
# A second set of weights for the reload, from its own seed.
RELOAD_SALT = 29
# Cycles into a pass before the reload's commit: layer 0 is running.
COMMIT_AFTER = 3


def random_config(seed: int) -> dict:
    rng = random.Random(seed)
    layers = rng.randint(1, 4)
    act_w = rng.randint(12, 24)
    n_inputs = rng.randint(3, 20)
    rows = [rng.randint(1, 40) for _ in range(layers)]
    cols = [n_inputs] + rows[:-1]

    lanes = rng.choice((1, 3, 4, 16))

    for k, c in enumerate(cols):
        # A multi-group layer needs time to drain each group (asserted).
        if rows[k] > lanes and c + MAC_GROUP_GAP < lanes:
            rows[k] = lanes
            if k + 1 < layers:
                cols[k + 1] = lanes

    return {
        "seed": seed,
        "n_inputs": n_inputs,
        "rows": rows,
        "cols": cols,
        "lanes": lanes,
        "act_w": act_w,
        "weight_w": rng.randint(8, 16),
        "out_w": [rng.randint(8, act_w) for _ in range(layers)],
        "acts": [rng.choice(("ACT_RELU", "ACT_NONE")) for _ in range(layers)],
        "mult": [rng.randint(1, (1 << 17) - 1) for _ in range(layers)],
        "shift": [rng.randint(16, 32) for _ in range(layers)],
        "round": rng.choice(("HALF_AWAY", "HALF_EVEN")),
    }


def random_params(cfg: dict, salt: int = 13) -> tuple[list, list]:
    rng = random.Random(cfg["seed"] * salt)
    top = (1 << (cfg["weight_w"] - 1)) - 1
    weights = [
        [[rng.randint(-top - 1, top) for _ in range(c)] for _ in range(r)]
        for r, c in zip(cfg["rows"], cfg["cols"], strict=True)
    ]
    biases = [
        [rng.randint(-(1 << 30), 1 << 30) for _ in range(r)]
        for r in cfg["rows"]
    ]

    return weights, biases


def wrapper(cfg: dict, bases: list[int], depth: int, mem_dir: Path) -> str:
    n_out = cfg["rows"][-1]
    acts = cfg["acts"]
    act_vec = (
        f"(0 => {acts[0]})" if len(acts) == 1 else "(" + ", ".join(acts) + ")"
    )

    return f"""
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.fp_utils.all;
use work.num_utils.all;
use work.matrix_consts.all;
use work.mac_utils.all;
use work.nn_act_types.all;

entity nn_mlp_rtw is
    port (
        clk_i, init_i, start_i, in_wr_en_i : in std_logic;
        in_wr_addr_i : in std_logic_vector({ADDR_W - 1} downto 0);
        in_wr_data_i : in std_logic_vector({cfg["act_w"] - 1} downto 0);
        wr_lane_i : in std_logic_vector({LANE_W - 1} downto 0);
        wr_addr_i : in std_logic_vector(ceil_log2({depth}) - 1 downto 0);
        wr_data_i : in std_logic_vector({cfg["weight_w"] - 1} downto 0);
        wr_en_i, commit_i : in std_logic;
        gen_o : out std_logic_vector(GEN_W - 1 downto 0);
        out_o : out std_logic_vector({n_out * OUT_W - 1} downto 0);
        done_o : out std_logic
    );
end entity;

architecture rtl of nn_mlp_rtw is
    signal outs : acc_array(0 to {n_out - 1})({OUT_W - 1} downto 0);
    signal gen : unsigned(GEN_W - 1 downto 0);
    signal busy : std_logic;
begin
    gen_out : for k in 0 to {n_out - 1} generate
        out_o((k + 1) * {OUT_W} - 1 downto k * {OUT_W}) <=
            std_logic_vector(outs(k));
    end generate;
    gen_o <= std_logic_vector(gen);

    uut : entity work.nn_mlp
        generic map (
            N_INPUTS => {cfg["n_inputs"]},
            N_LAYERS => {len(cfg["rows"])},
            LAYER_ROWS => {common.vhdl_ints(cfg["rows"])},
            LAYER_COLS => {common.vhdl_ints(cfg["cols"])},
            LAYER_BASE => {common.vhdl_ints(bases)},
            LAYER_MULT => {common.vhdl_ints(cfg["mult"])},
            LAYER_SHIFT => {common.vhdl_ints(cfg["shift"])},
            LAYER_OUT_W => {common.vhdl_ints(cfg["out_w"])},
            LAYER_ACT => {act_vec},
            G_LANES => {cfg["lanes"]},
            ACT_W => {cfg["act_w"]},
            WEIGHT_W => {cfg["weight_w"]},
            ACC_W => {ACC_W},
            WEIGHT_DEPTH => {depth},
            OUT_W => {OUT_W},
            ROUNDING => {cfg["round"]},
            MEM_DIR => "{mem_dir}/"
        )
        port map (
            clk_i => clk_i,
            init_i => init_i,
            in_wr_addr_i => to_integer(unsigned(in_wr_addr_i))
                mod {cfg["n_inputs"]},
            in_wr_data_i => signed(in_wr_data_i),
            in_wr_en_i => in_wr_en_i,
            wr_lane_i => to_integer(unsigned(wr_lane_i)) mod {cfg["lanes"]},
            wr_addr_i => unsigned(wr_addr_i),
            wr_data_i => signed(wr_data_i),
            wr_en_i => wr_en_i,
            commit_i => commit_i,
            gen_o => gen,
            start_i => start_i,
            out_o => outs,
            busy_o => busy,
            done_o => done_o
        );
end architecture;
"""


async def reset(dut) -> None:
    cocotb.start_soon(Clock(dut.clk_i, CLK_NS, unit="ns").start())
    for name in (
        "start_i",
        "in_wr_en_i",
        "in_wr_addr_i",
        "in_wr_data_i",
        "wr_lane_i",
        "wr_addr_i",
        "wr_data_i",
        "wr_en_i",
        "commit_i",
    ):
        getattr(dut, name).value = 0
    await pulse_init(dut)


async def pulse_init(dut) -> None:
    dut.init_i.value = 1
    await ClockCycles(dut.clk_i, 2)
    dut.init_i.value = 0


async def run_pass(dut, cfg: dict, x: list[int], commit_after=None) -> list:
    """One pass on 'x', pulsing commit_i 'commit_after' cycles in."""

    for k, v in enumerate(x):
        dut.in_wr_addr_i.value = k
        dut.in_wr_data_i.value = v & ((1 << cfg["act_w"]) - 1)
        dut.in_wr_en_i.value = 1
        await RisingEdge(dut.clk_i)
    dut.in_wr_en_i.value = 0
    await RisingEdge(dut.clk_i)
    dut.start_i.value = 1
    await RisingEdge(dut.clk_i)
    dut.start_i.value = 0

    for n in range(TIMEOUT_CYCLES):
        if n == commit_after:
            dut.commit_i.value = 1
            await RisingEdge(dut.clk_i)
            dut.commit_i.value = 0
        await FallingEdge(dut.clk_i)
        if int(dut.done_o.value):
            break
    else:
        raise AssertionError("The pass did not finish")
    await RisingEdge(dut.clk_i)
    await FallingEdge(dut.clk_i)

    return common.unflatten(int(dut.out_o.value), cfg["rows"][-1], OUT_W)


def random_inputs(cfg: dict, rng: random.Random) -> list[int]:
    top = (1 << (cfg["act_w"] - 1)) - 1

    return [rng.randint(-top - 1, top) for _ in range(cfg["n_inputs"])]


@cocotb.test()
async def random_network(dut):
    cfg = json.loads(Path(os.environ["NN_TEST_CONFIG"]).read_text())
    weights, biases = random_params(cfg)
    rng = random.Random(cfg["seed"] * 17)
    await reset(dut)

    for _ in range(INPUTS_SETS):
        x = random_inputs(cfg, rng)
        got = await run_pass(dut, cfg, x)
        assert got == common.mlp_forward(cfg, weights, biases, x, OUT_W), cfg


@cocotb.test()
async def reload(dut):
    cfg = json.loads(Path(os.environ["NN_TEST_CONFIG"]).read_text())
    weights, biases = random_params(cfg)
    fresh, _ = random_params(cfg, RELOAD_SALT)
    banks, _, _ = common.mlp_lane_banks(cfg["lanes"], fresh)
    rng = random.Random(cfg["seed"] * 19)
    await reset(dut)
    mask = (1 << cfg["weight_w"]) - 1

    for lane, bank in enumerate(banks):
        for addr, w in enumerate(bank):
            dut.wr_lane_i.value = lane
            dut.wr_addr_i.value = addr
            dut.wr_data_i.value = w & mask
            dut.wr_en_i.value = 1
            await RisingEdge(dut.clk_i)
    dut.wr_en_i.value = 0

    # Committed once layer 0 is running: the whole pass keeps the old bank.
    x = random_inputs(cfg, rng)
    got = await run_pass(dut, cfg, x, commit_after=COMMIT_AFTER)
    assert got == common.mlp_forward(cfg, weights, biases, x, OUT_W), cfg
    assert int(dut.gen_o.value) == 0, "Swapped during a pass"

    x = random_inputs(cfg, rng)
    got = await run_pass(dut, cfg, x)
    assert got == common.mlp_forward(cfg, fresh, biases, x, OUT_W), cfg
    assert int(dut.gen_o.value) == 1, "No swap before the next pass"

    await pulse_init(dut)
    x = random_inputs(cfg, rng)
    got = await run_pass(dut, cfg, x)
    assert got == common.mlp_forward(cfg, fresh, biases, x, OUT_W), cfg
    assert int(dut.gen_o.value) == 1, "init_i reverted the weights"


@pytest.mark.parametrize("seed", SEEDS)
def test_nn_mlp(seed):
    cfg = random_config(seed)
    weights, biases = random_params(cfg)
    out = common.config_dir(f"mlp_{seed}")
    banks, bases, depth = common.mlp_lane_banks(cfg["lanes"], weights)

    for lane, bank in enumerate(banks):
        common.write_mem(out / f"weights_lane{lane}.mem", bank, cfg["weight_w"])

    for k, b in enumerate(biases):
        common.write_mem(out / f"layer{k}_bias.mem", b, ACC_W)
    (out / "config.json").write_text(json.dumps(cfg))
    (out / "nn_mlp_rtw.vhd").write_text(wrapper(cfg, bases, depth, out))
    common.run(
        "nn_mlp_rtw",
        "test_nn_mlp",
        [
            *common.GLOBAL,
            *common.MATRIX_ENGINE,
            *(
                common.ROOT / "src/nn" / f"{n}.vhd"
                for n in (
                    "nn_report",
                    "nn_act_types",
                    "nn_scale_pipe",
                    "nn_dense",
                    "nn_relu",
                    "nn_activation",
                    "nn_mlp",
                )
            ),
            out / "nn_mlp_rtw.vhd",
        ],
        Path(__file__).parent,
        build_name=f"nn_mlp_{seed}",
        extra_env={"NN_TEST_CONFIG": str(out / "config.json")},
    )
