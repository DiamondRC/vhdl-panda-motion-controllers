"""
cocotb test of nn_network: random configurations (with and without
normalisation and de-normalisation, depth, layer sizes, lanes, widths,
activations, both rounding modes) against a reference forward pass.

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
SEEDS = (1, 2, 3, 4, 5, 6)
INPUT_SETS = 3
# The pass that sees a second start while busy.
RESTARTED = 1
ACC_W = 48
# Drain and capture cycles mac_core spends on each group.
MAC_GROUP_GAP = 5
MULT_MAX = (1 << 17) - 1
# Generics are 32-bit VHDL integers.
GENERIC_BITS = 31
TIMEOUT_CYCLES = 200_000
FIXTURES = Path(__file__).parent / "fixtures"


def random_config(seed: int) -> dict:
    rng = random.Random(seed)
    n_inputs = rng.randint(3, 20)
    in_w = rng.randint(20, 48)
    act_bits = rng.randint(8, 20)
    layers = rng.randint(1, 4)
    rows = [rng.randint(1, 40) for _ in range(layers)]
    cols = [n_inputs] + rows[:-1]
    lanes = rng.choice((1, 3, 4, 16))
    act_w = act_bits + rng.randint(0, 4)

    for k, c in enumerate(cols):
        # A multi-group layer needs time to drain each group (asserted).
        if rows[k] > lanes and c + MAC_GROUP_GAP < lanes:
            rows[k] = lanes
            if k + 1 < layers:
                cols[k + 1] = lanes
    n_out = rows[-1]
    mean_span = 1 << (min(in_w, GENERIC_BITS) - 2)

    # The seed's low bits pick the stages, so SEEDS covers every pairing.
    normalise = seed % 2 == 1
    denormalise = (seed // 2) % 2 == 1
    out_bits = rng.randint(16, 40)
    offset_span = 1 << (min(out_bits, GENERIC_BITS) - 2)
    raw_w = 48

    return {
        "seed": seed,
        "n_inputs": n_inputs,
        "in_w": in_w,
        "in_mean": [
            rng.randint(-mean_span, mean_span) for _ in range(n_inputs)
        ],
        "in_mult": [
            rng.choice((-1, 1)) * rng.randint(1, MULT_MAX)
            for _ in range(n_inputs)
        ],
        "in_shift": [rng.randint(4, 30) for _ in range(n_inputs)],
        "normalise": normalise,
        "act_bits": act_bits,
        "act_w": act_w,
        "rows": rows,
        "cols": cols,
        "lanes": lanes,
        "weight_w": rng.randint(8, 16),
        "out_w": [rng.randint(8, act_w) for _ in range(layers)],
        "acts": [rng.choice(("ACT_RELU", "ACT_NONE")) for _ in range(layers)],
        "mult": [rng.randint(1, MULT_MAX) for _ in range(layers)],
        "shift": [rng.randint(16, 32) for _ in range(layers)],
        "acc_w": ACC_W,
        "raw_w": raw_w,
        "denormalise": denormalise,
        "out_bits": out_bits,
        "out_mult": [
            rng.choice((-1, 1)) * rng.randint(1, MULT_MAX) for _ in range(n_out)
        ],
        "out_shift": [rng.randint(4, 30) for _ in range(n_out)],
        "out_offset": [
            rng.randint(-offset_span, offset_span) for _ in range(n_out)
        ],
        "round": rng.choice(("HALF_AWAY", "HALF_EVEN")),
    }


def random_params(cfg: dict) -> tuple[list, list]:
    rng = random.Random(cfg["seed"] * 13)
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


def out_width(cfg: dict) -> int:
    return cfg["out_bits"] if cfg["denormalise"] else cfg["raw_w"]


def reference(cfg: dict, weights, biases, x: list[int]) -> list[int]:
    mode = cfg["round"]
    if cfg["normalise"]:
        x = [
            common.round_shift((v - m) * k, s, mode)
            for v, m, k, s in zip(
                x, cfg["in_mean"], cfg["in_mult"], cfg["in_shift"], strict=True
            )
        ]
    inputs = [common.saturate(v, cfg["act_bits"]) for v in x]
    raw = common.mlp_forward(cfg, weights, biases, inputs, cfg["raw_w"])
    if not cfg["denormalise"]:
        return raw

    return [
        common.saturate(common.round_shift(v * k, s, mode) + o, cfg["out_bits"])
        for v, k, s, o in zip(
            raw,
            cfg["out_mult"],
            cfg["out_shift"],
            cfg["out_offset"],
            strict=True,
        )
    ]


def literal_generics(cfg: dict, bases: list[int], depth: int) -> dict:
    ints = common.vhdl_ints
    acts = cfg["acts"]
    act_vec = (
        f"(0 => {acts[0]})" if len(acts) == 1 else "(" + ", ".join(acts) + ")"
    )
    denorm = cfg["denormalise"]

    return {
        "N_INPUTS": cfg["n_inputs"],
        "IN_W": cfg["in_w"],
        "IN_MEAN": ints(cfg["in_mean"]),
        "IN_MULT": ints(cfg["in_mult"]),
        "IN_SHIFT": ints(cfg["in_shift"]),
        "ACT_BITS": cfg["act_bits"],
        "G_NORMALISE": "true" if cfg["normalise"] else "false",
        "N_LAYERS": len(cfg["rows"]),
        "LAYER_ROWS": ints(cfg["rows"]),
        "LAYER_COLS": ints(cfg["cols"]),
        "LAYER_BASE": ints(bases),
        "LAYER_MULT": ints(cfg["mult"]),
        "LAYER_SHIFT": ints(cfg["shift"]),
        "LAYER_OUT_W": ints(cfg["out_w"]),
        "LAYER_ACT": act_vec,
        "G_LANES": cfg["lanes"],
        "ACT_W": cfg["act_w"],
        "WEIGHT_W": cfg["weight_w"],
        "ACC_W": cfg["acc_w"],
        "WEIGHT_DEPTH": depth,
        "RAW_W": cfg["raw_w"],
        "G_DENORMALISE": "true" if denorm else "false",
        "OUT_BITS": cfg["out_bits"],
        "OUT_W": out_width(cfg),
        "OUT_MULT": ints(cfg["out_mult"]),
        "OUT_SHIFT": ints(cfg["out_shift"]),
        "OUT_OFFSET": ints(cfg["out_offset"]),
        "ROUNDING": cfg["round"],
    }


def package_generics(cfg: dict) -> dict:
    """The exported network's generics, read from its generated package."""

    names = {
        "N_INPUTS": "NET_INPUTS",
        "IN_W": "NET_IN_W",
        "IN_MEAN": "NET_IN_MEAN",
        "IN_MULT": "NET_IN_MULT",
        "IN_SHIFT": "NET_IN_SHIFT",
        "ACT_BITS": "NET_ACT_BITS",
        "G_NORMALISE": "NET_NORMALISE",
        "N_LAYERS": "NET_LAYERS",
        "LAYER_ROWS": "NET_LAYER_ROWS",
        "LAYER_COLS": "NET_LAYER_COLS",
        "LAYER_BASE": "NET_LAYER_BASE",
        "LAYER_MULT": "NET_LAYER_MULT",
        "LAYER_SHIFT": "NET_LAYER_SHIFT",
        "LAYER_OUT_W": "NET_LAYER_OUT_W",
        "LAYER_ACT": "NET_LAYER_ACT",
        "G_LANES": "NET_LANES",
        "ACT_W": "NET_ACT_W",
        "WEIGHT_W": "NET_WEIGHT_W",
        "ACC_W": "NET_ACC_W",
        "WEIGHT_DEPTH": "NET_WEIGHT_DEPTH",
        "RAW_W": "NET_RAW_W",
        "OUT_BITS": "NET_OUT_BITS",
        "OUT_W": "NET_OUT_BITS",
        "OUT_MULT": "NET_OUT_MULT",
        "OUT_SHIFT": "NET_OUT_SHIFT",
        "OUT_OFFSET": "NET_OUT_OFFSET",
        "ROUNDING": "NET_ROUND",
    }

    return names | {"G_DENORMALISE": "true"}


def wrapper(cfg: dict, generics: dict, mem_dir: Path, package: bool) -> str:
    n_in, in_w = cfg["n_inputs"], cfg["in_w"]
    n_out, out_w = cfg["rows"][-1], out_width(cfg)
    gmap = ",\n            ".join(f"{k} => {v}" for k, v in generics.items())
    cycles_args = (
        f"{n_in}, {generics['LAYER_ROWS']}, {generics['LAYER_COLS']}, "
        f"{generics['G_LANES']}, {generics['ACT_W']}, "
        f"{generics['WEIGHT_W']}, {generics['G_DENORMALISE']}"
    )
    use_package = "use work.nn_network_consts.all;" if package else ""

    return f"""
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.fp_utils.all;
use work.matrix_consts.all;
use work.mac_utils.all;
use work.nn_act_types.all;
use work.nn_report.all;
{use_package}

entity nn_network_rtw is
    port (
        clk_i, init_i, start_i : in std_logic;
        x_i : in std_logic_vector({n_in * in_w - 1} downto 0);
        y_o : out std_logic_vector({n_out * out_w - 1} downto 0);
        cycles_o : out std_logic_vector(31 downto 0);
        busy_o, done_o : out std_logic
    );
end entity;

architecture rtl of nn_network_rtw is
    signal x : acc_array(0 to {n_in - 1})({in_w - 1} downto 0);
    signal y : acc_array(0 to {n_out - 1})({out_w - 1} downto 0);
    signal gen : unsigned(GEN_W - 1 downto 0);
begin
    cycles_o <= std_logic_vector(
        to_unsigned(network_cycles({cycles_args}), 32)
    );
    gen_in : for k in 0 to {n_in - 1} generate
        x(k) <= signed(x_i((k + 1) * {in_w} - 1 downto k * {in_w}));
    end generate;
    gen_out : for k in 0 to {n_out - 1} generate
        y_o((k + 1) * {out_w} - 1 downto k * {out_w}) <= std_logic_vector(y(k));
    end generate;

    uut : entity work.nn_network
        generic map (
            {gmap},
            MEM_DIR => "{mem_dir}/"
        )
        port map (
            clk_i => clk_i, init_i => init_i, start_i => start_i, x_i => x,
            wr_lane_i => 0, wr_addr_i => (others => '0'),
            wr_data_i => (others => '0'), wr_en_i => '0', commit_i => '0',
            gen_o => gen, y_o => y, busy_o => busy_o, done_o => done_o
        );
end architecture;
"""


async def run_pass(
    dut, cfg: dict, x: list[int], restart_at: int | None = None
) -> tuple[list[int], int]:
    """
    One pass: the outputs and the cycles from start seen to done.
    """

    dut.x_i.value = common.flatten(x, cfg["in_w"])
    dut.start_i.value = 1
    await RisingEdge(dut.clk_i)
    dut.start_i.value = 0

    cycles = 0

    while True:
        cycles += 1
        if cycles == restart_at:
            dut.x_i.value = common.flatten([~v for v in x], cfg["in_w"])
            dut.start_i.value = 1
        await RisingEdge(dut.clk_i)
        dut.start_i.value = 0
        await FallingEdge(dut.clk_i)
        if int(dut.done_o.value):
            break
        assert cycles < TIMEOUT_CYCLES, "The pass did not finish"
    y = common.unflatten(int(dut.y_o.value), cfg["rows"][-1], out_width(cfg))

    return y, cycles


@cocotb.test()
async def network_passes(dut):
    cfg = json.loads(Path(os.environ["NN_TEST_CONFIG"]).read_text())
    cocotb.start_soon(Clock(dut.clk_i, CLK_NS, unit="ns").start())
    dut.start_i.value = 0
    dut.init_i.value = 1
    await ClockCycles(dut.clk_i, 2)
    dut.init_i.value = 0
    await RisingEdge(dut.clk_i)
    expected_cycles = int(dut.cycles_o.value)

    if "vectors" in cfg:
        cases = list(zip(cfg["vectors"]["x"], cfg["vectors"]["y"], strict=True))
    else:
        weights, biases = random_params(cfg)
        rng = random.Random(cfg["seed"] * 17)
        # Unnormalised inputs straddle the input grid's saturation.
        bits = cfg["in_w"] if cfg["normalise"] else cfg["act_bits"] + 2
        span = 1 << (min(bits, cfg["in_w"]) - 2)
        xs = [
            [rng.randint(-span, span) for _ in range(cfg["n_inputs"])]
            for _ in range(INPUT_SETS)
        ]
        cases = [(x, reference(cfg, weights, biases, x)) for x in xs]

    for n, (x, want) in enumerate(cases):
        # One pass is restarted halfway, during the network's layers.
        restart = expected_cycles // 2 if n == RESTARTED else None
        y, cycles = await run_pass(dut, cfg, x, restart)
        assert y == want, f"{x}: {cfg['seed']}"
        assert cycles == expected_cycles, (
            f"{cycles} cycles, reported {expected_cycles}"
        )
        assert int(dut.busy_o.value) == 0


def sources(extra: list[Path]) -> list[Path]:
    return [
        *common.GLOBAL,
        *common.MATRIX_ENGINE,
        *(
            common.ROOT / "src/nn" / f"{name}.vhd"
            for name in (
                "nn_report",
                "nn_act_types",
                "nn_scale_pipe",
                "nn_normalise",
                "nn_dense",
                "nn_relu",
                "nn_activation",
                "nn_mlp",
                "nn_denormalise",
                "nn_network",
            )
        ),
        *extra,
    ]


@pytest.mark.parametrize("seed", SEEDS)
def test_nn_network(seed):
    cfg = random_config(seed)
    weights, biases = random_params(cfg)
    out = common.config_dir(f"network_{seed}")
    banks, bases, depth = common.mlp_lane_banks(cfg["lanes"], weights)

    for lane, bank in enumerate(banks):
        common.write_mem(out / f"weights_lane{lane}.mem", bank, cfg["weight_w"])

    for k, b in enumerate(biases):
        common.write_mem(out / f"layer{k}_bias.mem", b, ACC_W)
    (out / "config.json").write_text(json.dumps(cfg))
    generics = literal_generics(cfg, bases, depth)
    (out / "nn_network_rtw.vhd").write_text(
        wrapper(cfg, generics, out, package=False)
    )
    common.run(
        "nn_network_rtw",
        "test_nn_network",
        sources([out / "nn_network_rtw.vhd"]),
        Path(__file__).parent,
        build_name=f"nn_network_{seed}",
        extra_env={"NN_TEST_CONFIG": str(out / "config.json")},
    )


@pytest.mark.parametrize("name", ["network", "network_folded"])
def test_nn_network_exported(name):
    fixture = FIXTURES / name
    cfg = json.loads((fixture / "network.json").read_text())
    cfg |= {"seed": 0, "denormalise": True}
    out = common.config_dir(f"{name}_exported")
    (out / "config.json").write_text(json.dumps(cfg))
    (out / "nn_network_rtw.vhd").write_text(
        wrapper(cfg, package_generics(cfg), fixture, package=True)
    )
    common.run(
        "nn_network_rtw",
        "test_nn_network",
        sources(
            [fixture / "nn_network_consts.vhd", out / "nn_network_rtw.vhd"]
        ),
        Path(__file__).parent,
        build_name=f"nn_{name}_exported",
        extra_env={"NN_TEST_CONFIG": str(out / "config.json")},
    )
