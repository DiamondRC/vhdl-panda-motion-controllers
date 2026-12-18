"""
cocotb test of nn_pwl: the generated tanh tables and random configurations
(segments, widths, binary points, tables, end value and rounding mode).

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
SAMPLES = 2000
# Cycles to wait for the pipeline to empty after the last input.
DRAIN_CYCLES = 16
SEEDS = (1, 2, 3, 4)

# The controller's tanh: Q.24 in 29 bits, 1024 segments over [0, 8).
TANH = {
    "segments": 1024,
    "in_w": 29,
    "in_frac": 24,
    "seg_shift": 17,
    "table_w": 26,
    "round": "HALF_AWAY",
}


def read_mem(path: Path, bits: int) -> list[int]:
    words = path.read_text().split()

    return [common.signed_of(int(w, 16), bits) for w in words]


def tanh_config() -> dict:
    cfg: dict = dict(TANH, seed=0)
    values = read_mem(common.NN_GENERATED / "tanh_values.mem", TANH["table_w"])
    slopes = read_mem(common.NN_GENERATED / "tanh_slopes.mem", TANH["table_w"])
    # Past the table the function holds the last segment's end.
    cfg["end"] = values[-1] + common.round_shift(
        slopes[-1] << TANH["seg_shift"], TANH["in_frac"]
    )
    cfg["values_file"] = str(common.NN_GENERATED / "tanh_values.mem")
    cfg["slopes_file"] = str(common.NN_GENERATED / "tanh_slopes.mem")

    return cfg


def random_config(seed: int, out: Path) -> dict:
    rng = random.Random(seed)
    segments = 1 << rng.randint(3, 9)
    in_w = rng.randint(14, 32)
    table_w = rng.randint(10, 26)
    # A segment spans at most one unit, so the interpolation stays in range.
    in_frac = rng.randint(6, min(in_w - 1, 24))
    seg_shift = rng.randint(1, min(in_frac, in_w - 1))
    span = 1 << (table_w - 3)
    values = [rng.randint(-span, span) for _ in range(segments)]
    slopes = [rng.randint(-span, span) for _ in range(segments)]
    common.write_mem(out / "values.mem", values, table_w)
    common.write_mem(out / "slopes.mem", slopes, table_w)

    return {
        "seed": seed,
        "segments": segments,
        "in_w": in_w,
        "in_frac": in_frac,
        "seg_shift": seg_shift,
        "table_w": table_w,
        "end": rng.randint(-span, span),
        "round": rng.choice(("HALF_AWAY", "HALF_EVEN")),
        "values_file": str(out / "values.mem"),
        "slopes_file": str(out / "slopes.mem"),
    }


def wrapper(cfg: dict) -> str:
    return f"""
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.fp_utils.all;

entity nn_pwl_rtw is
    port (
        clk_i, x_valid_i : in std_logic;
        x_i : in std_logic_vector({cfg["in_w"] - 1} downto 0);
        y_o : out std_logic_vector({cfg["table_w"] - 1} downto 0);
        y_valid_o : out std_logic
    );
end entity;

architecture rtl of nn_pwl_rtw is
    signal y : signed({cfg["table_w"] - 1} downto 0);
begin
    y_o <= std_logic_vector(y);

    uut : entity work.nn_pwl
        generic map (
            SEGMENTS => {cfg["segments"]},
            IN_W => {cfg["in_w"]},
            IN_FRAC => {cfg["in_frac"]},
            SEG_SHIFT => {cfg["seg_shift"]},
            TABLE_W => {cfg["table_w"]},
            END_VALUE => {cfg["end"]},
            ROUNDING => {cfg["round"]},
            VALUES_FILE => "{cfg["values_file"]}",
            SLOPES_FILE => "{cfg["slopes_file"]}"
        )
        port map (
            clk_i => clk_i, x_i => signed(x_i), x_valid_i => x_valid_i,
            y_o => y, y_valid_o => y_valid_o
        );
end architecture;
"""


def reference(cfg: dict, x: int, values: list[int], slopes: list[int]) -> int:
    mag = abs(x)
    seg = mag >> cfg["seg_shift"]
    if seg >= cfg["segments"]:
        y = cfg["end"]
    else:
        within = mag - (seg << cfg["seg_shift"])
        y = values[seg] + common.round_shift(
            slopes[seg] * within, cfg["in_frac"], cfg["round"]
        )

    return common.saturate(-y if x < 0 else y, cfg["table_w"])


@cocotb.test()
async def sweep(dut):
    cfg = json.loads(Path(os.environ["NN_TEST_CONFIG"]).read_text())
    values = read_mem(Path(cfg["values_file"]), cfg["table_w"])
    slopes = read_mem(Path(cfg["slopes_file"]), cfg["table_w"])
    in_w = cfg["in_w"]
    top = (1 << (in_w - 1)) - 1
    end = min(cfg["segments"] << cfg["seg_shift"], top)
    edges = [0, 1, -1, end - 1, end, top, -top - 1, -(end - 1), -end]
    rng = random.Random(cfg["seed"] + 1)
    inputs = edges + [rng.randint(-top - 1, top) for _ in range(SAMPLES)]
    inputs += [rng.randint(-end, end) for _ in range(SAMPLES)]

    cocotb.start_soon(Clock(dut.clk_i, CLK_NS, unit="ns").start())
    dut.x_valid_i.value = 0
    # The clock's first edge leaves 'U', which the design does not count.
    await ClockCycles(dut.clk_i, 2)
    got: list[int] = []

    async def collect():
        while len(got) < len(inputs):
            await FallingEdge(dut.clk_i)
            if int(dut.y_valid_o.value):
                got.append(dut.y_o.value.to_signed())

    collector = cocotb.start_soon(collect())

    for x in inputs:
        dut.x_i.value = x & ((1 << in_w) - 1)
        dut.x_valid_i.value = 1
        await RisingEdge(dut.clk_i)
    dut.x_valid_i.value = 0
    await ClockCycles(dut.clk_i, DRAIN_CYCLES)
    collector.cancel()
    assert len(got) == len(inputs), f"{len(got)} of {len(inputs)} outputs"

    for x, y in zip(inputs, got, strict=True):
        assert y == reference(cfg, x, values, slopes), f"f({x}) = {y}: {cfg}"


@pytest.mark.parametrize("seed", (0, *SEEDS))
def test_nn_pwl(seed):
    out = common.config_dir(f"pwl_{seed}")
    cfg = tanh_config() if seed == 0 else random_config(seed, out)
    (out / "config.json").write_text(json.dumps(cfg))
    (out / "nn_pwl_rtw.vhd").write_text(wrapper(cfg))
    common.run(
        "nn_pwl_rtw",
        "test_nn_pwl",
        [
            *common.GLOBAL,
            *common.MATRIX_ENGINE,
            common.ROOT / "src/nn/nn_report.vhd",
            common.ROOT / "src/nn/nn_scale_pipe.vhd",
            common.ROOT / "src/nn/nn_pwl.vhd",
            out / "nn_pwl_rtw.vhd",
        ],
        Path(__file__).parent,
        build_name=f"nn_pwl_{seed}",
        extra_env={"NN_TEST_CONFIG": str(out / "config.json")},
    )
