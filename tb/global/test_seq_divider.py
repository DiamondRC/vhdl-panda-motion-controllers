"""
cocotb test of seq_divider: random and edge-case quotients, each NUM_W edges
after its start, for several widths.

Author: richard.cunningham@diamond.ac.uk
"""

from __future__ import annotations

import random
import sys
from pathlib import Path

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cocotb_common as common  # noqa: E402

CLK_NS = common.CLK_NS
DIVISIONS = 300
WIDTHS = ((8, 4), (42, 33), (89, 33))


@cocotb.test()
async def random_divisions(dut):
    num_w, den_w = int(dut.NUM_W.value), int(dut.DEN_W.value)
    rng = random.Random(num_w * 1000 + den_w)
    cocotb.start_soon(Clock(dut.clk_i, CLK_NS, unit="ns").start())
    dut.start_i.value = 0
    dut.init_i.value = 1
    await RisingEdge(dut.clk_i)
    dut.init_i.value = 0
    top_num, top_den = (1 << num_w) - 1, (1 << den_w) - 1
    cases = [(top_num, 1), (top_num, top_den), (0, 5), (7, 0), (1, top_den)]
    cases += [
        (rng.randint(0, top_num), rng.randint(1, top_den))
        for _ in range(DIVISIONS)
    ]

    for num, den in cases:
        dut.num_i.value = num
        dut.den_i.value = den
        dut.start_i.value = 1
        await RisingEdge(dut.clk_i)
        dut.start_i.value = 0
        edges = 0

        while True:
            await FallingEdge(dut.clk_i)
            if int(dut.done_o.value):
                break
            await RisingEdge(dut.clk_i)
            edges += 1
        want = num // den if den else top_num
        assert int(dut.quot_o.value) == want, f"{num} / {den}"
        assert edges == num_w, f"{edges} edges, expected {num_w}"
        await RisingEdge(dut.clk_i)


@pytest.mark.parametrize("widths", WIDTHS)
def test_seq_divider(widths):
    num_w, den_w = widths
    common.run(
        "seq_divider",
        "test_seq_divider",
        [*common.GLOBAL, common.ROOT / "src/global/seq_divider.vhd"],
        Path(__file__).parent,
        parameters={"NUM_W": num_w, "DEN_W": den_w},
        build_name=f"seq_divider_{num_w}_{den_w}",
    )
