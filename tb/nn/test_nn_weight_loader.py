"""
cocotb test of nn_weight_loader: a word stream lands lane by lane,
each lane's bank in address order and only a complete image commits, once.
A commit before the image is complete, a word past its end and a second
commit are each refused with an error.

Author: richard.cunningham@diamond.ac.uk
"""

from __future__ import annotations

import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cocotb_common as common  # noqa: E402

CLK_NS = common.CLK_NS
LANES = 3
DEPTH = 8
WEIGHT_BITS = 16
# Words written before the early commit: partway into the second lane.
PARTIAL = DEPTH + 5


async def pulse(dut, name: str) -> None:
    getattr(dut, name).value = 1
    await RisingEdge(dut.clk_i)
    getattr(dut, name).value = 0


async def commit(dut) -> tuple[int, int]:
    """
    Request a commit; returns (commit_o, error_o) as it is answered.
    """

    await pulse(dut, "commit_i")
    await FallingEdge(dut.clk_i)

    return int(dut.commit_o.value), int(dut.error_o.value)


@cocotb.test()
async def stream_and_commit(dut):
    cocotb.start_soon(Clock(dut.clk_i, CLK_NS, unit="ns").start())
    for name in ("init_i", "start_i", "word_i", "word_valid_i", "commit_i"):
        getattr(dut, name).value = 0
    dut.init_i.value = 1
    await ClockCycles(dut.clk_i, 2)
    dut.init_i.value = 0
    await pulse(dut, "start_i")
    words = LANES * DEPTH
    seen = []
    errors = 0

    async def watch():
        nonlocal errors

        while True:
            await FallingEdge(dut.clk_i)
            errors += int(dut.error_o.value)
            if int(dut.wr_en_o.value):
                seen.append(
                    (
                        int(dut.wr_lane_o.value),
                        int(dut.wr_addr_o.value),
                        dut.wr_data_o.value.to_signed(),
                    )
                )

    watcher = cocotb.start_soon(watch())

    async def stream(first: int, count: int) -> None:
        for k in range(first, first + count):
            dut.word_i.value = (k - 300) & ((1 << WEIGHT_BITS) - 1)
            dut.word_valid_i.value = 1
            await RisingEdge(dut.clk_i)
        dut.word_valid_i.value = 0
        await ClockCycles(dut.clk_i, 2)

    await stream(0, PARTIAL)
    assert await commit(dut) == (0, 1), "A partial image committed"

    await stream(PARTIAL, words - PARTIAL)
    assert seen == [(k // DEPTH, k % DEPTH, k - 300) for k in range(words)]
    errors = 0
    await stream(words, 1)
    assert len(seen) == words and errors == 1, "A word past the end landed"

    assert await commit(dut) == (1, 0), "The complete image did not commit"
    assert await commit(dut) == (0, 1), "One image committed twice"
    watcher.cancel()


def test_nn_weight_loader():
    common.run(
        "nn_weight_loader",
        "test_nn_weight_loader",
        [*common.GLOBAL, common.ROOT / "src/nn/nn_weight_loader.vhd"],
        Path(__file__).parent,
        parameters={"G_LANES": LANES, "DEPTH": DEPTH, "WEIGHT_W": WEIGHT_BITS},
    )
