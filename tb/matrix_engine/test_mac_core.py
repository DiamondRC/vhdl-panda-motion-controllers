"""
cocotb tests for mac_core (through mac_core_tw): exact integer matrix-vector
products for random shapes, lane counts and input latencies, signed extremes,
and the bank swap between passes.

Author: richard.cunningham@diamond.ac.uk
"""

from __future__ import annotations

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
A_W, B_W, ACC_W = 24, 16, 48
# Bound on cycles for a job before the test gives up.
TIMEOUT_CYCLES = 100_000
# Words per lane bank: room for the largest job on a single lane.
DEPTH = 4096


def signed_bits(value: int, bits: int) -> int:
    return value & ((1 << bits) - 1)


def as_signed(value: int, bits: int) -> int:
    return value - (1 << bits) if value >> (bits - 1) & 1 else value


async def reset(dut) -> None:
    cocotb.start_soon(Clock(dut.clk_i, CLK_NS, unit="ns").start())
    for name in (
        "wr_lane_i",
        "wr_addr_i",
        "wr_data_i",
        "wr_en_i",
        "commit_i",
        "x_wr_addr_i",
        "x_wr_data_i",
        "x_wr_en_i",
        "start_i",
        "rows_i",
        "cols_i",
        "w_base_i",
    ):
        getattr(dut, name).value = 0
    dut.init_i.value = 1
    await ClockCycles(dut.clk_i, 2)
    dut.init_i.value = 0
    await RisingEdge(dut.clk_i)


async def load_weights(dut, w: list[list[int]], base: int) -> None:
    """
    Row r of 'w' into lane r mod L at base + (r div L) * cols + c.
    """

    lanes = int(dut.G_LANES.value)
    cols = len(w[0])

    for r, row in enumerate(w):
        for c, v in enumerate(row):
            dut.wr_lane_i.value = r % lanes
            dut.wr_addr_i.value = base + (r // lanes) * cols + c
            dut.wr_data_i.value = signed_bits(v, B_W)
            dut.wr_en_i.value = 1
            await RisingEdge(dut.clk_i)
    dut.wr_en_i.value = 0
    dut.commit_i.value = 1
    await RisingEdge(dut.clk_i)
    dut.commit_i.value = 0


async def load_x(dut, x: list[int]) -> None:
    for c, v in enumerate(x):
        dut.x_wr_addr_i.value = c
        dut.x_wr_data_i.value = signed_bits(v, A_W)
        dut.x_wr_en_i.value = 1
        await RisingEdge(dut.clk_i)
    dut.x_wr_en_i.value = 0


async def run_job(dut, rows: int, cols: int, base: int) -> list[int]:
    """
    Start a job and collect every row's sum in order.
    """

    lanes = int(dut.G_LANES.value)
    dut.rows_i.value = rows
    dut.cols_i.value = cols
    dut.w_base_i.value = base
    dut.start_i.value = 1
    await RisingEdge(dut.clk_i)
    dut.start_i.value = 0
    out: dict[int, int] = {}

    for _ in range(TIMEOUT_CYCLES):
        await FallingEdge(dut.clk_i)
        if int(dut.res_valid_o.value):
            first = int(dut.res_row_o.value)
            # Lanes past the last row hold unwritten weights: read only
            # the valid lanes' slices (most significant lane first).
            bits = str(dut.res_o.value)

            for lane in range(lanes):
                if first + lane < rows:
                    end = len(bits) - lane * ACC_W
                    out[first + lane] = as_signed(
                        int(bits[end - ACC_W : end], 2), ACC_W
                    )
        if int(dut.done_o.value):
            break
    else:
        raise AssertionError("The job did not finish")

    return [out[r] for r in range(rows)]


def matvec(w: list[list[int]], x: list[int]) -> list[int]:
    return [sum(a * b for a, b in zip(row, x, strict=True)) for row in w]


def random_matrix(rng, rows, cols, extreme=False):
    lo, hi = -(1 << (B_W - 1)), (1 << (B_W - 1)) - 1
    if extreme:
        return [
            [rng.choice((lo, hi)) for _ in range(cols)] for _ in range(rows)
        ]

    return [[rng.randint(lo, hi) for _ in range(cols)] for _ in range(rows)]


def random_vector(rng, cols, extreme=False):
    lo, hi = -(1 << (A_W - 1)), (1 << (A_W - 1)) - 1
    if extreme:
        return [rng.choice((lo, hi)) for _ in range(cols)]

    return [rng.randint(lo, hi) for _ in range(cols)]


@cocotb.test()
async def random_jobs(dut):
    """
    Random shapes, a non-zero weight base, every row exact.
    """

    rng = random.Random(int(dut.G_LANES.value) * 10 + int(dut.G_X_LAT.value))
    await reset(dut)

    jobs = ((3, 24, 0), (128, 24, 64), (17, 128, 8), (5, 1, 0))

    for rows, cols, base in jobs:
        w = random_matrix(rng, rows, cols)
        x = random_vector(rng, cols)
        await load_weights(dut, w, base)
        await load_x(dut, x)
        got = await run_job(dut, rows, cols, base)
        assert got == matvec(w, x), f"{rows}x{cols} at {base}"


@cocotb.test()
async def extremes_and_swap(dut):
    """
    Full-scale operands, then new weights swapped in between passes.
    """

    rng = random.Random(7)
    await reset(dut)
    rows, cols = 20, 128
    w = random_matrix(rng, rows, cols, extreme=True)
    x = random_vector(rng, cols, extreme=True)
    await load_weights(dut, w, 0)
    await load_x(dut, x)
    assert await run_job(dut, rows, cols, 0) == matvec(w, x)
    gen = int(dut.gen_o.value)

    # Fill the idle bank and commit: the next pass uses it.
    w2 = random_matrix(rng, rows, cols)
    await load_weights(dut, w2, 0)
    assert await run_job(dut, rows, cols, 0) == matvec(w2, x)
    assert int(dut.gen_o.value) == gen + 1


SOURCES = [
    *common.GLOBAL,
    *common.MATRIX_ENGINE,
    common.ROOT / "tb/matrix_engine/mac_core_tw.vhd",
]


@pytest.mark.parametrize("lanes", [1, 4, 16])
@pytest.mark.parametrize("x_lat", [0, 2])
def test_mac_core(lanes, x_lat):
    common.run(
        "mac_core_tw",
        "test_mac_core",
        SOURCES,
        Path(__file__).parent,
        parameters={"G_LANES": lanes, "G_X_LAT": x_lat, "DEPTH": DEPTH},
        build_name=f"mac_core_l{lanes}_x{x_lat}",
    )
