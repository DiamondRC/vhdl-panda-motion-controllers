"""
cocotb replay of the neural-network controller against the integer model.

Author: richard.cunningham@diamond.ac.uk

Each vector file (written by nn_motion_control export-fpga) is a closed-loop
run of the bit-exact integer model on the plant under measured noise: the
deployed controller's, and one with an input history (nn_history).
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge, with_timeout
from cocotb.utils import get_sim_time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cocotb_common as common  # noqa: E402

CLK_NS = common.CLK_NS
AXES = 3
POS_W, CMD_W, DAC_W = 42, 24, 16
# A tick must finish well inside the 10 kHz servo period (12 500 cycles).
# The servo rate the network was trained at, and so the cycles per tick.
SERVO_HZ = 10_000
TICK_BUDGET = common.BOARD.clk_hz // SERVO_HZ
CMD_FRAC = 8
# Enabled ticks before the kill, and ticks held in init.
KILL_TICKS = 5
VECTOR_DIR = Path(
    os.environ.get("NN_VECTOR_DIR", Path(__file__).parent / "vectors")
)


def pack(values: list[int], width: int) -> int:
    word = 0

    for i, v in enumerate(values):
        word |= (v & ((1 << width) - 1)) << (i * width)

    return word


def unpack(word: int, width: int) -> list[int]:
    out = []

    for i in range(AXES):
        v = word >> (i * width) & ((1 << width) - 1)
        out.append(v - (1 << width) if v >> (width - 1) & 1 else v)

    return out


def read_vectors(path: Path) -> tuple[list[int], list[list[int]]]:
    rows = [
        [int(v) for v in line.split()]
        for line in path.read_text().splitlines()
        if line and not line.startswith("#")
    ]

    return rows[0], rows[1:]


async def tick(dut, pos, ref, enable: bool) -> int:
    """
    One servo tick. Returns the cycles to valid_o (0 when disabled).
    """

    dut.pos_i.value = pack(pos, POS_W)
    dut.ref_i.value = pack(ref, POS_W)
    dut.enable_i.value = int(enable)
    dut.tick_i.value = 1
    await RisingEdge(dut.clk_i)
    dut.tick_i.value = 0
    if not enable:
        await ClockCycles(dut.clk_i, 2)

        return 0

    start = get_sim_time("ns")
    await with_timeout(RisingEdge(dut.valid_o), TICK_BUDGET * CLK_NS, "ns")
    await ReadOnly()

    return round((get_sim_time("ns") - start) / CLK_NS)


async def replay(dut, path: Path) -> int:
    head, ticks = read_vectors(path)
    # Leave the previous file's read-only phase before driving.
    await RisingEdge(dut.clk_i)
    dut.init_i.value = 1
    await ClockCycles(dut.clk_i, 2)
    dut.init_i.value = 0
    dut.held_i.value = pack(head[6:9], CMD_W)
    await tick(dut, head[0:3], head[3:6], enable=False)
    worst = 0

    for n, t in enumerate(ticks):
        await RisingEdge(dut.clk_i)
        cycles = await tick(dut, t[0:3], t[3:6], enable=True)
        worst = max(worst, cycles)
        command = unpack(int(dut.command_o.value), CMD_W)
        dac = unpack(int(dut.dac_o.value), DAC_W)
        assert command == t[6:9] and dac == t[9:12], (
            f"{path.name} tick {n}: command {command} dac {dac}, expected "
            f"{t[6:9]} {t[9:12]}"
        )
    assert int(dut.status_o.value) & 0b110 == 0, "Error or overrun latched"
    reported = int(dut.tick_cycles_o.value)
    assert worst == reported, f"{worst} cycles per tick, reported {reported}"

    return worst


@cocotb.test()
async def replay_vectors(dut):
    cocotb.start_soon(Clock(dut.clk_i, CLK_NS, unit="ns").start())
    for name in ("tick_i", "enable_i", "pos_i", "ref_i", "rest_i", "held_i"):
        getattr(dut, name).value = 0
    files = sorted(VECTOR_DIR.glob("*.txt"))
    assert files, f"No vector files in {VECTOR_DIR}"

    for path in files:
        worst = await replay(dut, path)
        cocotb.log.info(f"{path.name}: bit-exact, worst {worst} cycles/tick")


@cocotb.test()
async def init_is_a_kill_switch(dut):
    """
    init_i zeroes the command and DAC at once, overruling held_i.
    """

    cocotb.start_soon(Clock(dut.clk_i, CLK_NS, unit="ns").start())
    for name in ("tick_i", "enable_i", "pos_i", "ref_i", "rest_i", "held_i"):
        getattr(dut, name).value = 0
    path = sorted(VECTOR_DIR.glob("*.txt"))[0]
    head, ticks = read_vectors(path)
    await RisingEdge(dut.clk_i)
    dut.init_i.value = 1
    await ClockCycles(dut.clk_i, 2)
    dut.init_i.value = 0

    # Take over as recorded, so the enabled ticks match the vectors.
    dut.held_i.value = pack(head[6:9], CMD_W)
    await tick(dut, head[0:3], head[3:6], enable=False)

    for t in ticks[:KILL_TICKS]:
        await RisingEdge(dut.clk_i)
        await tick(dut, t[0:3], t[3:6], enable=True)
    assert unpack(int(dut.dac_o.value), DAC_W) == ticks[KILL_TICKS - 1][9:12]

    # Kill: zero on the next edge and while held, whatever held_i says.
    held = [300, -200, 100]
    await RisingEdge(dut.clk_i)
    dut.held_i.value = pack([h << CMD_FRAC for h in held], CMD_W)
    dut.init_i.value = 1
    await RisingEdge(dut.clk_i)
    await ReadOnly()
    assert unpack(int(dut.dac_o.value), DAC_W) == [0] * AXES
    assert unpack(int(dut.command_o.value), CMD_W) == [0] * AXES
    await RisingEdge(dut.clk_i)
    dut.tick_i.value = 1
    dut.enable_i.value = 1
    await ClockCycles(dut.clk_i, KILL_TICKS)
    dut.tick_i.value = 0
    await ReadOnly()
    assert unpack(int(dut.dac_o.value), DAC_W) == [0] * AXES

    # Released: a disabled tick holds held_i, an enabled one resumes.
    await RisingEdge(dut.clk_i)
    dut.init_i.value = 0
    await tick(dut, head[0:3], head[3:6], enable=False)
    assert unpack(int(dut.dac_o.value), DAC_W) == held
    await RisingEdge(dut.clk_i)
    await tick(dut, ticks[0][0:3], ticks[0][3:6], enable=True)
    assert int(dut.status_o.value) & 0b110 == 0


# A controller with an input history: nonzero history weights on the
# deployed v13t weights, its vectors written by export-fpga.
HISTORY = Path(__file__).parent / "fixtures/history"


def _run(generated: Path, vectors: Path, build_name: str) -> None:
    sources = [
        generated / "nn_consts.vhd" if p.name == "nn_consts.vhd" else p
        for p in common.NN
    ]
    common.run(
        "nn_controller_tw",
        "test_nn_controller",
        [
            *common.GLOBAL,
            *common.MATRIX_ENGINE,
            *sources,
            common.ROOT / "tb/nn/nn_controller_tw.vhd",
        ],
        Path(__file__).parent,
        parameters={"MEM_DIR": f"{generated}/"},
        build_name=build_name,
        extra_env={"NN_VECTOR_DIR": str(vectors)},
    )


def test_nn_controller():
    _run(common.NN_GENERATED, VECTOR_DIR, "nn_controller")


def test_nn_controller_history():
    _run(HISTORY / "hdl", HISTORY / "vectors", "nn_controller_history")
