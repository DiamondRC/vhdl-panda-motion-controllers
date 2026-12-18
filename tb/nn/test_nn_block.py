"""
The PandA NN block: its description against its entity, and its counts
interface against a reference controller fed the same samples in nm.

Each tick, nn_block gets encoder counts on 32-bit bus words; the reference
nn_controller gets the same samples converted in Python by the rule the
block claims (counts x round(0.256 * 2^15), rounded half away to Q.10 nm),
ticked the conversion latency later. Equal DAC words tick for tick prove
the block's conversion, timing and plumbing. The positions come from the
exported closed-loop vectors (nn_motion_control export-fpga), moved into
counts about a rest position that is not zero.
"""

from __future__ import annotations

import configparser
import os
import re
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge, with_timeout

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cocotb_common as common  # noqa: E402

ROOT = common.ROOT
CLK_NS = common.CLK_NS
AXES = 3
POS_W, CMD_W, DAC_W = 42, 24, 16
POS_FRAC, CMD_FRAC = 10, 8
PV_SCALE = round(0.256 * 2**15)  # 8389, as cond_consts.pv_scale
FRAC_DIFF = 15 - POS_FRAC
CONV_LATENCY = 3
SERVO_HZ = 10_000
TICK_BUDGET = common.BOARD.clk_hz // SERVO_HZ
# Enabled ticks replayed (each runs the network twice: block and reference).
TICKS = int(os.environ.get("NN_BLOCK_TICKS", "40"))
REST = [123_456, -78_901, 2_345]  # encoder counts
VECTOR_DIR = Path(
    os.environ.get("NN_VECTOR_DIR", Path(__file__).parent / "vectors")
)
INI = ROOT / "configs/nn.block.ini"
VHDL = ROOT / "src/nn/nn_block.vhd"


def to_nm(counts: int) -> int:
    """
    Counts to Q.POS_FRAC nm, rounded half away, as nm_conversion does.
    """

    prod = counts * PV_SCALE
    half = 1 << (FRAC_DIFF - 1)
    if prod >= 0:
        return (prod + half) >> FRAC_DIFF
    return -((-prod + half) >> FRAC_DIFF)


def to_counts(nm_q10: int, rest: int) -> int:
    """
    A network-frame position (Q.10 nm) as an absolute encoder reading.
    """

    return rest + round(nm_q10 / 2**POS_FRAC / 0.256)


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


def port_name(field: str, kind: str) -> str:
    """
    The entity port the generated PandA wrapper connects a field to.
    """

    if kind.split()[0] in ("bit_mux", "pos_mux"):
        return f"{field}_i".lower()
    if kind.split()[0] in ("bit_out", "pos_out"):
        return f"{field}_o".lower()
    return field.lower()


def test_fields_and_ports_agree():
    parser = configparser.ConfigParser(delimiters=(":",))
    parser.read_string(INI.read_text())
    entity = VHDL.read_text().split("end entity nn_block;")[0]
    ports = {p.lower() for p in re.findall(r"^\s+(\w+)\s*:\s*(?:in|out)\b", entity, re.M)}
    fields = {
        port_name(s, parser[s]["type"]): s for s in parser.sections() if s != "."
    }

    assert parser["."]["entity"] == "nn_block"
    assert not sorted(set(fields) - ports), "Fields without ports"
    assert not sorted(ports - set(fields) - {"clk_i"}), "Ports without fields"


async def tick(dut, counts_pos, counts_ref, enable: bool) -> None:
    """
    One servo tick on both: the block takes counts and delays its own tick
    by the conversion latency; the reference takes nm that much later.
    """

    dut.pos_i.value = pack(counts_pos, 32)
    dut.ref_i.value = pack(counts_ref, 32)
    dut.ref_pos_i.value = pack([to_nm(c) for c in counts_pos], POS_W)
    dut.ref_ref_i.value = pack([to_nm(c) for c in counts_ref], POS_W)
    dut.enable_i.value = int(enable)
    dut.tick_i.value = 1
    await RisingEdge(dut.clk_i)
    dut.tick_i.value = 0
    await ClockCycles(dut.clk_i, CONV_LATENCY - 1)
    dut.ref_tick_i.value = 1
    await RisingEdge(dut.clk_i)
    dut.ref_tick_i.value = 0
    if not enable:
        await ClockCycles(dut.clk_i, 4)
        return
    budget = TICK_BUDGET * CLK_NS
    await with_timeout(RisingEdge(dut.ref_valid_o), budget, "ns")
    await ClockCycles(dut.clk_i, 2)
    await ReadOnly()


def start(dut) -> None:
    cocotb.start_soon(Clock(dut.clk_i, CLK_NS, unit="ns").start())
    for name in ("tick_i", "ref_tick_i", "enable_i", "pos_i", "ref_i", "held_i",
                 "ref_pos_i", "ref_ref_i", "ref_held_i"):
        getattr(dut, name).value = 0
    dut.rest_i.value = pack(REST, 32)
    dut.ref_rest_i.value = pack([to_nm(r) for r in REST], POS_W)


@cocotb.test()
async def counts_interface_matches_the_reference(dut):
    start(dut)
    path = sorted(VECTOR_DIR.glob("*.txt"))[0]
    head, ticks = read_vectors(path)
    await RisingEdge(dut.clk_i)
    dut.init_i.value = 1
    await ClockCycles(dut.clk_i, 4)
    dut.init_i.value = 0

    held = [c >> CMD_FRAC for c in head[6:9]]  # whole DAC counts
    dut.held_i.value = pack(held, 32)
    dut.ref_held_i.value = pack([h << CMD_FRAC for h in held], CMD_W)
    pos = [to_counts(v, r) for v, r in zip(head[0:3], REST, strict=True)]
    ref = [to_counts(v, r) for v, r in zip(head[3:6], REST, strict=True)]
    await tick(dut, pos, ref, enable=False)
    assert unpack(int(dut.out_o.value), 32) == held

    for n, t in enumerate(ticks[:TICKS]):
        await RisingEdge(dut.clk_i)
        pos = [to_counts(v, r) for v, r in zip(t[0:3], REST, strict=True)]
        ref = [to_counts(v, r) for v, r in zip(t[3:6], REST, strict=True)]
        await tick(dut, pos, ref, enable=True)
        block = unpack(int(dut.out_o.value), 32)
        reference = unpack(int(dut.ref_dac_o.value), DAC_W)
        assert block == reference, f"tick {n}: block {block}, reference {reference}"
    assert int(dut.status_o.value) & 0b110 == 0, "Error or overrun latched"
    cocotb.log.info(f"{path.name}: {TICKS} ticks equal through the counts interface")


@cocotb.test()
async def init_zeroes_the_outputs(dut):
    start(dut)
    await RisingEdge(dut.clk_i)
    dut.init_i.value = 1
    await ClockCycles(dut.clk_i, 4)
    dut.init_i.value = 0
    dut.held_i.value = pack([300, -200, 100], 32)
    await tick(dut, REST, REST, enable=False)
    assert unpack(int(dut.out_o.value), 32) == [300, -200, 100]

    await RisingEdge(dut.clk_i)
    dut.init_i.value = 1
    await RisingEdge(dut.clk_i)
    await ReadOnly()
    assert unpack(int(dut.out_o.value), 32) == [0, 0, 0]


def test_nn_block():
    common.run(
        "nn_block_tw",
        "test_nn_block",
        [
            *common.GLOBAL,
            *common.MATRIX_ENGINE,
            ROOT / "src/conditioning/cond_consts.vhd",
            ROOT / "src/conditioning/nm_conversion.vhd",
            *common.NN,
            ROOT / "src/nn/nn_paths.vhd",
            ROOT / "src/nn/nn_block.vhd",
            ROOT / "tb/nn/nn_block_tw.vhd",
        ],
        Path(__file__).parent,
        parameters={"MEM_DIR": f"{common.NN_GENERATED}/"},
    )
