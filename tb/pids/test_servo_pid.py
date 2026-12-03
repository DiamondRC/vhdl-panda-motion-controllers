"""
cocotb test of the PandA block servo_pid through its 32-bit fields,
built from pid_consts with each feedforward (none, the deltabot's inside,
and an external servo_ff feeding it over the position and bit buses),
against the PID model.

Author: richard.cunningham@diamond.ac.uk
"""

from __future__ import annotations

import os
import random
import re
import sys
from pathlib import Path

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge
from cocotb.utils import get_sim_time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import cocotb_common as common  # noqa: E402
import pid_model as model  # noqa: E402
from pid_stimulus import quiet_params, random_params, trajectory  # noqa: E402

CLK_NS = common.CLK_NS
TICKS = 600
SEGMENT_TICKS = (10, 60)
QUIET_EVERY = 3
HELD_CHANCE = 0.3
MEASURED_CHANCE = 0.5
TICK_GAP = (0, 120)
TIMEOUT_CYCLES = 10_000
WORD = 0xFFFFFFFF
PORT_W = model.PORT_W
DAC_MAX = (1 << 15) - 1
PACKAGE = common.ROOT / "src/pids/pid/pid_consts.vhd"
KINDS = ("FF_NONE", "FF_DELTABOT", "FF_EXTERNAL")
FIELDS = (
    "kp",
    "kv",
    "ki",
    "kd",
    "kvff",
    "kaff",
    "kpff0",
    "kpff1",
    "dt",
    "dt_inv",
    "max_integral",
    "max_output",
    "dir_toggle",
    "do_vel_diff",
)
# servo_ff's fields, which a chain shares with servo_pid.
FF_FIELDS = ("kvff", "kaff", "kpff0", "kpff1", "dt", "dt_inv", "dt_source")


def package(text: str) -> tuple[model.Formats, str, str, int]:
    """
    A pid_consts' formats, rounding, gate and bus fraction bits.
    """

    found = dict(re.findall(r"constant PID_(\w+) : \w+ := (\w+);", text))
    fields = {
        name: int(found[name.upper()])
        for name in vars(model.Formats())
        if name.upper() in found
    }

    return (
        model.Formats(**fields),
        found["ROUNDING"],
        found["INTEGRAL_GATE"].removeprefix("GATE_").lower(),
        int(found["FF_BUS_FRAC"]),
    )


def variant(kind: str) -> str:
    """
    pid_consts built with the feedforward 'kind'.
    """

    return re.sub(
        r"(constant PID_FEEDFORWARD : pid_ff_kind := )\w+;",
        rf"\g<1>{kind};",
        PACKAGE.read_text(),
    )


def chain() -> str:
    """
    servo_ff feeding a servo_pid built FF_EXTERNAL, sharing its fields.
    """

    shared = [
        f"        {name}_i : in std_logic_vector({PORT_W - 1} downto 0);"
        for name in (
            "position",
            "setpoint",
            "held",
            *FIELDS,
            "dt_source",
        )
    ]
    pid_map = [
        f"            {name}_i => {name}_i,"
        for name in ("position", "setpoint", "held", *FIELDS, "dt_source")
    ]
    ff_map = [f"            {name}_i => {name}_i," for name in FF_FIELDS]

    return f"""
library ieee;
use ieee.std_logic_1164.all;

entity servo_chain is
    port (
        clk_i, init_i, tick_i, enable_i : in std_logic;
{chr(10).join(shared)}
        output_o : out std_logic_vector({PORT_W - 1} downto 0);
        valid_o, overrun_o : out std_logic
    );
end entity;

architecture rtl of servo_chain is
    signal ff : std_logic_vector({PORT_W - 1} downto 0);
    signal ff_valid : std_logic;
begin
    u_ff : entity work.servo_ff
        port map (
            clk_i => clk_i,
            init_i => init_i,
            tick_i => tick_i,
            setpoint_i => setpoint_i,
{chr(10).join(ff_map)}
            ff_o => ff,
            ff_valid_o => ff_valid
        );

    u_pid : entity work.servo_pid
        port map (
            clk_i => clk_i,
            init_i => init_i,
            tick_i => tick_i,
            enable_i => enable_i,
{chr(10).join(pid_map)}
            ff_i => ff,
            ff_valid_i => ff_valid,
            output_o => output_o,
            valid_o => valid_o,
            overrun_o => overrun_o
        );
end architecture;
"""


@cocotb.test()
async def block_ticks(dut):
    kind = os.environ["FF_KIND"]
    formats, rounding, gate, bus_frac = package(variant(kind))
    sum_frac = model.Widths.of(formats).max_frac
    bus_shift = sum_frac - bus_frac
    rng = random.Random(KINDS.index(kind) + 1)
    pid = model.Pid(formats=formats, fixes=model.Fixes.rewrite(rounding, gate))
    ff_model = model.DeltabotFF(formats=formats, rounding=rounding)
    cocotb.start_soon(Clock(dut.clk_i, CLK_NS, unit="ns").start())

    for name in ("tick_i", "init_i", "enable_i"):
        getattr(dut, name).value = 0
    dut.dt_source_i.value = 0
    if kind != "FF_EXTERNAL":
        dut.ff_i.value = 0
        dut.ff_valid_i.value = 0
    dut.init_i.value = 1
    await ClockCycles(dut.clk_i, 2)

    dut.init_i.value = 0
    plan: list = []
    params, held = model.Params(), None
    segments = 0
    last_edge: int | None = None

    for t in range(TICKS):
        if not plan:
            quiet = segments % QUIET_EVERY == 0
            params = quiet_params(rng) if quiet else random_params(rng)
            plan = trajectory(rng, rng.randint(*SEGMENT_TICKS))
            held = None
            if rng.random() < HELD_CHANCE:
                held = rng.randint(-DAC_MAX, DAC_MAX)
            segments += 1
        pos, sp = plan.pop(0)

        for name in FIELDS:
            getattr(dut, f"{name}_i").value = getattr(params, name) & WORD
        measure = rng.random() < MEASURED_CHANCE
        dut.dt_source_i.value = int(measure)
        dut.enable_i.value = int(held is None)
        dut.held_i.value = (held or 0) & WORD
        dut.position_i.value = pos & WORD
        dut.setpoint_i.value = sp & WORD
        await ClockCycles(dut.clk_i, rng.randint(*TICK_GAP))
        await FallingEdge(dut.clk_i)

        dut.tick_i.value = 1
        await RisingEdge(dut.clk_i)

        dut.tick_i.value = 0
        edge = round(get_sim_time("ns") / CLK_NS)

        for _ in range(TIMEOUT_CYCLES):
            await FallingEdge(dut.clk_i)
            if int(dut.valid_o.value):
                break
        else:
            raise AssertionError("The tick did not finish")

        if measure and last_edge is not None:
            params.dt, params.dt_inv = model.measured_timing(
                edge - last_edge, formats, common.BOARD.clk_hz
            )
        last_edge = edge
        ff = 0
        if kind != "FF_NONE":
            ff = ff_model.tick(sp, params.dt_inv, params)
        if kind == "FF_EXTERNAL":
            on_bus = model.saturate(
                model.round_shift(ff, bus_shift, rounding), PORT_W
            )
            ff = on_bus << bus_shift
        want = pid.tick(
            pos, sp, params, enable=held is None, held=held or 0, ff=ff
        )
        got = dut.output_o.value.to_signed()

        assert got == want, f"{kind} tick {t}: {got} != {want}, {params}"
        await RisingEdge(dut.clk_i)

    cocotb.log.info("Coverage: %s", pid.coverage.counts)


@pytest.mark.parametrize("kind", KINDS)
def test_servo_pid(kind):
    out = common.config_dir(f"servo_pid_{kind.lower()}")
    package_file = out / "pid_consts.vhd"
    package_file.write_text(variant(kind))
    sources = [
        *common.GLOBAL,
        *common.MATRIX_ENGINE,
        *common.PID,
        package_file,
        common.ROOT / "src/pids/pid/servo_pid.vhd",
    ]
    toplevel = "servo_pid"
    if kind == "FF_EXTERNAL":
        (out / "servo_chain.vhd").write_text(chain())
        sources += [
            common.ROOT / "src/pids/pid/servo_ff.vhd",
            out / "servo_chain.vhd",
        ]
        toplevel = "servo_chain"
    common.run(
        toplevel,
        "test_servo_pid",
        sources,
        Path(__file__).parent,
        build_name=f"servo_pid_{kind.lower()}",
        extra_env={"FF_KIND": kind},
    )
