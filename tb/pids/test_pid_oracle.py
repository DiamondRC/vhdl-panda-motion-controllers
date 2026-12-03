"""
cocotb test of the frozen Brett's PID.

Each seed runs segments of random parameters under random trajectories
(pid_stimulus.py), with init_i pulsed between some ticks and asserts
that every path the model counts (the integral gate both ways, its clamp and
the output clamp on both sides, the direction toggle, a wrapped error, negative
rounding) was exercised.

Inputs and parameters change only between ticks: after a tick's output is
out and at least POSITION_HOLD cycles before the next trigger.

Author: richard.cunningham@diamond.ac.uk
"""

from __future__ import annotations

import os
import random
import sys
from pathlib import Path

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import cocotb_common as common  # noqa: E402
import pid_model as model  # noqa: E402
from pid_stimulus import quiet_params, random_params, trajectory  # noqa: E402

CLK_NS = common.CLK_NS
SEEDS = (1, 2, 3, 4)
TICKS = 1500
SEGMENT_TICKS = (10, 60)
# Edges from the trigger's sampling edge until the output is registered.
WORK_EDGES = 10
# Cycles the position must be held before a trigger (its two-stage pipeline).
POSITION_HOLD = 3
PERIOD = (WORK_EDGES + POSITION_HOLD + 3, 40)
INIT_CHANCE = 0.01
# Every this many segments has realistic, unsaturated parameters.
QUIET_EVERY = 4
REQUIRED = (
    "gate open",
    "gate closed",
    "integral clamp high",
    "integral clamp low",
    "output clamp high",
    "output clamp low",
    "output toggled",
    "output toggle clamped",
    "error limited",
    "negative rounding",
)


def drive_params(dut, p: model.Params) -> None:
    for name, value in vars(p).items():
        getattr(dut, f"{name}_i").value = value & 0xFFFFFFFF


async def pulse_init(dut) -> None:
    dut.init_i.value = 1
    await ClockCycles(dut.clk_i, 2)
    dut.init_i.value = 0


async def run_tick(dut) -> int:
    """
    Wait for the next trigger, then return the tick's registered output.
    """

    while True:
        await FallingEdge(dut.clk_i)
        if int(dut.trigger.value):
            break
    await RisingEdge(dut.clk_i)
    await ClockCycles(dut.clk_i, WORK_EDGES + 1)

    return dut.real_output_o.value.to_signed()


@cocotb.test()
async def oracle_ticks(dut):
    seed = int(os.environ["PID_SEED"])
    rng = random.Random(seed)
    cocotb.start_soon(Clock(dut.clk_i, CLK_NS, unit="ns").start())
    pid = model.Pid()
    dut.pid_period_i.value = rng.randint(*PERIOD)
    params = random_params(rng)
    drive_params(dut, params)
    dut.real_input_i.value = 0
    dut.setpoint_i.value = 0
    await pulse_init(dut)
    ticks = 0

    segments = 0

    while ticks < TICKS:
        quiet = segments % QUIET_EVERY == 0
        params = quiet_params(rng) if quiet else random_params(rng)
        segments += 1
        segment = trajectory(rng, rng.randint(*SEGMENT_TICKS))

        for pos, sp in segment:
            drive_params(dut, params)
            dut.real_input_i.value = pos & 0xFFFFFFFF
            dut.setpoint_i.value = sp & 0xFFFFFFFF
            got = await run_tick(dut)
            want = pid.tick(pos, sp, params)
            assert got == want, (
                f"seed {seed} tick {ticks}: {got} != {want}, {params}, "
                f"position {pos}, setpoint {sp}"
            )
            ticks += 1
            if rng.random() < INIT_CHANCE:
                await pulse_init(dut)
                pid.reset()

    missing = [name for name in REQUIRED if name not in pid.coverage.counts]
    cocotb.log.info("Coverage: %s", pid.coverage.counts)
    assert not missing, f"Paths never exercised: {missing}"


@pytest.mark.parametrize("seed", SEEDS)
def test_pid_oracle(seed):
    reference = Path(__file__).parent / "reference"
    common.run(
        "brett_pid",
        "test_pid_oracle",
        [reference / "constants.vhd", reference / "brett_pid.vhd"],
        Path(__file__).parent,
        build_name=f"pid_oracle_{seed}",
        extra_env={"PID_SEED": str(seed)},
        library="pid_ref",
    )
