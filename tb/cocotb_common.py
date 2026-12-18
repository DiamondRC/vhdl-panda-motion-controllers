"""
Build and run cocotb tests against this repository's VHDL with GHDL.

Author: richard.cunningham@diamond.ac.uk

The board is PANDA_BOARD (default panda1): its src/boards/<board> sources
build every design, and its clock and DSP widths are read from its
panda_consts. The Xilinx DSP primitives are replaced by the simulation-only
models in tb/sim_models/unisim, analysed into library 'unisim' first.
"""

from __future__ import annotations

import os
import re
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

from cocotb_tools.runner import get_runner

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_BOARD = "panda1"
NS_PER_S = 1_000_000_000


@dataclass(frozen=True)
class Board:
    """The facts of a board that tests need, from its panda_consts."""

    name: str
    clk_hz: int
    dsp_coeff_w: int
    dsp_data_w: int

    @property
    def clk_ns(self) -> float:
        return NS_PER_S / self.clk_hz


def read_board(name: str) -> Board:
    path = ROOT / "src/boards" / name / "panda_consts.vhd"
    if not path.is_file():
        raise ValueError(f"No board {name!r}: {path} does not exist")
    text = path.read_text()

    def constant(key: str) -> int:
        found = re.search(rf"constant {key} : \w+ := ([\d_]+);", text)
        if not found:
            raise ValueError(f"{key} not in {path}")

        return int(found.group(1).replace("_", ""))

    return Board(
        name=name,
        clk_hz=constant("MASTER_CLK_HZ"),
        dsp_coeff_w=constant("DSP_COEFF_W"),
        dsp_data_w=constant("DSP_DATA_W"),
    )


BOARD = read_board(os.environ.get("PANDA_BOARD", DEFAULT_BOARD))
BOARD_DIR = ROOT / "src/boards" / BOARD.name
CLK_NS = BOARD.clk_ns
SIM_MODELS = [
    ROOT / "tb/sim_models/unisim/vcomponents.vhd",
    ROOT / "tb/sim_models/unisim/dsp48e1.vhd",
    ROOT / "tb/sim_models/unisim/dsp48e2.vhd",
]
# Packages and blocks every design here builds on, in dependency order.
GLOBAL = [
    BOARD_DIR / "panda_consts.vhd",
    ROOT / "src/global/global_subtypes.vhd",
    ROOT / "src/global/num_utils.vhd",
    ROOT / "src/global/fp_utils.vhd",
    ROOT / "src/global/cost_utils.vhd",
    BOARD_DIR / "panda_dsp.vhd",
]
MATRIX_ENGINE = [
    ROOT / "src/matrix_engine/matrix_consts.vhd",
    ROOT / "src/matrix_engine/mac_utils.vhd",
    ROOT / "src/matrix_engine/bram_store.vhd",
    ROOT / "src/matrix_engine/bram_buffer.vhd",
    ROOT / "src/matrix_engine/mac_lane.vhd",
    ROOT / "src/matrix_engine/mac_core.vhd",
]
# The neural-network controller, its generated constants first.
NN_GENERATED = Path(os.environ.get("NN_GENERATED", ROOT / "src/nn/generated"))
# The PID core, its feedforward socket and timing, and what they build on
# beyond GLOBAL and MATRIX_ENGINE.
PID = [
    ROOT / "src/global/seq_divider.vhd",
    *(
        ROOT / "src/pids/pid" / f"{name}.vhd"
        for name in (
            "pid_types",
            "pid_formats",
            "pid_ff_types",
            "pid_timing",
            "pid_core",
            "pid_ff",
        )
    ),
]
NN = [
    ROOT / "src/lqr/export_status_reg.vhd",
    *(
        ROOT / "src/nn" / f"{name}.vhd"
        for name in ("nn_report", "nn_act_types")
    ),
    NN_GENERATED / "nn_consts.vhd",
    *(
        ROOT / "src/nn" / f"{name}.vhd"
        for name in (
            "nn_types",
            "nn_scale_pipe",
            "nn_pwl",
            "nn_features",
            "nn_error_memory",
            "nn_history",
            "nn_normalise",
            "nn_dense",
            "nn_relu",
            "nn_activation",
            "nn_mlp",
            "nn_denormalise",
            "nn_network",
            "nn_output",
            "nn_weight_loader",
            "nn_controller",
        )
    ),
]
GHDL_ARGS = ["--std=08", "-frelaxed"]


def run(
    toplevel: str,
    test_module: str,
    sources: Sequence[Path],
    test_dir: Path,
    parameters: dict | None = None,
    build_name: str | None = None,
    extra_env: dict | None = None,
    library: str = "top",
) -> None:
    """
    Analyse 'sources' (after the unisim model) into 'library' and run
    'test_module' (in 'test_dir') against 'toplevel' with its generics set
    from 'parameters'.
    """

    build_dir = (
        ROOT / "build" / "cocotb" / BOARD.name / (build_name or toplevel)
    )
    runner = get_runner("ghdl")
    runner.build(
        sources=SIM_MODELS,
        hdl_library="unisim",
        build_dir=build_dir,
        build_args=GHDL_ARGS,
    )
    runner.build(
        sources=list(sources),
        hdl_library=library,
        hdl_toplevel=toplevel,
        build_dir=build_dir,
        build_args=GHDL_ARGS,
        always=True,
    )
    # GHDL's GCC back end runs the executable it built,
    # so the test runs in the build directory and finds its module on the path.
    path = os.pathsep.join(
        [
            str(test_dir),
            str(Path(__file__).parent),
            os.environ.get("PYTHONPATH", ""),
        ]
    )
    runner.test(
        hdl_toplevel=toplevel,
        hdl_toplevel_library=library,
        test_module=test_module,
        test_dir=build_dir,
        build_dir=build_dir,
        extra_env={"PYTHONPATH": path, **(extra_env or {})},
        parameters=parameters or {},
        test_args=GHDL_ARGS,
        plusargs=["--ieee-asserts=disable"],
    )


def config_dir(name: str) -> Path:
    """A build-side directory for one test's generated wrapper and files."""

    path = ROOT / "build" / "cocotb" / "generated" / name
    path.mkdir(parents=True, exist_ok=True)

    return path


def vhdl_ints(values) -> str:
    """An integer_vector aggregate, single elements named."""

    values = [int(v) for v in values]
    if len(values) == 1:
        return f"(0 => {values[0]})"

    return "(" + ", ".join(str(v) for v in values) + ")"


def write_mem(path: Path, words, bits: int) -> None:
    """One two's-complement hex word per line, as bram_store reads it."""

    digits = (bits + 3) // 4
    mask = (1 << bits) - 1
    path.write_text("\n".join(f"{w & mask:0{digits}x}" for w in words) + "\n")


def round_shift(x: int, shift: int, mode: str = "HALF_AWAY") -> int:
    """'x / 2^shift' rounded as fp_utils rounds."""

    if shift == 0:
        return x
    if mode == "HALF_AWAY":
        half = 1 << (shift - 1)

        return (x + half) >> shift if x >= 0 else -((half - x) >> shift)
    floor = x >> shift
    rem = x - (floor << shift)
    half = 1 << (shift - 1)

    return floor + (rem > half or (rem == half and floor & 1))


def saturate(x: int, bits: int) -> int:
    top = (1 << (bits - 1)) - 1

    return max(-top - 1, min(top, x))


def signed_of(word: int, bits: int) -> int:
    return word - (1 << bits) if word >> (bits - 1) & 1 else word


def unflatten(word: int, n: int, bits: int) -> list[int]:
    """n signed fields of a flattened vector, element 0 least significant."""

    return [
        signed_of(word >> (k * bits) & ((1 << bits) - 1), bits)
        for k in range(n)
    ]


def flatten(values, bits: int) -> int:
    word = 0

    for k, v in enumerate(values):
        word |= (int(v) & ((1 << bits) - 1)) << (k * bits)

    return word


def mlp_lane_banks(
    lanes: int, weights: list
) -> tuple[list[list[int]], list[int], int]:
    """Each lane's bank, each layer's base, the bank depth (a power of 2)."""

    banks: list[list[int]] = [[] for _ in range(lanes)]
    bases = []
    base = 0

    for w in weights:
        rows, cols = len(w), len(w[0])
        groups = -(-rows // lanes)
        bases.append(base)

        for lane in range(lanes):
            for g in range(groups):
                r = g * lanes + lane
                banks[lane].extend(w[r] if r < rows else [0] * cols)
        base += groups * cols
    depth = 1 << max(1, (base - 1).bit_length())

    return banks, bases, depth


def mlp_forward(
    cfg: dict, weights, biases, x: list[int], out_w: int
) -> list[int]:
    """
    nn_mlp's layers: hidden layers saturate to their 'out_w', the last to
    'out_w', each passed through its activation.
    """

    for k, (w, b) in enumerate(zip(weights, biases, strict=True)):
        last = k == len(weights) - 1
        out = []

        for row, bias in zip(w, b, strict=True):
            acc = sum(a * v for a, v in zip(row, x, strict=True)) + bias
            y = round_shift(acc * cfg["mult"][k], cfg["shift"][k], cfg["round"])
            y = saturate(y, out_w if last else cfg["out_w"][k])
            if cfg["acts"][k] == "ACT_RELU":
                y = max(0, y)
            out.append(y)
        x = out

    return x
