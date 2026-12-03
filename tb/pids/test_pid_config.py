"""
The PandA PID blocks' descriptions from the raw VHDL.

Author: richard.cunningham@diamond.ac.uk
"""

from __future__ import annotations

import configparser
import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
CONSTS = ROOT / "src/pids/pid/pid_consts.vhd"
BLOCKS = {
    "servo_pid": ROOT / "configs/servo_pid.block.ini",
    "servo_ff": ROOT / "configs/servo_ff.block.ini",
}
# Ports the PandA framework drives itself rather than a field.
FRAMEWORK_PORTS = {"clk_i"}
# PandA field types read by a block, and those it drives.
INPUTS = ("bit_mux", "pos_mux", "param")
OUTPUTS = ("bit_out", "pos_out")
# Fraction bits that are conversions or bus formats, not parameter fields.
NOT_FIELDS = {"POS_FRAC", "DES_FRAC", "FF_BUS_FRAC"}


def block(name: str) -> configparser.ConfigParser:
    parser = configparser.ConfigParser(delimiters=(":",))
    parser.read_string(BLOCKS[name].read_text())

    return parser


def fracs() -> dict[str, int]:
    text = CONSTS.read_text()

    return {
        name: int(value)
        for name, value in re.findall(
            r"constant PID_(\w+_FRAC) : natural := (\d+);", text
        )
    }


def port_name(field: str, kind: str) -> str:
    """A field's port, as the original PandA PID names them."""

    name = field.lower()
    if kind.startswith("param"):
        return name
    if kind in OUTPUTS:
        return f"{name}_o"

    return f"{name}_i"


@pytest.mark.parametrize("name", BLOCKS)
def test_scales_match_the_formats(name):
    parsed, known = block(name), fracs()
    scaled = [s for s in parsed.sections() if "scale" in parsed[s]]

    assert scaled, "No scaled fields"

    for field in scaled:
        frac = field.removesuffix("_I") + "_FRAC"
        assert frac in known, f"{field} has no PID_{frac}"
        scale = float(parsed[field]["scale"])
        assert scale == 2.0 ** -known[frac], f"{field}: {scale}"


def test_every_input_frac_has_a_field():
    parsed = block("servo_pid")

    for frac in set(fracs()) - NOT_FIELDS:
        field = frac.removesuffix("_FRAC") + "_I"
        assert field in parsed, f"PID_{frac} has no {field} field"


@pytest.mark.parametrize("name", BLOCKS)
def test_fields_and_ports_agree(name):
    parsed = block(name)
    vhdl = (ROOT / f"src/pids/pid/{name}.vhd").read_text()
    entity = vhdl.split(f"end entity {name};")[0]
    ports = set(re.findall(r"^\s+(\w+_[io])\s*:", entity, re.M))
    fields = {
        port_name(s, parsed[s]["type"]): s
        for s in parsed.sections()
        if s != "." and parsed[s]["type"].split()[0] in (*INPUTS, *OUTPUTS)
    }

    assert parsed["."]["entity"] == name
    missing = sorted(set(fields) - ports)
    assert not missing, f"Fields without ports: {missing}"
    unused = sorted(ports - set(fields) - FRAMEWORK_PORTS)
    assert not unused, f"Ports without fields: {unused}"
