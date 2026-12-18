# vhdl-panda-motion-controllers documentation

This repository holds FPGA motion controllers for the PandA box, written in VHDL-2008: a PID with a feedforward socket, a linear-quadratic regulator (LQR) that exports its state to the processor and takes new gains while it runs, and a neural-network (NN) controller. They share a fixed-point library, a DSP-based matrix engine and a common PandA block interface, and each is tested bit for bit against a Python model. They were written for a three-axis flexure stage with 0.256 nm interferometer encoders, run at 10 kHz.

## Start here

| page | read it for |
|---|---|
| [Architecture](architecture.md) | the target hardware, how a controller block fits into PandA, the layers and the source tree |
| [Glossary](glossary.md) | every term used in these pages |

## Foundations

| page | covers |
|---|---|
| [Fixed-point foundations](fixed-point.md) | Q formats, rounding and saturation, board selection, the shared packages, the counts-to-nm conversion and input conditioning |
| [The matrix engine](matrix-engine.md) | wide multiply-accumulate lanes, matrix-vector products from double-buffered block RAM, scheduling and latency |
| [DSP slices and block RAM](dsp-and-bram.md) | why DSP slices are instantiated explicitly, pipeline registers, timing at 125 MHz, resource budgets, the two device families |

## Controllers

| page | covers |
|---|---|
| [The PID family](pid.md) | the rewritten PID (`servo_pid`): control law, formats, integral gate, timing, the feedforward socket and the `SERVO_FF` block. The reference PID and the legacy PIDs |
| [LQR controller](lqr.md) | equation construction, gain storage, the block generator, the state export over the ACP and the processor side |
| [The neural-network controller](nn.md) | from a trained network to VHDL, the per-tick data path, bumpless enable, status registers and run-time weight loading |

## Building and testing

| page | covers |
|---|---|
| [Building PandA images](building-images.md) | block.ini files, apps, the generated top level and register map, Vivado and the root file system, flashing, and adding a new controller |
| [Testing](testing.md) | the GHDL and cocotb suites, the bit-exact oracle approach, mocks and simulation models, and how to add a test |

## Conventions in these pages

- Source files are named by their path from the repository root, for example `src/pids/pid/pid_core.vhd`. Entities, generics, ports, constants and fields are written exactly as in the code.
- Fixed-point formats are written QI.F, with I integer bits including the sign and F fraction bits (see [fixed-point.md](fixed-point.md#q-format-conventions)).
- Clock cycles are of the PandA's 125 MHz FPGA clock (8 ns) unless stated. The servo tick on the stage is 10 kHz, 12,500 cycles.
- Positions from the encoders are in counts of 0.256 nm. Setpoints are in nanometres or counts as each block states. Outputs are in output units, which on the stage are DAC counts.
- Resource figures are either the code's own estimates (printed at elaboration by `cost_utils`) or measured from a Vivado post-route report. Each figure says which.
