# Architecture

This page gives the overall picture: the hardware the controllers run on, how a controller block sits among the PandA's standard blocks, how the source tree is organised, and which shared layers each controller is built from. The pages for each subsystem go into the detail. Terms are defined in the [glossary](glossary.md).

## The target system

The controllers run on a **PandA** (PandABox), an FPGA-based acquisition and control box. Its FPGA is a Xilinx Zynq-7000 (`xc7z030sbg485-1`), which combines two parts on one chip:

- the **programmable logic (PL)**, the FPGA fabric, clocked at 125 MHz, where the controllers run.
- the **processing system (PS)**, two ARM Cortex-A9 cores running Linux and the PandA server, which configures the blocks over a memory-mapped register interface and talks to clients over TCP.

The code also builds for the PandABox 2 (`xczu6cg-ffvc900-1-e`, Zynq UltraScale+). The board is chosen at compile time by which `src/boards/<board>` directory is compiled (see [fixed-point.md](fixed-point.md#board-selection)).

The stage these controllers were written for is a three-axis flexure stage. Each axis has an interferometer encoder that reads position in counts of 0.256 nm, and an actuator driven through an amplifier. A motion controller (an Omron CK3M) sits between the PandA and the amplifiers as a gain-of-one pass-through: it reads each axis's command from the PandA as a serial encoder signal and writes it to that amplifier's DAC (digital-to-analogue converter).

```
               +---------------------------------- PandA PL (125 MHz) ----------------------------------+
               |                                                                                        |
 PS (Linux) <--+--> registers ---> controller block (SERVO_PID / NN / LQR) ---> OUT ---> OUTENC1-3 -----+--> CK3M --> amplifiers
 PandA server  |                      ^        ^           ^                                            |                 |
               |   PGEN1-3 (setpoints)+        |           +-- TICK (CLOCK or DIV)                      |                 v
               |                               +---------- POS <--- INENC1-3 <--------------------------+-- encoders <-- stage
               |   LQR only: state record --> ACP (AXI) --> PS L2 cache / DDR, new gains back as a table |
               +----------------------------------------------------------------------------------------+
```

## How a controller block fits into PandA

PandA's FPGA is built from **blocks**: encoder inputs (INENC), encoder outputs (OUTENC), pattern generators (PGEN), clocks, logic and capture. Every block reads its inputs from two shared buses and writes its outputs back onto them:

- the **position bus**, 32 signals of 32 bits (positions, setpoints, commands).
- the **bit bus**, 128 single-bit signals (clocks, enables, flags).

Each input is a **mux** (multiplexer) whose selection is a register, so the wiring between blocks is changed at run time by software without rebuilding the FPGA. The controllers in this repository are packaged as PandA blocks of the same kind. A block is described by a `.block.ini` file that lists its fields (inputs, outputs and parameters), and the PandABlocks-FPGA framework generates the register decoding and bus wiring around the controller's entity. How that works, and how the image is built, is in [building-images.md](building-images.md).

All three controllers share one interface pattern, with the exceptions noted in the table:

| field | type | role |
|---|---|---|
| `INIT` | bit input | reset: clears the controller's state and forces its output to a safe value |
| `TICK` | bit input | one controller update per rising edge (the servo rate, 10 kHz on the stage). SERVO_PID and NN only: the LQR has no `TICK` and divides the 125 MHz clock itself (`DIV` = 12500 in its generated block) |
| `ENABLE` | bit input | high: the controller drives its output. Low: it outputs `HELD` and tracks it, so that enabling is bumpless (no step). SERVO_PID and NN only |
| position inputs | pos_mux | measured positions in encoder counts and setpoints (in nm or counts, per block) |
| `HELD` | pos_mux | the command to output while disabled (SERVO_PID and NN) |
| outputs | pos_out | the command per axis, in output units (DAC counts on the stage) |
| status | bit_out / read | valid strobe, overrun, generation counters, error flags |

## The three controllers

| controller | page | axes | what it computes | latency per tick | measured cost (0.2.0 image) |
|---|---|---|---|---|---|
| PID (`servo_pid`) | [pid.md](pid.md) | 1 | proportional, integral and derivative terms of the following error, plus a feedforward from the setpoint through a pluggable socket | 44 cycles (0.35 µs) | 24 DSP48E1 |
| LQR (`lqr_block`) | [lqr.md](lqr.md) | 3 | `u = K·φ`: a gain matrix times a state vector built from positions, velocities, previous commands, setpoints and a constant. The state is exported to the PS over the ACP, and new gains come back as a table | 81 cycles (0.65 µs) | 22 DSP48E1, 2 RAMB18 |
| NN (`nn_block`) | [nn.md](nn.md) | 3 | a trained multilayer perceptron on features of the position error and references, with an error memory and a hold feedforward | 1626 cycles (13 µs) | 75 DSP48E1, 23 RAMB36 + 3 RAMB18 |

The measured costs are from the Vivado post-route utilisation report of the PandA image built with all three blocks (Vivado 2023.2, `xc7z030sbg485-1`). The latencies are clock cycles at 125 MHz from the tick to a valid output. A 10 kHz tick leaves 12,500 cycles, so all three fit with a wide margin.

The repository also holds the reference PID (`brett_pid`), the original PandA PID that the rewrite reproduces and is tested against, and two older experimental PIDs (`basic_pid`, `cascaded_pid`) that are not built or tested. See [pid.md](pid.md#the-reference-pid-brett_pid) and [pid.md](pid.md#legacy-pids).

## Layers

The controllers are built in layers. Each layer only uses the layers below it.

```
   SERVO_PID / SERVO_FF        LQR block + state export        NN block
   (src/pids/pid)              (src/lqr)                       (src/nn)
          |                          |                             |
          |                 matrix engine: mac_core, mac_engine, bram_buffer, bram_store
          |                 (src/matrix_engine)                    |
          +--------------------------+-----------------------------+
                         mac_lane (wide multiply-accumulate)
                                     |
          board layer: panda_consts, panda_dsp (src/boards/panda1 | panda2)
                                     |
          shared packages: fp_utils, num_utils, cost_utils, global_subtypes, seq_divider (src/global)
          conditioning: nm_conversion, cond_input, servo_div (src/conditioning)
```

- **Shared packages** ([fixed-point.md](fixed-point.md)): rounding and saturation, width arithmetic, resource cost estimates, the PandA port subtype, and the conversion from encoder counts to nanometres.
- **Board layer** ([fixed-point.md](fixed-point.md#board-selection), [dsp-and-bram.md](dsp-and-bram.md)): the DSP slice geometry of the target device, and `panda_dsp`, the one place a DSP primitive is instantiated.
- **`mac_lane`** ([matrix-engine.md](matrix-engine.md)): a multiply-accumulate of any operand width, split across a grid of DSP slices. The PID uses it directly for its wide products.
- **Matrix engine** ([matrix-engine.md](matrix-engine.md)): matrix-vector products from double-buffered block RAM, so the weights can be replaced while the controller runs. The LQR evaluates its gain matrix on it, and the NN every dense layer.
- **Controllers**: each wraps its arithmetic in a PandA block with the interface above.

## Source tree

| path | contents |
|---|---|
| `src/global` | shared packages: `fp_utils`, `num_utils`, `cost_utils`, `global_subtypes`, and the `seq_divider` entity |
| `src/boards/panda1`, `src/boards/panda2` | `panda_consts` and `panda_dsp` for each board. Compile exactly one |
| `src/conditioning` | counts-to-nm conversion (`nm_conversion`), the LQR's input conditioning (`cond_input`), the servo tick divider (`servo_div`) |
| `src/matrix_engine` | `mac_lane`, `mac_core`, `mac_engine`, `mac_array`, `bram_store`, `bram_buffer` and their packages |
| `src/pids/pid` | the rewritten PID: `pid_core`, `pid_timing`, `pid_ff`, `servo_pid`, `servo_ff` and their packages |
| `src/pids/brett_pid` | the reference PID |
| `src/pids/basic_pid`, `src/pids/cascaded_pid` | older experimental PIDs, not built |
| `src/lqr` | the LQR core (`lqr`, `lqr_top`), its constants, the status register |
| `src/lqr/state_export` | the state record (`state_abi`), the export sequencer and the ACP write master |
| `src/lqr/a3_m3_vel_prev_uprev_sp2_aff_exp` | the generated PandA block for the deployed LQR variant |
| `src/nn` | the NN controller and its PandA block |
| `src/nn/generated` | the exported network: `nn_consts.vhd`, weights and tables as `.mem` files, `nn_manifest.json` |
| `configs` | `.block.ini` files for the PID, feedforward and NN blocks, the reference PID and an early PID (`pid.block.ini`) |
| `constr` | Xilinx constraint files from early experiments (unused by the image build) |
| `scripts` | the LQR block generator and the two test runners |
| `sim` | exploratory floating-point Python models of the PIDs |
| `tb` | test benches: GHDL VHDL benches and cocotb tests, fixtures, test vectors, simulation models of Xilinx primitives |

## Language and tools

- **VHDL-2008** throughout, with `ieee.fixed_pkg` for `sfixed`/`ufixed` where it helps, and plain `signed` arithmetic with explicit formats elsewhere. The LQR's PandA block uses VHDL-2019 mode views for the AXI interface (from the framework), so GHDL cannot elaborate that one file. Everything below it is tested.
- **GHDL** with an LLVM or GCC back end (needed for the VPI interface cocotb uses) for simulation, and **cocotb** 2.x for the Python-driven tests. See [testing.md](testing.md).
- **Vivado** 2023.2 for synthesis and implementation, through the PandABlocks-FPGA build. See [building-images.md](building-images.md).

## Design principles

These run through every page:

- **Bit-exact models.** The PID and the NN each have a Python integer model that reproduces the RTL bit for bit, and the tests compare them sample by sample. The NN's model is the exporter's own fixed-point model in nn-motion-control. The PID's is checked against the frozen reference PID. The LQR's VHDL benches compare its outputs for equality with golden values computed inside the benches.
- **Explicit formats.** Every register and intermediate has a stated Q format, and widths are derived from the formats by functions rather than written by hand. Rounding is round-half-away unless stated, and every narrowing saturates rather than wraps.
- **Explicit DSP and BRAM.** The multiply-accumulate lanes (`mac_lane`, used by all three controllers) are built from instantiated DSP slices with fixed pipeline registers. The NN's scaling stages and the counts-to-nm conversion infer their multipliers from registered products laid out for the DSP slice's own registers. Memories carry style attributes, so latency is known at compile time and timing at 125 MHz is predictable. [dsp-and-bram.md](dsp-and-bram.md) explains the trade-off.
- **Fixed latency.** Each controller's tick-to-output latency is fixed at compile time. The PID and the NN report theirs at elaboration and their tests check it. The LQR's (81 cycles at the deployed shape) is neither reported nor checked.
- **Bumpless take-over.** While disabled, SERVO_PID and NN track the command they would take over from, so enabling them causes no step. The LQR has no enable.
- **Weights replaceable at run time.** The matrix engine double-buffers its weights and swaps banks only between passes, with a generation counter to confirm the swap. The LQR uses this for live gain updates. The NN has the loader, tied off in the current block, with its weights built in.
