# DSP slices and block RAM

This page explains how the controllers in this repository use the FPGA's hard arithmetic and memory blocks: where a DSP slice is instantiated explicitly and where synthesis is left to infer one, how block RAM is obtained, which pipeline registers are enabled and why, what that means for timing at the PandA's 125 MHz clock and for the determinism of latency, how many DSP slices and block RAMs each controller needs, what the constraint files in `constr/` are for, why the repository carries its own simulation models of the DSP primitives in `tb/sim_models/unisim`, and the trade-offs of the approach across the two boards. The engine built on these primitives is described in [matrix-engine.md](matrix-engine.md), and the board packages in [fixed-point.md](fixed-point.md#board-selection).

## Terms

| term | meaning |
|---|---|
| DSP slice | a hard multiply-accumulate block in the FPGA fabric. **DSP48E1** in 7-series devices (25 x 18-bit signed multiplier), **DSP48E2** in UltraScale+ devices (27 x 18). Both have a 48-bit accumulator P |
| BRAM | block RAM: dedicated synchronous memory. A **RAMB36** holds 36 Kb and splits into two **RAMB18** of 18 Kb |
| instantiation | naming a vendor primitive (`DSP48E1`) as a component in the VHDL, with every attribute set by hand |
| inference | writing plain VHDL (`a * b`, an array signal) and letting synthesis choose the primitive |
| AREG, BREG, MREG, PREG | the DSP slice's optional registers on the A and B inputs, after the multiplier (M) and on the output (P) |
| OPMODE | the DSP slice's control input that selects what the ALU adds: here the product, and either zero, P itself or the cascade input |
| cascade (PCIN, PCOUT) | a dedicated 48-bit route from one DSP slice's P output to the next slice's ALU, outside the general routing |
| unisim | Xilinx's VHDL library of primitive components and their simulation models, shipped with Vivado |
| XDC | Xilinx Design Constraints: the Tcl-based constraint files Vivado reads |

## The two device families

| board | directory | device (from `panda-bridge`) | DSP slice | multiplier | `DSP_COEFF_W` | built into janus images |
|---|---|---|---|---|---|---|
| PandABox | `src/boards/panda1` | Zynq-7000 `xc7z030sbg485-1` (`targets/pandabox/target_incl.tcl`) | DSP48E1 | 25 x 18 | 25 | yes |
| PandABox 2 | `src/boards/panda2` | Zynq UltraScale+ `xczu6cg-ffvc900-1-e` (`targets/pandabox2/target_incl.tcl`) | DSP48E2 | 27 x 18 | 27 | no (simulation only) |

So panda1 is 7-series and panda2 is UltraScale+, as the headers of the two `panda_consts.vhd` files say. On both, the blocks assume a 125 MHz clock (`MASTER_CLK_HZ`). For the PandABox, `targets/pandabox/bd/panda_ps.tcl` in `panda-bridge` configures the processing system's first fabric clock at that frequency (`CONFIG.PCW_FPGA0_PERIPHERAL_FREQMHZ {125}`).

## What is instantiated and what is inferred

A search of `src/` for `DSP48E1`, `DSP48E2`, `RAMB`, `use_dsp` and `ram_style` finds the following. No block RAM primitive is instantiated anywhere: every memory is inferred.

| where | resource | style | used by |
|---|---|---|---|
| `src/boards/panda1/panda_dsp.vhd` | one `DSP48E1` | instantiated from `unisim.vcomponents` | `mac_lane`, and through it the LQR's `mac_engine`, the NN's `nn_mlp`, `pid_core`, `pid_ff` |
| `src/boards/panda2/panda_dsp.vhd` | one `DSP48E2` | instantiated | the same, on panda2 |
| `src/matrix_engine/bram_store.vhd` | one block RAM | inferred, `attribute ram_style ... "block"` | `bram_buffer` (LQR gains, NN weights), the NN's layer buffers (`nn_mlp`), bias stores (`nn_dense`), activation tables (`nn_pwl`) |
| `src/conditioning/nm_conversion.vhd` | the `C_W x 15` product | inferred, `attribute use_dsp of prod_r ... "yes"` | `cond_input`, `lqr_top`, `nn_block` |
| `src/nn/nn_scale_pipe.vhd` | `(a + b) * m` | inferred, registers placed "for the DSP48 to absorb" | every NN scaling stage |
| `src/nn/nn_error_memory.vhd` | two products, on one pair of multipliers shared by every tap of every axis | inferred, product and output registers | the NN's error memory |
| reference PID (`brett_pid`), `basic_pid`, `cascaded_pid` | every product | inferred, plain `*` in a clocked process | the legacy PID blocks |

The pattern is deliberate. The repeated, wide, accumulating multiply at the heart of the matrix engine and the PID is instantiated. One-off scaling multiplies are inferred, with their registers written so a DSP slice can absorb them. Memories are always inferred.

## The `panda_dsp` wrapper

Both boards have an entity `panda_dsp` with the same interface and the same timing, so `mac_lane` is identical on both.

| port | dir | type | meaning |
|---|---|---|---|
| `clk_i` | in | `std_logic` | PandA clock |
| `rst_i` | in | `std_logic` | resets every register of the slice and the wrapper's delay registers |
| `load_i` | in | `std_logic` | `'1'`: P = A x B. `'0'`: P = P + A x B |
| `en_i` | in | `std_logic` | the operands are valid: P updates (delayed to meet the product) |
| `a_i` | in | `signed(DSP_COEFF_W - 1 downto 0)` | multiplier A input, sign-extended to the 30-bit A port |
| `b_i` | in | `signed(DSP_DATA_W - 1 downto 0)` | multiplier B input |
| `pcin_i` | in | `signed(DSP_ACC_W - 1 downto 0)` | cascade input (wired to PCIN, never selected) |
| `acc_o` | out | `signed(DSP_ACC_W - 1 downto 0)` | P |
| `pcout_o` | out | `signed(DSP_ACC_W - 1 downto 0)` | PCOUT |

### Configuration

| attribute or input | value | effect |
|---|---|---|
| `A_INPUT`, `B_INPUT` | `"DIRECT"` | operands from the A and B ports, not the A/B cascades |
| `USE_MULT` | `"MULTIPLY"` | the multiplier is used |
| `USE_SIMD` | `"ONE48"` | one 48-bit ALU, not split |
| `USE_DPORT` (E1), `AMULTSEL`, `BMULTSEL`, `PREADDINSEL` (E2) | `FALSE`, `"A"`, `"B"`, `"A"` | no pre-adder: the multiplier sees A and B directly |
| `USE_PATTERN_DETECT` | `"NO_PATDET"` | pattern detector unused |
| `AREG`, `BREG` | 1 | one input register on each operand |
| `MREG` | 1 | the multiplier output register |
| `PREG` | 1 | the output register, which is also the accumulator |
| `OPMODEREG`, `ALUMODEREG`, `INMODEREG`, `CARRYINREG`, `CARRYINSELREG` | 1 | control inputs registered |
| `ACASCREG`, `BCASCREG`, `ADREG`, `CREG`, `DREG` | 1 | set, but the paths they serve (A/B cascade, pre-adder, C, D) carry constants or are unused |
| `INMODE` | `"00000"` | multiply A2 by B2 (the registered operands) |
| `ALUMODE` | `"0000"` | `Z + W + X + Y` (add) |
| `C`, `D`, `CARRYIN` | zero | |
| `CEP` | `en_d2` | P updates only for valid operands. Every other clock enable is `'1'` |

The OPMODE is the only dynamic control:

```vhdl
-- panda1 (7 bits: Z & Y & X)
opmode <= "0000101" when load_d1 = '1' else "0100101";
-- panda2 (9 bits: W & Z & Y & X)
opmode <= "000000101" when load_d1 = '1' else "000100101";
```

X = Y = `01` route the multiplier's two partial products into the ALU. Z = `000` adds zero (load) and Z = `010` adds P (accumulate). On the DSP48E2 the extra W multiplexer is held at `00`. Because the slice registers OPMODE (`OPMODEREG = 1`) and the product passes through MREG, the wrapper delays `load_i` by one cycle (`load_d1`) and `en_i` by two (`en_d1`, `en_d2`) so that both reach the P stage together with the product they belong to.

### Timing

From the rising edge that takes the operands:

| edge | slice | wrapper |
|---|---|---|
| +0 | A and B registers take `a_i`, `b_i` | `load_d1 <= load_i`, `en_d1 <= en_i` |
| +1 | M register takes A x B. OPMODE register takes the load or accumulate code | `en_d2 <= en_d1` |
| +2 | P register: `P <= Z + M` if `en_d2` | |

So `acc_o` reflects an operand pair two edges after the edge that takes it, three edges after it is presented on the ports. Accepting a new pair every cycle, a slice accumulates one product per cycle with no bubbles. This is the `LANE_CELL_CYCLES = 2` that `mac_utils` publishes and every caller's timing is built on (see [matrix-engine.md](matrix-engine.md#lane-latency)).

### Differences between the two files

The panda2 file follows the panda1 file and states that it keeps "The interface and timing of the PandA's panda_dsp". The differences are only those the primitive forces:

| aspect | panda1 | panda2 |
|---|---|---|
| primitive | `DSP48E1` | `DSP48E2` |
| multiplier input used | `A(24 downto 0)` of the 30-bit port | `A(26 downto 0)` |
| OPMODE | 7 bits | 9 bits, W held at `00` |
| extra attributes and ports | | `AMULTSEL`, `BMULTSEL`, `PREADDINSEL`, `USE_WIDEXOR`, `XOROUT` |
| leftovers | an unused signal `load_d2` and stale `TODO` comments on `OPMODE` and `CEP` (both are already implemented) | none |

The two copies must be kept in step by hand: a change of timing in one and not the other would make the two boards behave differently while both still compile.

## Pipeline registers and timing closure at 125 MHz

The clock period is 8 ns. Everything in this repository is written so that each register-to-register path is short against that.

### Inside the DSP slice

With AREG, BREG, MREG and PREG all enabled, every path inside the slice runs from one of its own registers to the next: input to A/B register, A/B register through the multiplier to M, M through the ALU to P. None of them leaves the slice, so none of them depends on placement or routing. The only fabric paths are from the operand registers in `mac_core` (or the BRAM output register) to the slice's A and B inputs, and from P into the combining tree. Accumulation needs no fabric path at all: the Z multiplexer feeds P back into the ALU inside the slice. If MREG or PREG were turned off, the multiplier and the ALU would form one longer path, and if AREG/BREG were off the routing from the fabric would add to the multiplier's delay.

### In the fabric

The same discipline is applied around the slices:

| block | measure | source |
|---|---|---|
| `bram_store` | a second read register after the RAM ("PandA has the cycle budget for the output register, thus we can benefit from higher Fmax") | `src/matrix_engine/bram_store.vhd` |
| `mac_core` | the live input registered twice (`xa_p1`, `lane_a`) and the lane controls once more (`en_p1`, `ld_p1`, then `lane_en`, `lane_load`) | `src/matrix_engine/mac_core.vhd` |
| `mac_lane` | one registered adder level per pair of cells, so at most one `ACC_W`-bit addition per stage (82 bits for the LQR lane) | `src/matrix_engine/mac_lane.vhd` |
| `nm_conversion` | input register, product register, then rounding and saturation in a third stage | `src/conditioning/nm_conversion.vhd` |
| `nn_scale_pipe` | seven stages: "Each stage holds at most one carry chain, so the whole runs at the PandA clock" | `src/nn/nn_scale_pipe.vhd` |
| `seq_divider` | one quotient bit per cycle, one subtract per stage | `src/global/seq_divider.vhd` |

The repository contains no timing report. Its own design rule, one carry chain per stage, is stated in `nn_scale_pipe.vhd` and followed in the blocks above. One comment in `cond_input.vhd` ("TODO - plausably misses timing (42x15 mul + round)") refers to an earlier inline multiply. The multiply now sits in `nm_conversion`'s registered stages.

## Cascades: PCIN and PCOUT

`panda_dsp` wires `pcin_i` to the slice's PCIN and PCOUT to `pcout_o`, but nothing uses them: the OPMODE codes above never select Z = `001` (PCIN), and `mac_lane` ties `pcin_i` to zero and leaves `pcout_o` open. The simulation models implement Z = `001` all the same, so the wrapper could start using it without a model change.

A split lane combines its cells in a registered fabric adder tree instead (see [matrix-engine.md](matrix-engine.md#combining-the-cells)). The code does not say why. The trade-offs, as the structure shows them:

- **For the fabric tree.** Each cell keeps its own accumulator across a row, which is what lets one slice per chunk pair accumulate a whole dot product without any fabric adder in the loop. The cells' sums need different shifts (`A_STRIDE * i + B_STRIDE * j`, with A strides of 24 or 26 bits), and the tree applies them as wiring. The tree is generic in the number of cells and costs `ceil_log2(cells)` cycles once per row, not per term.
- **For a cascade.** A cascade would replace the tree's LUT and carry-chain adders with the slices' own ALUs on a dedicated route, saving fabric and a little latency. It would however tie the cells into a chain that must be timed term by term, and the DSP's built-in cascade shift is a fixed 17 bits, which suits B-side chunks (`B_STRIDE = 17`) but not the 24- or 26-bit A-side strides used here.

For the shipped LQR lane the tree is two levels of 82-bit adders on four cells, once per row.

## Block RAM: inferred with a style attribute

`bram_store` describes a simple dual-port RAM in plain VHDL: a write under `wr_en_i`, a registered read, a second output register. The attribute `ram_style = "block"` asks synthesis to use block RAM even for small memories, such as the LQR's 57-word gain banks, which it might otherwise build from LUTs. Contents come from a `.mem` file read at elaboration with `std.textio` (see [matrix-engine.md](matrix-engine.md#initialisation-from-mem-files)).

Inference is the better fit for memory here:

- **One description for both families.** A RAMB18E1 and a RAMB18E2 have different primitive interfaces. The inferred RAM needs no per-board file, which is why `src/boards/` has a `panda_dsp` and no memory wrapper.
- **Any shape.** `DEPTH` and `DATA_W` are generics. Synthesis picks the aspect ratio and how many blocks to combine. `cost_utils.bram18_count` estimates the result by taking the cheapest of the six RAMB18 aspect ratios (16K x 1 to 512 x 36).
- **Initial contents from a file.** `load_ram` gives the same contents to the simulator and to synthesis, with no separate `INIT_xx` attributes to generate.
- **The RAM is its own model.** Simulation needs no vendor library for memories.

What inference gives up is the guarantee: the two read registers are in the RTL, but whether the second is placed in the BRAM's own output register or in fabric flip-flops is the tool's decision. The read latency is two cycles either way.

## Determinism of latency

Every controller here runs a fixed schedule: the same number of clock cycles from tick to output on every tick, with no stalls and no data-dependent paths. The code computes these numbers at elaboration and prints them.

| block | cycles per update | at 125 MHz | source |
|---|---|---|---|
| PID core, worst case (timing measured anew) | 105 | 0.84 µs | `pid_core` cost line |
| PID deltabot feedforward | 26 | 0.21 µs | `pid_ff` cost line |
| LQR matrix pass, 3 x 19 | 79 (start to `done_o`) | 0.63 µs | `mac_core` schedule, see [matrix-engine.md](matrix-engine.md#latency) |
| NN controller | 1626 | 13.0 µs | `nn_controller` cost line |
| servo period at 10 kHz | 12 500 | 100 µs | `DIV`, `NN_SERVO_HZ` |

Latency in clock cycles is set by the registers in the RTL, so an inferred design is as cycle-exact as an instantiated one. What explicit instantiation adds is certainty about where those registers are: `panda_dsp` fixes exactly one register at each of A, B, M and P, so `mac_utils` can publish `LANE_CELL_CYCLES = 2` and `MAC_PIPE_CYCLES = 4` as facts of the hardware, and every timing calculation in `mac_core`, `nn_report`, `pid_formats` and `pid_ff_types` derives from them. A change to the wrapper's registers would change those constants, and the simulation models check the register configuration (below), so the two cannot drift apart silently in simulation.

## The constraint files

`constr/` holds two XDC files. Neither is referenced by any script in this repository or by janus's image build.

| file | contents | status |
|---|---|---|
| `constr/basic_pid.xdc` | `PACKAGE_PIN` and `IOSTANDARD LVCMOS18` for ports `reset_i`, `trig_slo_i`, `trig_fst_i`, `kp_pos_i`, `ki_pos_i`, `kd_pos_i`, `ff_pos_i`, `kp_vel_i`, `ki_vel_i`, `kd_vel_i`, `ff_vel_i`, `clock_rate_1`, `dir_toggle_i`, `real_input_i`, `setpoint_i`, `real_output_o`, and `clk_i` on pin Y18. `create_clock -period 8 [get_ports clk_i]`. `IOSTANDARD LVCMOS33` for I/O bank 13 | for a standalone build of an early PID. Most of its port names (`reset_i`, `trig_slo_i`, `kp_pos_i`, `ff_vel_i`, `clock_rate_1`, ...) match no entity in `src/` now |
| `constr/mac_engine.xdc` | `create_clock -name sys_clk -period 8.000 [get_ports clk_i]`, then `report_timing_summary` | for an out-of-context timing run of the engine at 125 MHz. `report_timing_summary` is a Vivado report command, not a constraint |

Both define the clock as 8 ns, the PandA's 125 MHz. In a PandA image the blocks have no top-level ports of their own: the PandA framework instantiates them and its target constraints and processing-system configuration define the clocks (for the PandABox, `targets/pandabox/const/*.xdc` and `targets/pandabox/bd/panda_ps.tcl` in `panda-bridge`). See [building-images.md](building-images.md).

## Simulation models

`panda_dsp` instantiates `DSP48E1` or `DSP48E2` from `library unisim`. Vivado's simulator has that library. GHDL, which runs every bench in this repository, does not. `tb/sim_models/unisim` supplies a minimal stand-in:

| file | contents |
|---|---|
| `vcomponents.vhd` | package `vcomponents` with component declarations for `DSP48E1` and `DSP48E2`, matching the ports and generics `panda_dsp` uses |
| `dsp48e1.vhd` | a behavioural `DSP48E1`: 25 x 18 multiply, A, B, M, OPMODE and P registers |
| `dsp48e2.vhd` | the same for `DSP48E2`: 27 x 18, a 9-bit OPMODE with W checked to be `00` |

Both test scripts analyse these three files into library `unisim` before the sources (`scripts/run_vhdl_tests.sh`, and `SIM_MODELS` in `tb/cocotb_common.py`). Both models are analysed whichever board is chosen. Only the chosen board's `panda_dsp` refers to one of them.

The models implement only the configuration `panda_dsp` uses, and refuse everything else:

- at elaboration they assert `AREG = 1`, `BREG = 1`, `MREG = 1`, `OPMODEREG = 1`, `PREG = 1`, `USE_MULT = "MULTIPLY"`, `USE_SIMD = "ONE48"`, direct A and B inputs (and on the E2, `AMULTSEL = "A"`, `BMULTSEL = "B"`), failing otherwise
- on every clock they assert `INMODE = "00000"`, `ALUMODE = "0000"` and `OPMODE(3 downto 0) = "0101"` (X = Y = M)
- Z may be `000` (zero), `010` (P) or `001` (PCIN). Any other value fails
- P is 48 bits and wraps on overflow, as the hardware's does. PCOUT equals P. Every other output is zero

This makes the models a check as well as a substitute: a change to `panda_dsp` that the model cannot represent stops the simulation instead of producing plausible but wrong numbers. They are not Xilinx's models and do not model anything outside that configuration, such as the pattern detector, the pre-adder, SIMD modes or carry outputs.

The models also make board-specific behaviour visible in simulation. Because they keep each cell's P at 48 bits, they reproduce the accumulation limit of a split lane described in [matrix-engine.md](matrix-engine.md#the-accumulation-limit-of-a-split-lane), which differs between the DSP48E1 and the DSP48E2.

## Resource budgets

The counts below are computed from the code: either the blocks' own elaboration-time cost lines (built on `cost_utils.dsp_count` and `bram18_count`), or the same functions applied to the widths in the code where a block prints none. They are estimates of the cells and blocks the RTL asks for. Synthesis decides the final mapping of the inferred parts and can merge or remove logic, so a post-route report may differ.

### Per controller

| controller | part | panda1 DSP | panda2 DSP | RAMB18 | how counted |
|---|---|---|---|---|---|
| **PID** (`servo_pid`, deltabot feedforward) | `pid_core`: one `mac_lane` | 12 | 9 | 0 | `pid_core` cost line |
| | `pid_ff(deltabot)`: one `mac_lane` | 12 | 9 | 0 | `pid_ff` cost line |
| | `pid_timing`: two `seq_divider`s | 0 | 0 | 0 | no multiplier |
| | **total** | **24** | **18** | **0** | without the feedforward: 12 and 9 |
| **LQR** (`lqr_block`, shipped configuration) | `mac_engine`: one 42 x 32 lane | 4 | 4 | | `lane_cells(42, 32)` |
| | gain bank: 2 x `bram_store` of 57 x 32 | | | 2 | `2 * bram18_count(57, 32)` |
| | 3 position + 6 setpoint `nm_conversion`, 42 x 15 each | 18 | 18 | | `9 * dsp_count(42, 15)` |
| | **total** | **22** | **22** | **2** | |
| **NN** (`nn_block`) | `nn_features` | 6 | 5 | 0 | cost line |
| | `nn_error_memory` | 8 | 6 | 0 | cost line |
| | `nn_network`: `nn_normalise` (4), `nn_mlp`, three `nn_dense` (2 each, 2 RAMB18 each) | 26 | 26 | 73 | cost line |
| | of which `nn_mlp`: 16 single-cell lanes | 16 | 16 | 67 | cost line |
| | `nn_output` | 6 | 3 | 0 | cost line |
| | two `nn_pwl` (one in `nn_features`, one in `nn_output`, counted apart from their parents) | 2 x 2 | 2 x 1 | 2 x 4 | cost lines |
| | `nn_controller` total | 50 | 42 | 81 | cost line (`NN_DSP`, `NN_BRAM18` in `nn_types`) |
| | 9 `nm_conversion` in `nn_block`, 32 x 15 each | 18 | 18 | | `9 * dsp_count(32, 15)` |
| | **total** | **68** | **60** | **81** | |

The panda2 column was obtained by elaborating the same blocks with `PANDA_BOARD=panda2`. The cost lines still print "DSP48E1" there, but the counts use the DSP48E2's 27-bit A input.

### Measured after place and route

The estimates can be compared with a real build: janus's image 0.2.0 for the PandABox (`xc7z030sbg485-1`, Vivado 2023.2, `report_utilization -hierarchical` on the routed design). The report comes from a checkpoint build of 0.2.0 that also carried the reference PID (`brett_pid`). The shipped 0.2.0 bitstream left the reference PID out (126 DSP48E1 in total), but the other blocks are the same, so their rows apply to it.

| block (instance) | DSP48E1 | RAMB36 | RAMB18 | LUTs | flip-flops | estimate (DSP, RAMB18) |
|---|---|---|---|---|---|---|
| `servo_pid` (`SERVO_PID_inst`) | 24 | 0 | 0 | 6195 | 6466 | 24, 0 |
| `lqr_block` (`LQR_inst`) | 22 | 0 | 2 | 5623 | 2681 | 22, 2 |
| `nn_block` (`NN_inst`) | 75 | 23 | 3 | 8367 | 10089 | 68, 81 |
| of which `nn_controller` | 48 | 23 | 3 | 5395 | 9115 | 50, 81 |
| of which 9 `nm_conversion` | 9 x 3 | 0 | 0 | 26 to 68 each | 59 each | 9 x 2, 0 |
| reference PID `brett_pid` (`PID_inst`), all inferred | 89 | 0 | 0 | 3565 | 2484 | none printed |
| whole design (`PandABox_top`) | 215 of 400 | 53 of 265 | 7 | 59 763 | 58 067 | |

The LUT and flip-flop figures include each block's generated register interface (`*_ctrl`).

Three points stand out:

- **The instantiated parts match exactly.** The PID and the LQR, whose multipliers are all `panda_dsp` cells or the counted conversions, come out at the estimated 24 and 22 slices.
- **Inferred multiplies cost what the tool decides.** Each `nm_conversion` in the NN block took three slices where `dsp_count(32, 15)` predicts two, and `nn_controller` took two fewer than its cost line. The reference PID (`brett_pid`), written entirely with inferred `*` operators, takes 89 slices for one PID loop with its feedforward. `servo_pid` does the same work, including the same deltabot feedforward, in 24.
- **The NN's unused weight-bank halves were removed.** 23 RAMB36 and 3 RAMB18 make 49 RAMB18 equivalents. The estimate of 81 counts both halves of the 16 double-buffered weight banks (64 RAMB18). With the loader tied off, synthesis removes the 32 that are never written, and 81 - 32 = 49 (see below).

### Where the BRAM goes in the NN

`nn_mlp`'s 67 RAMB18 are `16 lanes x 2 buffers x bram18_count(2048, 16)` = 16 x 2 x 2 = 64 for the weight banks, plus one for the input buffer (24 x 24) and one each for the two hidden-layer buffers (128 x 24). The weight banks dominate because they are double-buffered and 2048 words deep, while each lane uses 1344 of them for the generated network. In `nn_block` the weight loader is tied off, so the inactive half of each bank is never written. Synthesis removes those RAMs, which is why the measured figure above is 49 RAMB18 equivalents rather than 81.

### Why the PID and NN depend on the board and the LQR does not

The DSP48E2's wider A input (27 bits against 25) needs fewer chunks for some operand widths: one instead of two for 26 or 27 bits, two instead of three for 50 to 53 bits, and so on (`num_chunks`). The PID's lanes and several NN scaling stages have such widths, so their cell counts fall on panda2. The LQR lane's 42-bit A operand needs two chunks on either board, and the 32-bit and 42-bit conversion products need two cells on either board.

## Trade-offs

| aspect | explicit DSP instantiation (`panda_dsp`) | inference (`*`, `ram_style`, `use_dsp`) |
|---|---|---|
| control | every register, OPMODE code and clock enable is fixed in the source. Load and accumulate are one OPMODE bit, with no fabric multiplexer | the tool chooses how many slices, which registers move into them, and how wide products are split |
| latency | published as constants (`LANE_CELL_CYCLES`, `MAC_PIPE_CYCLES`) that every schedule derives from | cycle-exact as written in the RTL, but where each register lands is the tool's choice |
| timing | all slice-internal paths registered by construction | depends on the RTL offering enough registers in the right places, which `nn_scale_pipe` and `nm_conversion` do by design |
| wide operands | split explicitly by `mac_lane`, with the chunking rule shared with the cost estimates | split by the tool, which may use more or fewer slices than `cost_utils` estimates |
| portability | one wrapper per device family (`panda1`, `panda2`), kept in step by hand. Tied to Xilinx primitives | one description for both families, and for other vendors' tools in principle |
| readability | about 170 lines of primitive template per board for one multiply-accumulate | one line per multiply, one attribute per memory |
| simulation | needs the `unisim` models in `tb/sim_models`, which cover only the configuration used | simulates as written with any VHDL-2008 simulator |
| board differences | visible: the wider DSP48E2 multiplier changes the chunk count, and the 48-bit cell accumulators give the two boards different accumulation limits | hidden in synthesis |

The repository applies each where it pays. The matrix engine and the PID, which perform thousands of identical multiply-accumulates per servo period and whose schedules are computed from the DSP pipeline depth, use the instantiated wrapper. Single scaling multiplies use inference with registers arranged for the slice. Memories, whose primitives differ most between the families and whose behaviour is simplest to describe, are always inferred.
