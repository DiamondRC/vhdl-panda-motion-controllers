# The neural-network controller

This page describes the neural-network (NN) controller in `src/nn`: a three-axis motion controller whose core is a trained multilayer perceptron, computed in fixed point on the FPGA of the PandA box once per servo tick. It covers how a trained network becomes VHDL (the generated package `nn_consts.vhd` and the `.mem` files in `src/nn/generated`), the data path of one tick from encoder counts to the DAC command, the timing and resource cost derived from the code, the run-time weight-loading hook and why it is tied off in the PandA build, the PandA block (`nn_block`, `configs/nn.block.ini`) with its enable and reset behaviour, and the testbenches in `tb/nn`. Terms are defined at first use here and collected in [the glossary](glossary.md). Fixed-point conventions are in [fixed-point.md](fixed-point.md), the shared multiply-accumulate engine in [matrix-engine.md](matrix-engine.md) and DSP and block-RAM accounting in [dsp-and-bram.md](dsp-and-bram.md).

## At a glance

The deployed controller reads, per axis, the stage position and the reference position, and writes one DAC (digital-to-analogue converter) command per axis. Inside, it computes a small set of features, filters the error through an error memory, runs a 24-128-128-3 network, adds an integral path and a static "hold" feedforward, and shapes and clamps the result into a per-axis safe range.

| property | value | from |
|---|---|---|
| top-level PandA entity | `nn_block` | `src/nn/nn_block.vhd`, `configs/nn.block.ini` |
| controller entity | `nn_controller` | `src/nn/nn_controller.vhd` |
| axes | 3 (`NN_AXES`) | `src/nn/generated/nn_consts.vhd` |
| network | 24 inputs, 128 ReLU, 128 ReLU, 3 linear outputs | `NN_LAYER_ROWS`, `NN_LAYER_COLS`, `NN_LAYER_ACT` |
| multiply lanes | 16 (`NN_LANES`) | `nn_consts.vhd` |
| clock cycles from tick to `valid_o` | 1626 (`NN_TICK_CYCLES`) | `src/nn/nn_types.vhd`, computed below |
| time per tick at 125 MHz | 13.0 µs | 1626 × 8 ns |
| servo period at 10 kHz | 12 500 cycles (100 µs) | `SERVO_CYCLES` default, `MASTER_CLK_HZ / NN_SERVO_HZ` |
| DSP48E1 slices | 50 (`NN_DSP`) | `src/nn/nn_types.vhd`, computed below |
| RAMB18 blocks | 81 (`NN_BRAM18`) | `src/nn/nn_types.vhd`, computed below |
| weights | built in from `.mem` files at synthesis | `nn_block` ties the loader off |

A **DSP48E1** is the Xilinx 7-series hard multiply-accumulate slice: a 25 × 18-bit signed multiplier feeding a 48-bit accumulator. A **RAMB18** is one 18 Kib block RAM (**BRAM**), the unit the cost functions count in. The XC7Z030 on the PandA has 400 DSP48E1 slices and 530 RAMB18 (265 RAMB36), so the controller uses about 12.5 % of the DSPs and 15 % of the block RAM by these estimates.

## Source map

| file | role |
|---|---|
| `src/nn/nn_block.vhd` | PandA wrapper: bus words in counts, unit conversion, tick delay, tie-offs |
| `configs/nn.block.ini` | PandA field description of `nn_block` |
| `src/nn/nn_paths.vhd` | `NN_MEM_DIR`, the directory prefix the PandA build reads `.mem` files from |
| `src/nn/nn_controller.vhd` | the controller: tick sequencer, feature wiring, enable and reset behaviour |
| `src/nn/nn_features.vhd` | velocities, soft-clipped error, hold feedforward |
| `src/nn/nn_error_memory.vhd` | leaky averages and clamped integral of the error |
| `src/nn/nn_network.vhd` | a reusable network: optional normalise, the MLP, optional de-normalise |
| `src/nn/nn_normalise.vhd` | per-input `(x - mean) × mult / 2^shift` onto the input grid |
| `src/nn/nn_mlp.vhd` | layer sequencer over one shared `mac_core` |
| `src/nn/nn_dense.vhd` | one layer's output stage: bias, rescale, saturate |
| `src/nn/nn_activation.vhd` | activation selected by generic |
| `src/nn/nn_act_types.vhd` | the activation enumeration `nn_act_t` (`ACT_NONE`, `ACT_RELU`) |
| `src/nn/nn_relu.vhd` | ReLU |
| `src/nn/nn_pwl.vhd` | piecewise-linear odd function from two BRAM tables (the tanh) |
| `src/nn/nn_output.vhd` | integral path, tanh shaping, safe-range scaling, hold, clamp |
| `src/nn/nn_denormalise.vhd` | per-output `x × mult / 2^shift + offset` (unused by the controller) |
| `src/nn/nn_scale_pipe.vhd` | the seven-stage add-multiply-round-offset-saturate pipe every stage reuses |
| `src/nn/nn_weight_loader.vhd` | run-time weight stream to the lane banks (tied off on PandA) |
| `src/nn/nn_types.vhd` | widths, per-axis types, `NN_TICK_CYCLES`, `NN_DSP`, `NN_BRAM18` |
| `src/nn/nn_report.vhd` | elaboration-time cycle, DSP and RAMB18 cost functions |
| `src/nn/generated/` | exporter output: `nn_consts.vhd`, `nn_manifest.json`, `.mem` files |
| `tb/nn/` | cocotb benches, exported fixtures and closed-loop test vectors |

The controller also builds on shared code: `mac_core`, `mac_lane`, `bram_buffer` and `bram_store` in `src/matrix_engine` ([matrix-engine.md](matrix-engine.md)), `nm_conversion` in `src/conditioning`, `export_status_reg` in `src/lqr`, and `fp_utils`, `num_utils` and `cost_utils` in `src/global`.

## From a trained network to VHDL

### The export

Training happens in the `nn-motion-control` repository. Its command `export-fpga` with `--hdl-dir` (`src/nn_motion_control/__main__.py`) builds a `FixedPointController` from a checkpoint (`deploy/fixed_point.py`) and writes the VHDL sources with `write_hdl` (`deploy/hdl.py`). `FixedPointController` is an integer model of the controller that defines the hardware bit for bit: every quantity is a signed integer with a fixed binary point, and every rescale is an integer multiplier and a right shift rounded half away from zero. The testbenches replay vectors recorded from this model (see [Testing](#testing)).

The exporter refuses a checkpoint unless its features are exactly `velocity`, `reference_velocity`, `error`, `command_residual`, and unless it has the hold feedforward and the true integral (`FixedPointController.from_checkpoint`). The hardware's feature wiring in `nn_controller` is fixed to that set, so a network with different inputs needs VHDL changes, not only a new export.

Notation on this page: **Q.n** means a signed integer read with n fraction bits, so the value is the integer divided by 2^n. `Q.10 nm` is nanometres with 10 fraction bits. A width is given separately in bits.

### Generated files

| file | content | format |
|---|---|---|
| `nn_consts.vhd` | package `nn_consts`: every shape, format, width and scalar or per-slot constant | VHDL, "do not edit" |
| `weights_lane<l>.mem`, l = 0 to 15 | lane l's weight bank, all three layers | one 16-bit two's-complement word per line, 4 hex digits |
| `layer<k>_bias.mem`, k = 0 to 2 | layer k's biases, one per row | 48-bit two's complement, 12 hex digits |
| `tanh_values.mem` | tanh at the start of each of 1024 segments, Q.24 | 26-bit, 7 hex digits |
| `tanh_slopes.mem` | each segment's slope, Q.24 per unit input | 26-bit, 7 hex digits |
| `nn_manifest.json` | the export manifest: source checkpoint, formats, constants | JSON, for reference |

The `.mem` files are read at elaboration by `bram_store` (`src/matrix_engine/bram_store.vhd`) with VHDL textio `hread`, one word per line, low `DATA_W` bits kept. A file shorter than the memory leaves the remaining words zero. Vivado turns the same initial contents into BRAM initialisation, so the weights are part of the bitstream.

The deployed set was exported from checkpoint `runs/frozen/deltabot_panda_10k_controller_ws_v13t_stage46.pth` (`nn_manifest.json`, `source_checkpoint`).

### Every generated constant

The values quoted are those of the deployed network in `src/nn/generated/nn_consts.vhd`. Real-valued factors are stored as a multiplier and a shift (`Scale.of` in the exporter picks the largest shift that keeps the multiplier within 18 signed bits, the DSP's narrow port).

**Shape**

| constant | value | meaning |
|---|---|---|
| `NN_AXES` | 3 | axes controlled |
| `NN_TAPS` | 4 | error-memory taps per axis: three leaky averages then the integral |
| `NN_FEATURES` | 4 | per-axis features before the taps |
| `NN_SLOTS` | `NN_FEATURES + NN_TAPS` = 8 | network inputs per axis |
| `NN_LAYERS` | 3 | dense layers |
| `NN_LANES` | 16 | `mac_core` lanes (rows computed at once) |
| `NN_WEIGHT_DEPTH` | 2048 | words per lane bank: the next power of two above the 1344 used |
| `NN_LAYER_ROWS` | (128, 128, 3) | outputs of each layer |
| `NN_LAYER_COLS` | (24, 128, 128) | inputs of each layer |
| `NN_LAYER_BASE` | (0, 192, 1216) | bank address of each layer's first word |
| `NN_LAYER_MULT`, `NN_LAYER_SHIFT` | (85134, 79912, 101045), (32, 32, 24) | each layer's rescale from accumulator units to the next grid |
| `NN_LAYER_ACT` | (`ACT_RELU`, `ACT_RELU`, `ACT_NONE`) | activation after each layer |
| `NN_LAYER_OUT_BITS` | (24, 24, 29) | saturation width of each hidden layer's output, then the raw output width |
| `NN_ROUND` | `HALF_AWAY` | rounding of every rescale (`fp_utils`) |

**Binary points** (fraction bits)

| constant | value | quantity |
|---|---|---|
| `NN_POS_FRAC` | 10 | position, reference, error, velocities: Q.10 nm |
| `NN_TAP_FRAC` | 12 | leaky averages and integral: Q.12 nm |
| `NN_COEF_FRAC` | 20 | error-memory decays and gains |
| `NN_INPUT_FRAC` | 12 | normalised network inputs |
| `NN_RAW_FRAC` | 24 | raw network output, the tanh input |
| `NN_TANH_FRAC` | 24 | tanh table values and slopes |
| `NN_OUTPUT_FRAC` | 16 | tanh output before the command scaling |
| `NN_CMD_FRAC` | 8 | command and hold feedforward: Q.8 DAC counts |
| `NN_HOLD_GAIN_FRAC` | 26 | hold feedforward gain, counts per nm |

**Signed widths** (bits)

| constant | value | meaning and range |
|---|---|---|
| `NN_INPUT_BITS` | 19 | normalised inputs saturate here: ±64 standard deviations at Q.12 |
| `NN_TAP_BITS` | 26 | error-memory state: ±8192 nm at Q.12 |
| `NN_RAW_BITS` | 29 | raw output plus integral, saturated: ±16 at Q.24, past tanh's table range of 8 |
| `NN_ACC_BITS` | 48 | lane accumulator and bias width (the DSP48E1's P register) |
| `NN_WEIGHT_BITS` | 16 | weight words |
| `NN_TANH_BITS` | 26 | tanh table words (`TANH_FRAC + 2`) |

**tanh table**

| constant | value | meaning |
|---|---|---|
| `NN_TANH_SEGMENTS` | 1024 | segments over [0, 8) |
| `NN_TANH_SEG_SHIFT` | 17 | low bits of a Q.24 magnitude within a segment: segment width 2^17 / 2^24 = 1/128 |
| `NN_TANH_END` | 16777212 | the output past the table (x ≥ 8): tanh(8) in Q.24 |

**Error soft clip** (error to error / clip and back, clip = 50 000 nm in the manifest)

| constant | value | meaning |
|---|---|---|
| `NN_CLIP_TO_MULT`, `NN_CLIP_TO_SHIFT` | 85899, 18 | Q.10 nm error to Q.24 units of the clip: 2^14 / 50 000 |
| `NN_CLIP_FROM_MULT`, `NN_CLIP_FROM_SHIFT` | 100000, 15 | Q.24 tanh back to Q.10 nm: 50 000 × 2^-14 |

**Error memory**

| constant | value | meaning |
|---|---|---|
| `NN_DECAY` | (997436, 1031245, 1041609) | per-average decay, Q.20: 0.9512, 0.9835, 0.9934, time constants of about 20, 60 and 150 ticks (2, 6 and 15 ms) |
| `NN_GAIN` | (51140, 17331, 6967) | per-average input gain, Q.20: exactly `2^20 - decay`, so a constant error settles each average to the error |
| `NN_INTEGRAL_GAIN` | 10486 | integral gain per tick, Q.20: 0.0100 |
| `NN_INTEGRAL_LIMIT` | 20480000 | integral clamp, Q.12: 5000 nm |

**Normalisation** (24 entries each, axis-major: slot s of axis a at `a × NN_SLOTS + s`)

| constant | meaning |
|---|---|
| `NN_INPUT_MEAN` | each slot's training mean, in the slot's own format |
| `NN_INPUT_MULT`, `NN_INPUT_SHIFT` | `2^(12 - slot frac) / std` as multiplier and shift: the slot onto Q.12 standard deviations |

**Integral output path, output stage**

| constant | meaning |
|---|---|
| `NN_INTEGRAL_MULT`, `NN_INTEGRAL_SHIFT` | per axis, the Q.12 integral tap to its share of the Q.24 raw output: the trained `integral_out` gain divided by half the axis' safe range, times 2^12 |
| `NN_SAFE_LO`, `NN_SAFE_HI` | per axis safe command range in DAC counts: (-1286, -2062, -1336) to (1271, 1054, 1520) |
| `NN_HOLD_GAIN` | 3 × 3 hold feedforward, row-major, Q.26 counts per nm: the command that holds the stage still at a reference. Diagonal 0.928, 1.115 and 1.037 counts per µm |

The input slots per axis, with their formats and the deployed axis-0 scaling, decoded from the constants:

| slot | name (`nn_manifest.json`) | source in `nn_controller` | input format | std (axis 0) |
|---|---|---|---|---|
| 0 | `velocity` | `vel` | Q.10 nm per tick | 118.8 nm |
| 1 | `reference_velocity` | `ref_vel` | Q.10 nm per tick | 118.8 nm |
| 2 | `error` | `clipped` | Q.10 nm | 100.0 nm |
| 3 | `command_residual` | `command - hold` | Q.8 counts | 284.0 counts, mean 2.97 counts |
| 4-6 | `leaky0`-`leaky2` | `taps(a × 4 + 0..2)` | Q.12 nm | 100.0 nm |
| 7 | `integral` | `taps(a × 4 + 3)` | Q.12 nm | 5000.0 nm |

The standard deviation follows from the constants as `std = 2^(shift + 12 - frac) / mult`, in the slot's own unit, where `frac` is the slot's fraction bits. For slot 0, `2^(21 + 12 - 10) / 70615` = 118.8 nm. The mean is `NN_INPUT_MEAN / 2^frac`, for example 761 / 2^8 = 2.97 counts for the axis-0 residual.

### Layer formats and how the exporter chooses them

Per layer k (`FixedPointController.from_checkpoint`):

- Weights are quantised per tensor: `w_scale = max|W| / 32767`, so every weight is a 16-bit integer and the largest is ±32767.
- The accumulator's unit is `in_scale × w_scale`, where `in_scale` is 2^-12 for layer 0 (the normalised inputs) and the previous layer's output scale after that. Biases are stored in accumulator units, 48 bits wide.
- A hidden layer's output scale is `ACT_HEADROOM × amax / (2^23 - 1)`, with `ACT_HEADROOM = 4.0` and `amax` the peak activation observed in training. Hidden activations are therefore 24-bit integers on a calibrated grid with a factor of four of headroom, not a fixed binary point. This is why the manifest's `output_frac` is `null` for hidden layers.
- The last layer's output scale is 2^-24, so its outputs are Q.24 in the network's normalised output units.
- `NN_LAYER_MULT(k) / 2^NN_LAYER_SHIFT(k)` is the ratio of accumulator unit to output unit.

### Weight bank layout

`mac_core` computes `G_LANES` rows of a matrix at once. Lane l holds the rows `g × G_LANES + l` for every group g, and all lanes share one read address. In bank words (`deploy/hdl.py`, `lane_banks`, and the header of `src/matrix_engine/mac_core.vhd`):

```
address(layer k, group g, column c) = NN_LAYER_BASE(k) + g × NN_LAYER_COLS(k) + c
lane l at that address holds        W_k[g × NN_LANES + l][c]      (zero past the last row)
```

For the deployed network:

| layer | rows × cols | groups of 16 | words per lane | base |
|---|---|---|---|---|
| 0 | 128 × 24 | 8 | 192 | 0 |
| 1 | 128 × 128 | 8 | 1024 | 192 |
| 2 | 3 × 128 | 1 | 128 | 1216 |
| total | | | 1344 | |

Layer 2 has three rows, so lanes 3 to 15 hold 128 zero words for it. Each `weights_lane<l>.mem` therefore has 1344 lines, and `NN_WEIGHT_DEPTH` is 2048, the next power of two. `nn_mlp` asserts at elaboration that every layer fits the depth, that each layer's columns equal the previous layer's rows, and that the widest sum fits the accumulator (`ACT_W + WEIGHT_W + ceil_log2(largest cols)` = 24 + 16 + 7 = 47 ≤ 48).

### Sub-configurations

**Network shape and lanes.** Rows, columns and bases are generics of `nn_mlp`. Any depth and any widths work, within the asserts above and one more: a layer with more rows than lanes needs at least `G_LANES` cycles per group, because `nn_dense` drains a captured group one row per cycle while the core computes the next (`gen_drain` in `src/nn/nn_mlp.vhd`). The lane count is an exporter option (`--lanes`, default 16) because it fixes the bank layout. More lanes cut the feed cycles roughly in proportion but cost one DSP48E1 and two weight banks each.

**Activation.** `nn_act_t` in `src/nn/nn_act_types.vhd` offers `ACT_NONE` (identity) and `ACT_RELU`. `nn_activation` is combinational and adds no latency. The exporter always writes ReLU after every hidden layer and `ACT_NONE` after the last. The tanh is not a layer activation in this design. It is built as `nn_pwl`, a piecewise-linear (**PWL**) function read from two tables, and used twice: to soft-clip the error in `nn_features` and to shape the output in `nn_output`. The enumeration has a `-- TODO` for more activations. Adding a tanh activation means a new `nn_act_t` value and a generate branch in `nn_activation` around `nn_pwl`. Because `nn_pwl` has a latency of `PWL_LATENCY` = 11 cycles, unlike the combinational ReLU, `nn_mlp`'s settle logic and `mlp_cycles` in `nn_report` would also need that latency added, and each tanh layer would cost one DSP48E1 and four RAMB18 (`pwl_dsp`, `pwl_bram18`). The exporter would also need to emit it.

**Feature set.** Fixed in hardware: four features then `NN_TAPS` error-memory taps per axis, wired in `gen_inputs` of `nn_controller`. `NN_TAPS` and the decays can change with a retrain (the error memory is generic), but the four features cannot without editing `nn_controller` and the exporter.

**Normalisation: in hardware or folded.** `nn_network` has a generic `G_NORMALISE`. With it true, `nn_normalise` maps each input onto the Q.12 grid before the first layer. With it false, the inputs are taken as they are, saturated to `ACT_BITS`, and the first layer has absorbed the normalisation: `W' = W / std` per column and `b' = b - W (mean / std)` (`deploy/network.py`, `FixedPointNetwork.from_module`). Folding saves the normalisation DSPs and the per-input constants. The exporter folds only when the input standard deviations span at most `FOLD_SPAN_BITS` = 2 bits and the raw inputs fit the input grid with the headroom (`can_fold`), because per-tensor 16-bit weights lose precision when columns are scaled very differently. The two fixtures `tb/nn/fixtures/network` and `tb/nn/fixtures/network_folded` are the same 6-20-12-3 network exported both ways: the folded one has `NET_NORMALISE := false`, unit multipliers and zero means, a different first-layer rescale (78579 / 2^23 instead of 86198 / 2^25), and different weights and biases. To keep timing identical, the unfolded load path in `nn_network` (`gen_load`) still spends one cycle per input and holds each for `SCALE_LATENCY` cycles, so a pass takes the same cycles either way.

The controller always builds `nn_network` with `G_NORMALISE => true`: its inputs mix Q.10 nm, Q.8 counts and Q.12 nm with standard deviations from about 100 nm to 5000 nm, a span far beyond two bits.

**De-normalisation.** `nn_network` can also map raw outputs back to physical units with `nn_denormalise` (`G_DENORMALISE`, generics `OUT_MULT`, `OUT_SHIFT`, `OUT_OFFSET`). The controller sets `G_DENORMALISE => false` and passes the raw Q.24 outputs to its own output stage, because the command is a nonlinear function of them. The standalone fixtures use de-normalisation.

### What to rebuild per retrain

Every value in `src/nn/generated` depends on the trained weights. Even when the shape is unchanged, the per-tensor weight scales move, so the layer rescales, the biases, the normalisation constants, the integral path and the hold gain all change. All of them are VHDL constants or BRAM initial contents fixed at synthesis.

| artefact | changes on a retrain | consumed at |
|---|---|---|
| `nn_consts.vhd` | always (scales, biases' units, normalisation, error memory, safe range, hold) | elaboration: widths, DSP sizing, `NN_TICK_CYCLES` |
| `weights_lane*.mem` | always | BRAM initial contents |
| `layer*_bias.mem` | always | BRAM initial contents |
| `tanh_values.mem`, `tanh_slopes.mem` | only if the tanh table format changes | BRAM initial contents |
| `nn_manifest.json` | always | not read by the hardware |
| bitstream | always | flashed to the PandA |

A retrain is therefore an image rebuild. In janus, `janus-motus image` stages a network from its library (`nn/controllers/<name>/hdl`): it copies `nn_consts.vhd` beside the NN block's code, the `.mem` files into `hdl/mem`, and writes `nn_paths.vhd` with the absolute path of that directory before Vivado runs (`src/janus_motus/image.py`: `stage` copies the files, `fpga` writes the path with `nn_paths_vhdl`). See [building-images.md](building-images.md). Even with the live loader of the next sections wired up, only the weight banks could change at run time, so a live reload would need an export that pins every other constant.

## The PandA block

`nn_block` is the entity the PandA framework instantiates. It has no generics in use (the PandA wrapper passes none), so it finds its `.mem` files through `NN_MEM_DIR` in `src/nn/nn_paths.vhd`, which is empty in the repository and written by the image build. Simulations pass `MEM_DIR` directly.

### Fields (`configs/nn.block.ini`)

| field | type | port | meaning |
|---|---|---|---|
| `INIT` | `bit_mux` | `init_i` | reset: outputs to zero at once and while high |
| `TICK` | `bit_mux` | `tick_i` | servo tick: one update per rising edge |
| `ENABLE` | `bit_mux` | `enable_i` | high: the network drives OUT. Low: OUT holds HELD |
| `POS0`-`POS2` | `pos_mux` | `pos0_i`-`pos2_i` | axis position, encoder counts |
| `REF0`-`REF2` | `pos_mux` | `ref0_i`-`ref2_i` | axis reference position, encoder counts |
| `HELD0`-`HELD2` | `pos_mux` | `held0_i`-`held2_i` | command held while disabled, DAC counts |
| `REST0`-`REST2` | `param int` | `rest0`-`rest2` | rest position, encoder counts: the frame the network was trained in |
| `GEN` | `read` | `gen` | weight generation (the built-in set is 0) |
| `STATUS` | `read` | `status` | bit 0 busy, bit 1 loader error, bit 2 tick overrun |
| `OUT0`-`OUT2` | `pos_out` | `out0_o`-`out2_o` | axis command, DAC counts |
| `VALID` | `bit_out` | `valid_o` | pulses when an enabled tick's command is out |

`test_fields_and_ports_agree` in `tb/nn/test_nn_block.py` checks that every field has a port and every port but `clk_i` has a field.

### Conversion from counts

The **position bus** carries 32-bit words. Each of POS, REF and REST passes through `nm_conversion` (`src/conditioning/nm_conversion.vhd`), the same conversion the LQR uses: the count is multiplied by `pv_scale(0.256)` = round(0.256 × 2^15) = 8389 in a DSP and rounded half away from zero by 5 bits to Q.10 nm, saturated to `LANE_A_W` = 42 bits. One count is the interferometer's 0.256 nm, so the factor is 8389 / 32768 = 0.25601 nm, an error of 46.7 ppm. The conversion has three register stages (input, product, rounded output), so `nn_block` delays `TICK` by `CONV_LATENCY` = 3 cycles in `tick_dly`. The controller therefore samples exactly the positions present on the bus at the tick edge. REST is a parameter and rarely written, but its conversion uses the same registered multiply so that it meets timing. That is nine `nm_conversion` instances, each a DSP-mapped 32 × 15-bit product (attribute `use_dsp` on `prod_r`).

HELD is in DAC counts. `to_cmd` saturates it to ±32767 (`2^(NN_DAC_W - 1) - 1`), shifts it left by `NN_CMD_FRAC` to Q.8 counts in 24 bits, and registers it.

### Outputs and tie-offs

OUT0-2 carry `dac_o`, the controller's command rounded half away to whole counts and saturated to 16 bits, sign-extended to 32 bits. `VALID` is the controller's `valid_o`. `GEN` is the 16-bit generation from the weight banks, zero-extended. `STATUS` is `status_o` (below).

The weight-loader inputs are tied off: `w_start_i`, `w_valid_i` and `w_commit_i` are `'0'` and `w_word_i` is zero. A retrained network therefore means a rebuilt image. There is no trip logic in the block: the watchdog that hands the stage back is outside the controller and shared by every controller.

## The data path of one tick

```
 POS,REF,REST (counts) --nm_conversion (3 cyc)--> Q.10 nm         HELD (counts) --> Q.8 counts
                                   |
                         nn_controller, on TICK:
                         pos = POS - REST, ref = REF - REST
                                   |
   +-------------------------------v------------------------------------------------+
   | FEATURES (nn_features, 30 cycles)                                              |
   |   vel = pos - pos_prev        ref_vel = ref - ref_prev                         |
   |   clipped = 50 um * tanh((ref - pos) / 50 um)      [scale pipe, PWL, scale pipe] |
   |   hold = clamp(HOLD_GAIN x ref, SAFE_LO..SAFE_HI)  [3x3 MACs in a scale pipe]  |
   +-------------------------------v------------------------------------------------+
   | MEMORY (nn_error_memory, 19 cycles)                                            |
   |   leaky_k = DECAY_k * leaky_k + GAIN_k * clipped      (k = 0, 1, 2)            |
   |   integral = clamp(integral + INTEGRAL_GAIN * clipped, +-5000 nm)              |
   +-------------------------------v------------------------------------------------+
   | NETWORK (nn_network, 1538 cycles)                                              |
   |   24 inputs: per axis vel, ref_vel, clipped, command - hold, 4 taps            |
   |   nn_normalise -> nn_mlp: 24 -> 128 ReLU -> 128 ReLU -> 3 (Q.24 raw)           |
   +-------------------------------v------------------------------------------------+
   | OUTPUT (nn_output, 31 cycles)                                                  |
   |   x = sat29(raw + INTEGRAL_MULT * integral)                                    |
   |   command = clamp(hold + side_limit * tanh(x), SAFE_LO..SAFE_HI)               |
   +-------------------------------v------------------------------------------------+
                                   |
        command (Q.8 counts) --> dac = round, saturate 16 bits --> OUT0-2, VALID pulse
```

### The sequencer

`nn_controller` runs a five-state machine: `IDLE`, `FEATURES`, `MEMORY`, `NETWORK`, `OUTPUT`. In `IDLE`, a tick latches `pos = pos_i - rest_i` and `ref = ref_i - rest_i` for every axis, the rest-frame inputs the network was trained on. If `enable_i` is high it pulses `features_start` and moves to `FEATURES`. Each later state waits for its stage's `done`, pulses the next stage's start and moves on. In `OUTPUT`, on `output_done`, it stores the new command, copies `pos` and `ref` into `pos_prev` and `ref_prev`, pulses `valid_o` and returns to `IDLE`. Each hand-over costs `STAGE_HANDSHAKE` = 2 cycles (the registered start, and the stage seeing it), counted in `NN_TICK_CYCLES`.

All stages share one design pattern: issue one item per cycle into an `nn_scale_pipe`, tag it with its index and a last flag, and collect results as they leave. This keeps each stage to one DSP-mapped multiplier (or one pair) and every pipeline stage to at most one carry chain, so the whole runs at the 125 MHz PandA clock.

### The scale pipe

`nn_scale_pipe` computes `y = saturate(rescale((a + b) × m, SHIFT) + c, OUT_BITS)` with one result per cycle, `SCALE_LATENCY` = 7 cycles after its operands:

| stage | operation |
|---|---|
| 1 | `sum = a + b` (one bit wider) |
| 2 | `sum_r`, `m_rr`: the DSP48's input registers |
| 3 | `prod = sum_r × m_rr` |
| 4 | `prod_r`: the DSP48's output register |
| 5 | `rescale(prod_r, SHIFT)`: round by `ROUNDING` |
| 6 | `+ c`, the offset |
| 7 | saturate to `OUT_BITS`, stored in `OUT_W` |

A tag travels alongside. When entries have different shifts (normalisation, integral path, de-normalisation), `common_mults` in `nn_report` scales each multiplier by `2^(max shift - its shift)` so one shift and one rounding serve every entry. This is exact, because rounding `x × m / 2^s` depends only on the value, which scaling numerator and denominator by the same power of two leaves unchanged.

### Stage 1: features (`nn_features`)

On `start_i` it registers, per axis, `error = ref - pos`, `vel_o = pos - pos_prev` and `ref_vel_o = ref - ref_prev`: first differences in Q.10 nm per tick. The training reference velocity is a central difference, the board's is a backward difference (noted in `deploy/fixed_point.py`). Two paths then run side by side.

**Hold feedforward.** Nine products `HOLD_GAIN(ax, col) × ref(col)` are issued one per cycle into a scale pipe with no shift and no saturation (the product is exact, `SUM_W = POS_W + GAIN_W + N_AXES` = 42 + 18 + 3 = 63 bits). Each axis' three products are summed from its first, rounded once by `HOLD_SHIFT = NN_HOLD_GAIN_FRAC + NN_POS_FRAC - NN_CMD_FRAC` = 28 bits to Q.8 counts, and clamped to `SAFE_LO..SAFE_HI` (shifted to Q.8). The hold is the static command that holds the stage at the reference: on this flexure stage a constant command offset is a position, so this term carries most of the command and the network learns the residual dynamics around it.

**Soft clip of the error.** Each error goes through three blocks in turn. A scale pipe by `NN_CLIP_TO_MULT / 2^NN_CLIP_TO_SHIFT` moves it onto Q.24 units of the 50 µm clip, saturated to `PWL_IN_W` = 29 bits. `nn_pwl` applies the tanh. A scale pipe back by `NN_CLIP_FROM_MULT / 2^NN_CLIP_FROM_SHIFT` returns it to Q.10 nm, wide enough (`BACK_W` = 26 + 18 + 2 bits) never to saturate. The result `clipped = 50 000 nm × tanh(error / 50 000 nm)` is the error with large excursions compressed. The clipped error, not the raw error, feeds the network and the error memory.

Cycles (`features_cycles`): the hold path takes 9 + 7 + 3 = 19, the clip path 3 + 7 + 11 + 7 + 1 = 29, and `done_o` comes one cycle after the later, so 30.

### Stage 2: error memory (`nn_error_memory`)

Per axis, `N_TAPS - 1` = 3 leaky averages and one clamped integral of the clipped error, state in Q.12 nm (`NN_TAP_FRAC`), 26 bits wide:

```
average(k) <- DECAY(k) × average(k) + GAIN(k) × clipped        k = 0, 1, 2
integral   <- clamp(integral + INTEGRAL_GAIN × clipped, ±INTEGRAL_LIMIT)
```

`update_i` samples the three errors, then one tap is issued per cycle (12 taps) into a pipeline built around one pair of multipliers: `error × coefficient` (42 × 21 bits) and `state × decay` (26 × 21 bits). Both products are aligned to the finer binary point (`COMMON = max(10, 12) + 20 = 32` fraction bits), summed, rounded once by `DROP = 32 - 12 = 20` bits, the integral adds its old state and is clamped, and the state is saturated to `NN_TAP_BITS` and written. `MEMORY_LATENCY` = 7 stages follow the issue, so the stage takes 12 + 7 = 19 cycles. `taps_o` is axis-major: tap k of axis a at `a × NN_TAPS + k`. `clear_i` (driven by the controller on every disabled tick) and `init_i` empty the state.

Rounding each tick gives each average a small dead band: within half an LSB over `1 - decay` of its input it stops moving, about 0.02 nm at Q.12 (comment on `TAP_FRAC` in `deploy/fixed_point.py`). Range: the clipped error can reach ±50 000 nm but the 26-bit Q.12 state saturates at ±8192 nm, so the averages saturate for errors beyond about 8 µm. The integral is clamped well inside that, at ±5000 nm. The integer model saturates identically, so the hardware and the vectors agree.

### Stage 3: the network (`nn_network`)

**Input assembly.** `gen_inputs` in `nn_controller` builds `net_in`, 24 entries of `NN_FEATURE_W` = 48 bits, axis-major: `vel`, `ref_vel`, `clipped`, `command - hold`, then the four taps. The **command residual** is last tick's command minus this tick's hold, in Q.8 counts. It tells the network how far the command it last issued sits from the static hold, which is the state a bumpless take-over sets up (see [Enable, INIT and bumpless take-over](#enable-init-and-bumpless-take-over)).

**Normalisation** (`nn_normalise`). Each input k becomes `(x(k) - MEAN(k)) × MULT(k) / 2^SHIFT(k)`, rounded half away, saturated to `NN_INPUT_BITS` = 19 bits and stored in 24 (`ACT_W`). The mean enters as the scale pipe's `b` operand, negated, so the subtraction is the pipe's first stage. All 24 shifts are brought to the largest, 29, which widens the multipliers to `common_mult_w` = 26 bits (118129, 18 bits, shifted up by 8). One input is issued per cycle and written into the first layer's input buffer `SCALE_LATENCY` later, so normalisation takes 24 + 1 + 7 = 32 cycles.

**The MLP** (`nn_mlp`). A **multilayer perceptron** (MLP) is a chain of dense layers, each `y = act(W x + b)`. `nn_mlp` runs all three layers on one shared `mac_core` with 16 lanes. Each lane is a `mac_lane` with its own double-buffered weight bank (`bram_buffer`, two `bram_store`s of 2048 × 16 bits). One **lane** is one multiply-accumulate chain: per cycle it multiplies the broadcast input `x[c]` by its own weight and accumulates. Activations are 24 bits and weights 16 bits, so each product fits one DSP48E1 (25 × 18): `lane_cells(24, 16)` = 1, the lane needs no combining tree, and `mac_drain_cycles` = `MAC_PIPE_CYCLES` + 0 = 4.

For each layer the sequencer starts a core job with the layer's rows, columns and base address. Per group of 16 rows the core spends `cols` feed cycles, 4 drain cycles and one capture cycle, then presents 16 sums at once on `res_o`. Each layer's input comes from its own `bram_store` buffer: the normalised inputs for layer 0 (24 × 24 bits) and the previous layer's activations after that (128 × 24 bits each), read with the BRAM's two-cycle latency (`G_X_LAT => 2`), which is exactly when the weight arrives. A committed bank swap lands only as layer 0 starts (`core_new_pass` high for layer 0 only), so a pass never mixes old and new weights.

The MAC work per tick is 24 × 128 + 128 × 128 + 128 × 3 = 19 840 multiply-accumulates in 1344 feed cycles across 16 lanes: 92 % lane occupancy while feeding (the three-row output layer uses 3 of 16 lanes).

**Dense output stage** (`nn_dense`). One per layer, enabled while its layer owns the core. It captures a group of 16 sums, then issues one row per cycle: it addresses that row's bias in its `bram_store` (`ROWS` × 48 bits, initialised from `layer<k>_bias.mem`), waits `PIPE` = 3 cycles for the bias (registered address plus two read registers), and sends sum and bias through a scale pipe that adds them (`SUM_W` = 49 bits), multiplies by `LAYER_MULT(k)`, rounds by `LAYER_SHIFT(k)` and saturates. A group of 16 drains in 16 cycles, overlapped with the core's next group. Hidden layers saturate to `NN_LAYER_OUT_BITS(k)` = 24 bits. The last layer saturates to the `nn_mlp` generic `OUT_W`, which the controller sets to `NN_NET_W` = `NN_RAW_BITS + 8` = 37 bits. The 29-bit saturation of the raw output happens later, after the integral is added.

**Activation** (`nn_activation`, `nn_relu`). ReLU is `y = 0` when the sign bit is set, else `x`: combinational, no latency. Applying ReLU after the rescale, as the hardware does, equals applying it before, as the training model does, because the rescale multiplier is positive and half-away rounding preserves sign. Hidden outputs are written into the next layer's input buffer by row.

Cycles (`mlp_cycles`): per layer, `groups × (cols + 4 + 1) + tail + 6 + SCALE_LATENCY`, where `tail` is the last group's row count and the overhead covers the core's start register, the dense stage's three-edge pipe and scale pipe, its going idle, the `SETTLE` cycle and the next start. One `FINISH` cycle closes the pass.

| layer | groups × (cols + 5) | tail | overhead | cycles |
|---|---|---|---|---|
| 0 | 8 × 29 = 232 | 16 | 13 | 261 |
| 1 | 8 × 133 = 1064 | 16 | 13 | 1093 |
| 2 | 1 × 133 = 133 | 3 | 13 | 149 |
| finish | | | | 1 |
| MLP total | | | | 1504 |

The network stage is normalisation 32 + handshake 2 + MLP 1504 = 1538 cycles (`network_cycles`).

### Stage 4: output (`nn_output`)

Per axis, issued one axis per cycle:

1. **Integral path** (scale pipe `u_total`): `x = raw + integral × INTEGRAL_MULT / 2^INTEGRAL_SHIFT`, the integral tap (Q.12) scaled onto the Q.24 raw output, with the raw output entering as the pipe's offset `c`, then saturated to `NN_RAW_BITS` = 29 bits. The shifts (20, 21, 20) are brought to 21, giving 19-bit multipliers. This path gives the loop integral action from the start of training, beside the MLP, rather than relying on the network learning to read the integral input.
2. **Shaping**: `nn_pwl` computes tanh(x) in Q.24, then it is rounded to Q.16 (`NN_OUTPUT_FRAC`) by 8 bits.
3. **Side limit**: if the shaped value is non-negative the limit is `SAFE_HI(axis)`, otherwise `-SAFE_LO(axis)`, so each sign scales to its own side of the asymmetric safe range.
4. **Command** (scale pipe `u_command`): `shaped × limit`, rounded by `NN_OUTPUT_FRAC - NN_CMD_FRAC` = 8 bits to Q.8 counts, plus `hold` as the offset. The pipe is wide enough (`CMD_WIDE_W` = 26 + 1 + 14 + 1 = 42 bits) never to saturate.
5. **Clamp** to `SAFE_LO..SAFE_HI` (in Q.8) and written to `command_o`.

So the command is `clamp(hold + limit_side × tanh(raw + k_i × integral), safe range)`. The tanh bounds the network's contribution to the safe range, and the final clamp bounds the sum with the hold. Cycles (`output_cycles`): 3 + 7 + 11 + 3 + 7 = 31.

### The tanh unit (`nn_pwl`)

`nn_pwl` evaluates an odd function (only `G_ODD => true` is implemented, asserted) from two BRAM tables of `SEGMENTS` words. With the deployed constants:

1. Stage 1: take the magnitude of the 29-bit Q.24 input. Its bits above `SEG_SHIFT` = 17 are the segment index (segment width 1/128). An index of 1024 or more (|x| ≥ 8) sets a `beyond` flag. The low 17 bits are the offset within the segment. The sign is kept.
2. Stages 2-3: read `value` and `slope` (two-cycle BRAM read).
3. Stages 4-10: a scale pipe computes `value + slope × offset / 2^24`, rounded half away. The assert `SEG_SHIFT <= IN_FRAC` keeps a segment within one unit of input, so the step stays within a slope and the 27-bit result never saturates.
4. Stage 11: replace the result with `END_VALUE` if beyond the table, restore the sign, saturate to 26 bits.

`PWL_LATENCY` = 3 + 7 + 1 = 11 cycles, fully pipelined. Costs: one multiply of 26 × 18 bits (2 DSP48E1, `pwl_dsp`) and two 1024 × 26-bit tables (2 RAMB18 each, `pwl_bram18`). The values are `round(tanh(i / 128) × 2^24)` and the slopes `round((tanh((i+1)/128) - tanh(i/128)) × 128 × 2^24)` (`tanh_table` in `deploy/fixed_point.py`). For example the first value word is 0 and the first slope 0x0fffeab (0.99998 in Q.24), and the second value is 0x001fffd, tanh(1/128) in Q.24. `NN_TANH_END` is the last segment's value plus its full slope, rounded: 16777212.

### Command, DAC word and VALID

The controller keeps the command in Q.8 counts, 24 bits (`NN_CMD_W`), and uses it as next tick's residual input, before any DAC rounding. `dac_o` is `saturate(round_half_away(command, 8), 16)` per axis, combinational from the command register. The command register changes in only three places: `OUTPUT` on an enabled tick (the new command, with a `valid_o` pulse), `IDLE` on a disabled tick (`held_i`, no `valid_o`), and `init_i` (zero).

### Fixed-point formats along the path

| signal | width | format | range |
|---|---|---|---|
| bus POS, REF, REST, HELD | 32 | integer counts | ±2^31 |
| `pos`, `ref`, `vel`, `ref_vel`, `clipped` | 42 (`NN_POS_W`) | Q.10 nm | ±2.1 m (ample) |
| clip input to tanh | 29 | Q.24 clip units | ±16 |
| `hold`, `command` | 24 (`NN_CMD_W`) | Q.8 counts | ±32 768 counts, clamped to the safe range |
| `taps` | 26 (`NN_TAP_BITS`) | Q.12 nm | ±8192 nm |
| `net_in` | 48 (`NN_FEATURE_W`) | each slot's own format | |
| normalised inputs | 19 in 24 | Q.12 standard deviations | ±64 |
| hidden activations | 24 (`NN_ACT_W`) | calibrated per layer, ReLU so ≥ 0 | 4 × training peak |
| weights | 16 | per-tensor scale | ±32 767 |
| lane sums, biases | 48 | accumulator units of the layer | |
| raw output (`net`) | 37 (`NN_NET_W`) | Q.24 normalised output | saturated to 29 bits after the integral |
| tanh output | 26 | Q.24 | ±1 |
| `dac_o` | 16 (`NN_DAC_W`) | whole counts | -32 768 to 32 767 |

## Timing

`NN_TICK_CYCLES` in `src/nn/nn_types.vhd` is the cycle count from the tick to `valid_o`, computed at elaboration from the same functions each block uses to report itself:

| part | function | cycles |
|---|---|---|
| features | `features_cycles(3)` = max(19, 29) + 1 | 30 |
| error memory | `error_memory_cycles(3, 4)` = 12 + 7 | 19 |
| network | `network_cycles(...)` = 32 + 2 + 1504 | 1538 |
| output | `output_cycles(3)` = 3 + 14 + 11 + 3 | 31 |
| hand-overs | `NN_STAGES × STAGE_HANDSHAKE` = 4 × 2 | 8 |
| total | | **1626** |

At 125 MHz (`MASTER_CLK_HZ` in `src/boards/*/panda_consts.vhd`) that is 13.0 µs, 13 % of the 100 µs servo period at the trained rate of 10 kHz (`NN_SERVO_HZ`). The network's MAC feed is 1344 of those cycles, so the lane count is the main lever on latency. `nn_controller` fails elaboration if `NN_TICK_CYCLES > SERVO_CYCLES` and prints a report line `nn_controller total: <cycles> cycles, <dsp> DSP48E1, <bram18> RAMB18`. `SERVO_CYCLES` only feeds this check and report. The tick period actually used is whatever drives `TICK`, and ticks closer together than the tick time are dropped and flagged as overruns. The highest tick rate is about 125 MHz / 1627, or 76.8 kHz, but the network was trained at 10 kHz, and its velocities and error-memory time constants are per tick, so the tick rate must stay at 10 kHz.

From a `TICK` edge on the PandA to `VALID`, `nn_block` adds its 3-cycle conversion delay. The command then waits on the bus for the next stage of the chain (OUTENC, then the CK3M's servo cycle). The test `replay_vectors` in `tb/nn/test_nn_controller.py` measures every enabled tick and asserts that the worst equals the reported `NN_TICK_CYCLES`.

## Resources

`NN_DSP` and `NN_BRAM18` in `src/nn/nn_types.vhd` total each block's cost function from `src/nn/nn_report.vhd`. `dsp_count(a_w, b_w)` is `num_chunks(a_w, 25) × num_chunks(b_w, 18)` (`src/global/cost_utils.vhd`): the DSP48E1 slices one signed multiply of those widths needs. `num_chunks(w, p)` (`src/global/num_utils.vhd`) is 1 for w ≤ p, otherwise 1 + (w - 2) / (p - 1) in integer division: one signed p-bit slice and unsigned (p - 1)-bit slices for the rest. `bram18_count` picks the cheapest 7-series aspect ratio.

| block | multiplies | DSP48E1 |
|---|---|---|
| `nn_features` | hold 42 × 18, clip in 42 × 18, clip out 26 × 18 | 2 + 2 + 2 = 6 |
| `nn_error_memory` | state 26 × 21, error 42 × 21 | 4 + 4 = 8 |
| `nn_normalise` | 49 × 26 | 4 |
| `mac_core` lanes | 16 × (24 × 16) | 16 |
| `nn_dense` × 3 | 49 × 18 each | 6 |
| `nn_output` | integral 26 × 19, command 26 × 14 | 4 + 2 = 6 |
| `nn_pwl` × 2 | 26 × 18 each | 4 |
| total `NN_DSP` | | **50** |

| block | memories | RAMB18 |
|---|---|---|
| weight banks | 16 lanes × 2 banks × 2048 × 16 | 64 |
| input buffers | 24 × 24, 128 × 24, 128 × 24 | 1 + 1 + 1 = 3 |
| bias stores | 128 × 48, 128 × 48, 3 × 48 | 2 + 2 + 2 = 6 |
| tanh tables | 2 units × 2 tables × 1024 × 26 | 8 |
| total `NN_BRAM18` | | **81** |

The nine `nm_conversion` multipliers in `nn_block` (32 × 15 bits, two DSP48E1 each by the same counting rule, 18 in all) are outside `NN_DSP`. These are estimates from widths. `bram_store` sets `ram_style` to `"block"`, so even the three-word bias store takes a block RAM, but Vivado may pack or split multipliers differently and remove memories nothing reads. Half the weight-bank BRAM (32 RAMB18) is the idle bank that only a run-time loader would use. In the 0.2.0 image (Vivado post-route utilisation) the block used 75 DSP48E1 (48 in `nn_controller`, 3 in each `nm_conversion`) and 23 RAMB36 + 3 RAMB18, which is 49 RAMB18 equivalents: 32 below `NN_BRAM18`, one weight bank per lane, so Vivado dropped the idle banks. See [dsp-and-bram.md](dsp-and-bram.md).

## Enable, INIT and bumpless take-over

**Disabled ticks.** While `ENABLE` is low, each tick still latches `pos` and `ref`, and also copies them into `pos_prev` and `ref_prev`, sets `command <= held_i` and pulses `memory_clear`. No stage runs and `valid_o` stays low. The block's output therefore follows HELD from the first disabled tick, and the controller holds a consistent "previous sample" and an empty error memory.

**The first enabled tick.** It uses the last disabled tick's samples as `pos_prev` and `ref_prev`, so its velocities are real measured differences, not a jump from zero. The error memory starts empty, and the command residual is `held - hold`, the offset between whatever was holding the stage and the network's static hold. This is the same take-over state the integer model starts from (`initial_state` in `deploy/fixed_point.py`, and the take-over line of each vector file), which the network was trained to handle. The command register keeps the held value until the first enabled tick finishes, so the output does not change during the 1626-cycle computation. The hand-over is **bumpless** in this sense: no step caused by stale state, and the first network command is the trained response to the true current state. It is not guaranteed to equal HELD.

**Dropping ENABLE.** The next tick is a disabled tick: the output returns to HELD at once and the error memory clears.

**INIT.** `init_i` high zeroes `command`, and so `dac_o` and OUT, on the next clock edge, and keeps it zero for as long as it is high, overruling HELD and ignoring ticks. It returns the sequencer to `IDLE`, clears the error memory, resets every stage's pipeline flags and clears the sticky status bits. It does not clear `pos_prev` and `ref_prev`, and it does not touch the weight banks: weights loaded at run time and the active bank selection survive `init_i` (`bram_buffer` has no reset). After INIT falls the output stays at zero until the next tick. The recommended sequence, which janus follows (its `docs/nn-controllers.md`), is INIT low with ENABLE low so that ticks track the inputs and output HELD, then switch the amplifier outputs to the block, then raise ENABLE. Enabling straight after INIT, without a disabled tick, would take `pos_prev` from before the reset and a residual of `0 - hold`.

**The watchdog** is outside the block. `init_i` is the controller's own kill switch: `init_is_a_kill_switch` in `tb/nn/test_nn_controller.py` checks that the command and DAC word are zero on the edge after INIT rises, stay zero through ticks with ENABLE high, and that a disabled tick after release outputs HELD.

## STATUS, GEN and VALID

`STATUS` comes from `export_status_reg` (`src/lqr/export_status_reg.vhd`), shared with the LQR's state export:

| bit | name | behaviour |
|---|---|---|
| 0 | busy | live: high while the sequencer is not in `IDLE` (a tick in progress). Either value is normal |
| 1 | error | sticky: the weight loader refused a word or a commit. Cannot set in the PandA build, where the loader is tied off |
| 2 | overrun | sticky: a tick arrived while a tick was in progress and was dropped |
| 31-3 | | zero |

The sticky bits clear only on `init_i`. A tick arriving on the same edge that the `OUTPUT` state completes is still an overrun, because the state is not yet `IDLE`.

`GEN` is the weight generation: the 16-bit count in lane 0's `bram_buffer`, incremented each time a committed bank swap lands (all lanes swap on the same edge). The built-in weights are generation 0, and in the PandA build GEN always reads 0.

`VALID` pulses for one cycle when an enabled tick's command is on OUT. Disabled ticks do not pulse it.

## Run-time weight loading

The design has a complete path for replacing the weights while the controller runs, short of a PandA interface to drive it. It is built and tested, but tied off in `nn_block`.

### The loader interface (`nn_weight_loader`)

| port | direction | meaning |
|---|---|---|
| `start_i` | in | begin an image: lane 0, address 0, image incomplete |
| `word_i` | in | one 16-bit weight word |
| `word_valid_i` | in | one-cycle strobe: write `word_i` |
| `commit_i` | in | one-cycle strobe: request the swap |
| `wr_lane_o`, `wr_addr_o`, `wr_data_o`, `wr_en_o` | out | one write to the idle bank of one lane |
| `commit_o` | out | the commit, passed on when the image is complete |
| `error_o` | out | one-cycle pulse: a refused word or commit |

The stream is the whole image in lane order: lane 0's 2048 words in address order, then lane 1's, through lane 15, which is `G_LANES × DEPTH` = 32 768 words: each `weights_lane<l>.mem` padded with zeros to 2048 words, concatenated. After the last word the image is complete and further words are refused. A commit is passed on only if the image is complete, and only once. A commit before completion or a second commit is refused with `error_o`, and the idle bank stays unused until a fresh image completes. Only weights are replaced: biases, scales, normalisation and tables are built in (header of `src/nn/nn_weight_loader.vhd`).

### The double buffer (`bram_buffer`)

Each lane's bank is a `bram_buffer` of two `bram_store`s. The active one is read every cycle by the core, the other receives writes. Only the buffer active after configuration is initialised from the `.mem` file (`init_for` in `src/matrix_engine/bram_buffer.vhd`). A `commit_i` sets a pending flag. The swap happens on `pass_start_i` with the flag set: `mac_core` raises it on the edge after a `start_i` with `new_pass_i` high, and `nn_mlp` sets `new_pass_i` for layer 0 only. On the swap the active index flips, the flag clears and the generation increments. A pass therefore always completes on one set of weights.

### The handshake, end to end

1. Wait until `GEN` has its expected value (no swap pending).
2. Pulse `start_i`.
3. Stream 32 768 words with `word_valid_i`.
4. Wait at least one cycle after the last word, then pulse `commit_i`. The loader registers completion on the last word's edge, so a commit on that same edge is refused.
5. Wait for `GEN` to increment. The swap lands at the start of the next network pass, which only happens on an enabled tick. While the controller is disabled a committed swap stays pending.
6. Only then start the next image. The loader does not stop a new image after a commit whose swap has not landed, and `bram_buffer` would then write into the bank that is about to become active. The generation counter is the writer's guard against this (the A-B-A problem the comments in `bram_buffer` describe).

Other details: a `word_valid_i` on the same cycle as `start_i` is dropped without an error. `init_i` resets the loader's position but neither the banks nor a pending swap.

### What is tied off in the PandA build

`nn_block` ties `w_start_i`, `w_valid_i` and `w_commit_i` to `'0'` and `w_word_i` to zero. The loader, the idle banks (32 RAMB18) and the swap logic are still in the design, although Vivado removed the idle banks from the 0.2.0 image (see [Resources](#resources)). GEN reads 0 and STATUS bit 1 never sets. Weights are baked from `.mem` at synthesis.

### The path to a live loader

The LQR block already exposes the same kind of double-buffered bank to PandA (`src/lqr/a3_m3_vel_prev_uprev_sp2_aff_exp/lqr.block.ini`): a `table short` field (`GAINS`) whose `GAINS_START_WSTB` and `GAINS_DATA_WSTB` write strobes stream words into the inactive bank, a `write action` field (`COMMIT`) whose strobe requests the swap, and a `GEN` read field. The NN equivalent would be:

1. Add a `table short` field (for example `WEIGHTS`) to `configs/nn.block.ini` and its ports to `nn_block`. Map `WEIGHTS_START_WSTB` to `w_start_i`, `WEIGHTS_DATA_WSTB` to `w_valid_i` and the low 16 bits of `WEIGHTS_DATA` to `w_word_i`.
2. Add a `write action` field (for example `COMMIT`) and map its strobe to `w_commit_i`.
3. On the server side, write the 32 768-word image, commit, and poll GEN, following the handshake above. The image must come from an export of the same shape (`NN_LAYER_ROWS`, `NN_LAYER_COLS`, `NN_LANES`, `NN_WEIGHT_DEPTH`).
4. Make the export pin everything else. Since a retrain changes each layer's weight scale, and with it the biases and `NN_LAYER_MULT`, a weight-only reload is only correct if the exporter keeps the built-in scales, biases, normalisation and hold (for example by fine-tuning with frozen scales). Otherwise the biases and rescales would also need loadable memories: the bias stores in `nn_dense` are `bram_store`s with their write ports tied to zero, and the rescales are generics.

The words could be packed two per 32-bit table word to halve the transfer, at the cost of a small unpacker in front of the loader.

## Testing

All benches run under GHDL with cocotb (`scripts/run_cocotb_tests.sh`, or `python -m pytest tb/nn/...`). See [testing.md](testing.md).

| bench | checks |
|---|---|
| `test_nn_controller.py` (`nn_controller_tw.vhd`) | replays every vector file in `tb/nn/vectors` through the controller bit for bit (command and DAC word every tick), asserts no error or overrun, and that the worst tick time equals `NN_TICK_CYCLES`. `init_is_a_kill_switch` checks INIT, HELD and resumption |
| `test_nn_block.py` (`nn_block_tw.vhd`) | the ini fields against the entity ports. The block in counts beside a bare `nn_controller` fed the same samples converted in Python and ticked 3 cycles later: equal DAC words for 40 enabled ticks (`NN_BLOCK_TICKS`), with a non-zero rest. INIT zeroes the outputs |
| `test_nn_network.py` | random `nn_network` configurations (with and without normalisation and de-normalisation, depths, sizes, lanes, both rounding modes) against a reference forward pass, and the two exported fixtures `network` and `network_folded` against their recorded outputs |
| `test_nn_mlp.py` | random MLPs, and a weight reload: a commit during a pass swaps only before the next pass, GEN goes from 0 to 1, and `init_i` does not revert the weights |
| `test_nn_weight_loader.py` | lane-by-lane, address-ordered writes, refusal of a partial commit, a word past the end and a second commit |
| `test_nn_error_memory.py`, `test_nn_normalise.py`, `test_nn_pwl.py` | each block against a Python reference over random seeds |

**Vectors** (`tb/nn/vectors/*.txt`) are written by `export-fpga --vectors`: closed-loop runs of the integer model on the trained plant model under measured sensor and actuator noise, one row each of the suite cases "hold near rest", "hold far", "PID-scale move 200 um", "line" and "spiral". Each file has a take-over line (previous position, previous reference, held command) and then one line per tick: position and reference in Q.10 nm, expected command in Q.8 counts and DAC word in counts. The files in the repository hold a take-over line and 499 ticks each. `NN_VECTOR_DIR` points the benches at another directory.

**Fixtures** (`tb/nn/fixtures/network*`) are written by `write_network_hdl` (`deploy/network.py`): `nn_network_consts.vhd` (package `nn_network_consts`, constants `NET_*`), lane-banked weights for 4 lanes with depth 128, bias files, and `network.json` with the integer description and 40 input and output vectors.

## Points to note

- `NN_LAYER_OUT_BITS(2)` = 29 is not used by the hardware: `nn_mlp` saturates the last layer to its `OUT_W` generic (`layer_width`), 37 bits here, and the 29-bit saturation is applied after the integral is added. The integer model does not saturate the last layer before that addition, so the two agree unless a raw output exceeds 37 bits.
- `nn_manifest.json` in `src/nn/generated` names `layer<k>_weights.mem` files, which are not written to that directory: `write_hdl` calls `write_manifest` with `memories=False` and writes the lane-banked `weights_lane<l>.mem` files instead.
- The tick rate must match the trained rate (10 kHz). Nothing in the hardware checks it.
- HELD is saturated to ±32 767 while `dac_o` can reach -32 768. Both are far outside any safe range.
- The `ENABLE` input is not delayed with the tick, so it is sampled three cycles after the `TICK` edge, when the delayed tick reaches the controller.
