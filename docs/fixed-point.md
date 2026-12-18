# Fixed-point foundations

This page describes the code every controller in this repository builds on: the board packages that select the target FPGA (`src/boards/panda1`, `src/boards/panda2`), the global packages and blocks (`src/global`), and the input conditioning that turns encoder counts into nanometres (`src/conditioning`). It sets out the fixed-point conventions used throughout (how a Q format is written, where `sfixed` is and is not used, how values are rounded and saturated, and how widths are derived), explains the counts-to-nanometre conversion and where each block applies it, and ends with a table of every shared package and its users. The matrix engine has its own page, [matrix-engine.md](matrix-engine.md), and the DSP and BRAM primitives are covered in [dsp-and-bram.md](dsp-and-bram.md). Terms are collected in [glossary.md](glossary.md).

## Where the shared code lives

| directory | contents | role |
|---|---|---|
| `src/boards/panda1/` | `panda_consts.vhd`, `panda_dsp.vhd` | the PandABox: Zynq-7000 XC7Z030, DSP48E1 |
| `src/boards/panda2/` | `panda_consts.vhd`, `panda_dsp.vhd` | the PandABox 2: Zynq UltraScale+ XCZU6CG, DSP48E2 |
| `src/global/` | `num_utils.vhd`, `fp_utils.vhd`, `cost_utils.vhd`, `global_subtypes.vhd`, `seq_divider.vhd` | integer and width helpers, rounding and saturation, resource estimates, the PandA port subtype, a sequential divider |
| `src/conditioning/` | `cond_consts.vhd`, `cond_input.vhd`, `nm_conversion.vhd`, `servo_div.vhd` | counts to nanometres, the LQR's state vector (position, velocity, previous position), the servo-rate tick |

Everything here is VHDL-2008 and is compiled into the single library `work`. The DSP primitive models used in simulation are analysed into a separate library `unisim` (see [dsp-and-bram.md](dsp-and-bram.md#simulation-models)).

## Board selection

Each board directory holds a package with the same name, `panda_consts`, and an entity with the same name, `panda_dsp`. A build picks its board by compiling exactly one board directory and no other, as the header of `src/boards/panda1/panda_consts.vhd` states:

```vhdl
-- One package per board, all named panda_consts: a build selects its board
-- by compiling src/boards/<board>/ and no other board's directory.
```

Every other file refers only to `work.panda_consts` and `work.panda_dsp`, so the same source builds for either board. The test scripts follow the same rule: `scripts/run_vhdl_tests.sh` and the cocotb harness `tb/cocotb_common.py` (which `scripts/run_cocotb_tests.sh` runs through pytest) read `PANDA_BOARD` (default `panda1`) and add only `src/boards/$PANDA_BOARD`, and `tb/cocotb_common.py` also reads the clock and DSP widths out of the chosen `panda_consts.vhd` with a regular expression so the Python models use the same numbers.

### `panda_consts`

| constant | panda1 | panda2 | meaning |
|---|---|---|---|
| `BOARD_NAME` | `"panda1"` | `"panda2"` | printed by test benches |
| `PANDA_PORT_SIZE` | 32 | 32 | width of a PandA position-bus word and register |
| `MASTER_CLK_HZ` | 125 000 000 | 125 000 000 | the PandA fabric clock |
| `MASTER_CLK_PERIOD` | 8 ns | 8 ns | its period, for test benches |
| `DSP_COEFF_W` | 25 | 27 | signed width of the DSP multiplier's A input |
| `DSP_DATA_W` | 18 | 18 | signed width of its B input |
| `DSP_ACC_W` | 48 | 48 | width of the DSP accumulator P |
| `DSP_ACCUM_GUARD` | 5 | 3 | `DSP_ACC_W - DSP_COEFF_W - DSP_DATA_W`: spare accumulator bits above one full-width product |

The only arithmetic difference between the boards is the multiplier width: the DSP48E1 multiplies 25 x 18 bits and the DSP48E2 multiplies 27 x 18. Every block that splits a wide multiply into DSP-sized pieces (the `mac_lane` of [matrix-engine.md](matrix-engine.md), and the cost estimates below) reads `DSP_COEFF_W` and `DSP_DATA_W`, so the number of DSP cells a multiply needs can change between boards while the results stay bit-identical. `DSP_ACCUM_GUARD` is declared on both boards but no file reads it.

The board each directory targets can be checked against the PandA framework fork in `panda-bridge`: `targets/pandabox/target_incl.tcl` sets `FPGA_PART xc7z030sbg485-1` and `targets/pandabox2/target_incl.tcl` sets `FPGA_PART xczu6cg-ffvc900-1-e`. janus stages only the `panda1` files into its images (`fpga/sources.toml` in janus lists `src/boards/panda1/panda_consts.vhd` and `src/boards/panda1/panda_dsp.vhd`), so `panda2` is exercised only by simulation today.

### `panda_dsp`

`panda_dsp` wraps one DSP slice (a **DSP48E1** on panda1, a **DSP48E2** on panda2: the hard multiply-accumulate blocks of 7-series and UltraScale+ devices) behind one interface: `acc_o = a_i * b_i` when `load_i` was high, `acc_o += a_i * b_i` otherwise, three clock edges after the operands, with `en_i` gating the accumulator. Its registers, timing and the reasons for instantiating it explicitly are described in [dsp-and-bram.md](dsp-and-bram.md#the-panda_dsp-wrapper).

## Q-format conventions

### What a Q format means here

All fixed-point values are two's-complement `signed` vectors from `ieee.numeric_std`. A value with F fraction bits stores the integer `round(x * 2^F)`, so its resolution is `2^-F` and a W-bit value covers `-2^(W-1-F)` to `2^(W-1-F) - 2^-F`. Nothing in the hardware records F. It is carried by constants and generics, and every operation that changes it (a multiply, a rounding shift, a pad) names the shift explicitly.

Two notations appear in the source and in these pages:

| notation | meaning | example in the code |
|---|---|---|
| `QI.F` | I integer bits **including the sign bit**, F fraction bits, width I + F | `lqr_consts`: state Q32.10 (42 bits), gains Q7.25 (32 bits), output Q32.0 |
| `Q.F` | F fraction bits, the width given separately | `pid_core`: positions "Q.DES_FRAC nm". `nn_types`: `NN_POS_W` "Q.NN_POS_FRAC nm" in 42 bits |

The `QI.F` form follows from the `sfixed` ranges in `src/lqr/lqr_consts.vhd`, where `sfixed(S_I - 1 downto -(S_F))` with `S_I = 32` and `S_F = 10` is 42 bits, the top one being the sign. The `.block.ini` of the LQR calls its gain words "Q7.25" in the same sense. The `Q.F` form is used wherever the width is a separate generic, which is most of the PID and NN code.

### Where `sfixed` is used, and why so little

`ieee.fixed_pkg` appears in exactly one live place: `src/lqr/lqr_consts.vhd` uses it to declare the subtypes `state_fx`, `gain_fx` and `out_fx` and to derive the fraction counts from their ranges:

```vhdl
subtype state_fx is sfixed(S_I - 1 downto -(S_F));
...
constant STATE_F : natural := -state_fx'low;
constant GAIN_F : natural := -gain_fx'low;
constant PROD_F : natural := GAIN_F + STATE_F; -- invariant accum frac
```

The file marks this as "Just using in consts/TB". `lqr.vhd` asserts that `state_fx'length = LANE_A_W` and `gain_fx'length = LANE_B_W`, so the `sfixed` declarations act as a checked description of the formats, while all arithmetic is done on `signed`. `matrix_consts.vhd` also has `use ieee.fixed_pkg.all` but declares nothing with it, and `lqr.vhd`, `lqr_top.vhd`, `nm_conversion.vhd`, `cond_input.vhd`, `servo_div.vhd`, the state-export files and every matrix-engine file except `mac_core.vhd` and `mac_utils.vhd` carry the same `use` clause commented out.

The code gives no reason for avoiding `sfixed` arithmetic. What the `signed` style buys in this repository is visible in the code: every rounding is one of two named functions with a chosen mode, every saturation is explicit, the width of every product is computed by the code (so a multiply can be split into DSP-sized chunks, see [matrix-engine.md](matrix-engine.md#mac_lane-a-wide-multiply-accumulate)), and the same behaviour is reproduced bit for bit by the Python models in `tb/` that the cocotb tests compare against.

### How widths are derived

Widths are computed at elaboration from the operand widths, never typed in by hand where a rule exists:

| quantity | rule | where |
|---|---|---|
| product of an `a`-bit and a `b`-bit signed | `a + b` bits | `numeric_std` `*`, `mac_lane` `PROD_W`, `fp_utils.scale` |
| a constant multiplier | `bits_for(mult)`: the fewest signed bits that hold it | `fp_utils.scale`, `nn_*` |
| a run-time value from a vector | `max_bits(v)`: the widest entry | `nn_features` (`HOLD_GAIN`, a multiplier), `nn_denormalise` (`OFFSET`), `nn_normalise` (an assert on `MEAN`) |
| a positive constant scale | `ceil_log2(scale) + 1` (the + 1 is the sign bit) | `cond_consts.to_nm`, `nm_conversion` `PV_SCALE_LEN` |
| sum of N terms | widest term + `ceil_log2(N)` + 1 | `num_utils.sum_signed_width` (no callers), and the legacy PID constants' own copies |
| matrix-engine accumulator | `LANE_ACC_W = LANE_A_W + LANE_B_W + ACCUM_GUARD` = 42 + 32 + 8 = 82 | `matrix_consts` |
| after rounding away F bits | `len - F + 1` (one bit for the rounding carry) | `fp_utils.requantise` |
| DSP pieces of a W-bit operand | `num_chunks(W, P)` | `num_utils`, used by `mac_lane` and `cost_utils` |

Fraction counts follow the same pattern: a product's fraction is the sum of its operands' (for example `PROD_F = GAIN_F + STATE_F = 25 + 10 = 35` in the LQR), and a rounding shift removes the difference between the source and target fractions (`requantise(u_raw(r), PROD_F - OUT_F, OUT_W, HALF_AWAY)` in `lqr.vhd`).

### Formats in use

The main formats, collected from the constants that define them. The PID and NN pages give the full lists for their blocks.

| value | format | width | range and resolution | defined by |
|---|---|---|---|---|
| encoder position on the PandA bus | integer counts of 0.256 nm | 32 | ±2^31 counts (±549.76 mm) | `PANDA_PORT_SIZE` |
| position, velocity, setpoint after conversion (LQR, NN) | Q32.10 nm | 42 (`LANE_A_W`) | ±2^31 nm, 2^-10 nm (about 0.98 pm) | `matrix_consts.LANE_A_W`, `cond_consts.DES_FRAC = 10`, `lqr_consts` `S_I`, `S_F` |
| LQR gain | Q7.25 | 32 (`LANE_B_W`) | ±64, 2^-25 | `lqr_consts` `G_I`, `G_F` |
| LQR accumulator | 35 fraction bits | 82 (`LANE_ACC_W`) | 47 integer bits including sign | `PROD_F`, `LANE_ACC_W` |
| LQR output | Q32.0 DAC counts | 32 (`OUT_W`) | full PandA port | `lqr_consts` `O_I`, `O_F` |
| PID positions and errors | Q.10 nm (`PID_DES_FRAC`) | derived (`W.ri`) | | `pid_consts`, `pid_formats` |
| PID gains | Q.25 (`PID_KP_FRAC` etc.) | 32 | | `pid_consts` |
| NN positions | Q.10 nm (`NN_POS_FRAC`) | 42 (`NN_POS_W`) | as the LQR | `nn_consts`, `nn_types` |
| NN command | Q.8 counts (`NN_CMD_FRAC`) | 24 (`NN_CMD_W`) | | `nn_consts`, `nn_types` |
| NN activations | | 24 (`NN_ACT_W`) | | `nn_types` |
| NN weights | | 16 (`NN_WEIGHT_BITS`) | | `nn_consts` |

The position format is shared on purpose: `cond_consts.DES_FRAC` carries the comment "Must equal lqr_consts.STATE_F", `lqr_top` asserts `DES_FRAC = STATE_F` at elaboration, and `nn_block` converts its inputs "exactly as the LQR's inputs are". One 42-bit Q32.10 nanometre word is the common currency between the conditioning, the matrix engine and the NN.

## Rounding and saturation: `fp_utils`

`src/global/fp_utils.vhd` holds every rounding and saturation primitive. All functions are pure and combinational. Where a block needs them to meet the 125 MHz clock, the block puts registers around them (as `nm_conversion` and `nn_scale_pipe` do).

### Rounding modes

```vhdl
type round_mode is (HALF_AWAY, HALF_EVEN);
```

| function | rounds | how | comment in the source |
|---|---|---|---|
| `round_half_away(s_in, FRAC_DIFF, OUT_LEN)` | ties away from zero | adds a bias of `2^(F-1)` (or `2^(F-1) - 1` when negative), then an arithmetic right shift by F, which floors | "Best used for the output sum ... a bipolar signal symmetric around zero (C++/Matlab's round(), LQR output)" |
| `round_half_even(s_in, FRAC_DIFF, OUT_LEN)` | ties to the even neighbour | floors, then adds 1 if the dropped bits exceed one half, or equal one half with an odd floor | "Best used for re-accumulated values ... (Python/numpy round() ReLUs)" |

Both return `resize(..., OUT_LEN)`, which truncates high bits without saturating. Both return the input unchanged (resized) when `FRAC_DIFF = 0`. The bias in `round_half_away` is built with a shift, not an integer power, so it works for shifts beyond the 31-bit VHDL `integer` range. `round_half_even` reads the dropped bits as `s_in(FRAC_DIFF - 1 downto 0)`, so it requires a vector whose range ends at 0 ("Assumes s_in is a normalised signed").

The self-checking bench `tb/global/fp_utils_tb.vhd` pins the behaviour. With four fraction bits rounded to an integer:

| input | `HALF_AWAY` | `HALF_EVEN` |
|---|---|---|
| 0.5 | 1 | 0 |
| -0.5 | -1 | 0 |
| 1.5 | 2 | 2 |
| -1.5 | -2 | -2 |
| 2.5 | 3 | 2 |
| -2.5 | | -2 |
| 0.4375 | 0 | |
| 0.6875 | 1 | |
| 0.75 | | 1 |

Every block shipped today rounds half away from zero: `PID_ROUNDING` in `pid_consts.vhd`, `NN_ROUND` in the generated `nn_consts.vhd`, and the fixed `HALF_AWAY` arguments in `lqr.vhd`, `lqr_top.vhd` and `nm_conversion.vhd`. `HALF_EVEN` is reachable through the `ROUNDING` generics of the PID and NN blocks but no configuration selects it.

### Saturation

| function | does |
|---|---|
| `saturate(s_in, OUT_LEN)` | clamps to the two's-complement range of `OUT_LEN` bits, `min_s(OUT_LEN)` to `max_s(OUT_LEN)`: for 4 bits, -8 to 7. The range is asymmetric, as two's complement is |
| `requantise(s_in, FRAC_DIFF, OUT_LEN, MODE)` | rounds by `MODE` into an intermediate of `s_in'length - FRAC_DIFF + 1` bits (the extra bit catches the rounding carry), then saturates to `OUT_LEN` |

`requantise` is the standard "change format" operation: drop `FRAC_DIFF` fraction bits, round, then clamp. The guard bit matters: rounding the largest positive value up would otherwise wrap to the most negative one before the clamp could see it. The bench checks that 7.5 (Q.4) saturates to 7 in a 4-bit output and -8.5 to -8, and that `FRAC_DIFF = 0` still saturates.

Blocks that need a symmetric clamp build it themselves. For example `nn_block.to_cmd` clamps the DAC word to `±(2^(NN_DAC_W-1) - 1)`, keeping the most negative code out.

### Scaling by a constant

A real factor is implemented as an integer multiplier and a shift: `x * mult / 2^shift`.

| function | does |
|---|---|
| `rescale(x, shift, out_len, mode)` | `x / 2^shift` rounded by `mode`, resized (no saturation) |
| `scale(x, mult, shift, out_len, mode)` | `x * mult / 2^shift`: the multiplier sized by `bits_for(mult)` "so a constant costs no more DSP width than it needs", then `rescale` |
| `scale_w(x, mult, mult_w, shift, out_len, mode)` | as `scale`, with an explicit multiplier width, for one chosen at run time from a vector and sized once by `max_bits` |

`scale` and `scale_w` are declared but not called anywhere in `src/` or `tb/`.

### Other helpers

| function | returns |
|---|---|
| `pad_signed(s_in, PAD_BITS, OUT_LEN)` | `s_in` resized to `OUT_LEN` and shifted left by `PAD_BITS`: it appends `PAD_BITS` fraction bits so the value can be added to one with more fraction bits. This shared copy has no callers. The reference PID (`brett_pid`) and the other legacy PIDs call their own copy (see [name clashes](#name-clashes-in-the-legacy-pids)) |
| `bits_for(v)` | the fewest signed bits that hold integer `v` (`bits_for(0) = 1`, `bits_for(1) = 2`, `bits_for(-1) = 1`) |
| `max_bits(v)` | `bits_for` of the widest entry of an `integer_vector` |
| `non_negative(v)` | `v`, or zero when negative |
| `magnitude(v, w)` | `abs(v)` as a `w`-bit `unsigned`, computed one bit wider so the most negative value is exact |

## Integer and width helpers: `num_utils`

`src/global/num_utils.vhd` has no dependencies beyond `numeric_std`. It is the bottom of the package tree.

| item | returns | notes |
|---|---|---|
| `nat_array_t` | array of `natural` | input type of `max_nat` and `sum_signed_width` |
| `ceil_log2(n)` | the smallest r with `2^r >= n` | `ceil_log2(1) = 0`, `ceil_log2(57) = 6`, `ceil_log2(2048) = 11`. Used for every address width. `n = 0` is out of range (it computes `n - 1` into a `natural`) |
| `max_nat(a)` | the largest element | |
| `sum_signed_width(sizes)` | widest term + `ceil_log2(count)` + 1 | a conservative width for a signed sum. Nothing calls this copy: the legacy PID constant packages declare and call their own |
| `num_chunks(W, P)` | how many P-bit DSP operands a W-bit signed operand splits into | 1 if `W <= P`, else `1 + (W - 2) / (P - 1)` |
| `max_s(w)`, `min_s(w)` | largest and smallest `w`-bit signed values | used by `saturate` |
| `to_svector(v, w)` | a `natural` as a `w`-bit `std_logic_vector` | used by the LQR's state export |

`num_chunks` encodes how a wide multiply is split. The low chunks carry `P - 1` bits each, zero-extended into a P-bit signed DSP input (so they are read as non-negative), and the top chunk carries the rest, sign-extended. A W-bit operand therefore needs `ceil((W - P) / (P - 1))` extra chunks beyond the first, which is the closed form in the code. Examples on panda1 (`P = 25` for A, `18` for B):

| operand | chunks |
|---|---|
| 42-bit LQR state on A | `num_chunks(42, 25) = 2` (24 + 18 bits) |
| 32-bit LQR gain on B | `num_chunks(32, 18) = 2` (17 + 15 bits) |
| 24-bit NN activation on A | 1 |
| 16-bit NN weight on B | 1 |

## Resource estimates: `cost_utils`

`src/global/cost_utils.vhd` lets a block report its own cost when it is elaborated, so a configuration that does not fit the servo period or the device shows up in the simulator log before any synthesis run.

| function | returns |
|---|---|
| `dsp_count(a_w, b_w)` | `num_chunks(a_w, DSP_COEFF_W) * num_chunks(b_w, DSP_DATA_W)`: DSP cells for one multiply of these widths |
| `bram18_count(depth, width)` | RAMB18 blocks for a `depth x width` memory, the cheapest over the aspect ratios 16K x 1, 8K x 2, 4K x 4, 2K x 9, 1K x 18 and 512 x 36 |
| `cost_line(name, cycles, dsp, bram18)` | the string `"<name>: <cycles> cycles, <dsp> DSP48E1, <bram18> RAMB18"` |

The NN stages and the PID core and feedforward print a `cost_line` as an elaboration-time note (`assert false report cost_line(...) severity note`). On panda1 the shipped configurations report, for example:

```
pid_core (worst: timing measured anew): 105 cycles, 12 DSP48E1, 0 RAMB18
pid_ff(deltabot): 26 cycles, 12 DSP48E1, 0 RAMB18
nn_controller total: 1626 cycles, 50 DSP48E1, 81 RAMB18 (servo period 12500 cycles)
```

These are the code's own estimates of the DSP cells and block RAMs its multiplies and memories need, not synthesis results. The label always says `DSP48E1`, even on panda2, where the counts are computed with the DSP48E2's 27-bit A port (the same NN reports 42 DSP cells there). [dsp-and-bram.md](dsp-and-bram.md#resource-budgets) collects the numbers per block.

## The PandA port subtype: `global_subtypes`

```vhdl
subtype panda_port is std_logic_vector(PANDA_PORT_SIZE - 1 downto 0);
```

The 32-bit word every PandA position-bus input, output and register uses. `servo_pid` and `servo_ff` declare their ports with it.

## Sequential divider: `seq_divider`

`src/global/seq_divider.vhd` is an unsigned restoring divider that produces one quotient bit per clock cycle.

| generic | default | meaning |
|---|---|---|
| `NUM_W` | 32 | numerator and quotient width (at least 2, asserted) |
| `DEN_W` | 32 | denominator width |

| port | dir | meaning |
|---|---|---|
| `clk_i`, `init_i` | in | PandA clock and reset |
| `start_i` | in | samples `num_i` and `den_i` when idle |
| `num_i` | in | `unsigned(NUM_W - 1 downto 0)` |
| `den_i` | in | `unsigned(DEN_W - 1 downto 0)` |
| `quot_o` | out | `floor(num_i / den_i)`, held until the next start |
| `busy_o` | out | high while dividing |
| `done_o` | out | one-cycle pulse when `quot_o` is ready |

Each cycle it shifts the next numerator bit into a `DEN_W + 1`-bit remainder and subtracts the denominator if it fits. `done_o` is set on the `NUM_W`-th edge after the edge that takes `start_i`. Division by zero gives all ones (every trial subtraction "fits"). The divider uses no DSPs: the logic between registers is one compare and subtract on the `DEN_W + 2`-bit trial value (the header calls it "one DEN_W + 1 bit subtractor"), so its timing does not grow with `NUM_W`. The only user, `pid_timing` (instances `u_dt` and `u_dt_inv`), divides when it measures the servo period, so a latency of `NUM_W` cycles is small against the 12 500-cycle period at 10 kHz. `tb/global/test_seq_divider.py` checks random and edge-case quotients at several width pairs (builds named `seq_divider_8_4`, `seq_divider_42_33`, `seq_divider_89_33`).

## The counts-to-nanometre conversion

### The scale

The stage's interferometer encoders count in units of 256 pm, so one count is 0.256 nm. Every controller that works in nanometres multiplies the count by 0.256. Since 0.256 is not a power of two, the code uses an integer multiplier and a shift:

| constant | value | file |
|---|---|---|
| `PV_FRAC` | 15 | `src/conditioning/cond_consts.vhd` |
| `pv_scale(0.256)` | `natural(0.256 * 2^15)` = `natural(8388.608)` = **8389** | `cond_consts.vhd` |
| `PV_SCALE_LEN` | `ceil_log2(8389) + 1` = 15 | `nm_conversion.vhd` |
| `DES_FRAC` | 10: the output has 10 fraction bits | `cond_consts.vhd` |
| `FRAC_DIFF` | `PV_FRAC - DES_FRAC` = 5 | `cond_consts.vhd` |

So `nm = counts * 8389 / 2^15`, kept to 10 fraction bits: `counts * 8389` has 15 fraction bits and `requantise` rounds 5 of them away, half away from zero. The effective scale is 8389 / 32768 = 0.256011962890625 nm per count, 46.7 parts per million (ppm) above 0.256. Over 500 µm that is about 23 nm.

### `nm_conversion`

`src/conditioning/nm_conversion.vhd` is the hardware form.

| generic | default | meaning |
|---|---|---|
| `C_W` | (none) | width of the count input |
| `SCALE` | 0.256 | nm per count, turned into `pv_scale(SCALE)` at elaboration |

| port | dir | meaning |
|---|---|---|
| `clk_i` | in | PandA clock |
| `c_i` | in | `signed(C_W - 1 downto 0)`: counts |
| `nm_o` | out | `signed(LANE_A_W - 1 downto 0)`: Q32.10 nm |

It is a three-stage pipeline:

```vhdl
c_r <= c_i;                                               -- 1) input reg
prod_r <= c_r * to_signed(PV_SCALE, PV_SCALE_LEN);        -- 2) DSP *
nm_o <= requantise(prod_r, FRAC_DIFF, LANE_A_W, HALF_AWAY); -- 3) round + saturate
```

`prod_r` carries the attribute `use_dsp = "yes"`, asking synthesis to build the `C_W x 15` product in DSP slices. With 32-bit counts the result never reaches the saturation limit: ±2^31 counts is ±549.76 mm, about ±5.5 x 10^11 in Q32.10, well inside the 42-bit range of ±2.2 x 10^12. The saturation in `requantise` only matters if a caller feeds a wider value. The latency is three clock edges from `c_i` to `nm_o`.

`cond_consts` also has a function `to_nm(c, scale)` that computes the same product combinationally. No source file calls it. The test package `tb/lqr/lqr_block_tb_pkg.vhd` mirrors it as its golden model `nm_gold`.

### Where each block converts

| block | converts | with | delay handling |
|---|---|---|---|
| LQR: `cond_input` (in `lqr_top`) | the three measured positions | `nm_conversion`, `C_W = LANE_A_W`, `SCALE = INTER_SCALE = 0.256` | none: a tick captures the value converted from the count three edges earlier |
| LQR: `lqr_top` `sp_scale` | every setpoint input (`REF` of them: in the shipped block SP0-2 and SV0-2) | `nm_conversion`, `C_W = LANE_A_W` | the converted values are registered into `sp_reg` on each tick |
| NN: `nn_block` | positions POS0-2, references REF0-2 and rest positions REST0-2 | `nm_conversion`, `C_W = 32` | the tick is delayed by `CONV_LATENCY = 3` edges so the sample taken is the one the tick asked for |
| PID: `servo_pid` and `pid_core` | the measured position only | the PID's own `mac_lane`, op `OP_PM`: `counts * PID_POS_MULT / 2^PID_POS_FRAC` | part of the PID's sequenced pipeline |
| reference PID (`brett_pid`) and `basic_pid` | the measured position only | inline `signed(real_input_i) * PV_SCALE`, then `round_sym` | registered in the PID's main process |

The PID scale is different on purpose. `pid_consts.vhd` sets `PID_POS_FRAC = 24` and `PID_POS_MULT = 4294967` (`round(0.256 * 2^24)`), which is 0.07 ppm below 0.256, and explains the choice: the PID's setpoint arrives already in nanometres, so it does not share the position's scale error, and the +46.7 ppm of 8389 / 2^15 would leave a 23 nm offset on a 500 µm hold. The LQR and NN convert both their positions and their setpoints with the same `nm_conversion`, so a uniform scale error affects both equally and the position error they act on does not acquire an offset. The `pid_core` generic `POS_MULT` still defaults to 8389 with `POS_FRAC = 15`. The block's package overrides both.

The legacy PID constants (`src/pids/brett_pid/constants.vhd`, `src/pids/basic_pid/cascaded_consts.vhd`) define their own `PV_FRAC = 15` and `PV_SCALE = natural(0.256 * real(2**PV_FRAC))`, the same 8389, with a comment "0.05% err" carried over from the commented-out `PV_FRAC = 10` line above it. At 15 fraction bits the error is 0.0047 % (46.7 ppm). At 10 bits (`262 / 1024`) it was -0.055 %.

## Input conditioning for the LQR

### `cond_consts`

| item | meaning |
|---|---|
| `PV_FRAC`, `DES_FRAC`, `FRAC_DIFF` | the conversion constants above |
| `n_channels(g_state, g_velocity, g_prev)` | how many of the three channel kinds are enabled |
| `cond_width(P, g_state, g_velocity, g_prev)` | `P * n_channels(...)`: the length of `cond_input`'s output for P axes |
| `pv_scale(scale)` | `natural(scale * 2^PV_FRAC)` |
| `to_nm(c, scale)` | combinational conversion, unused in `src/` |

### `cond_input`

`src/conditioning/cond_input.vhd` builds the LQR's measured-state vector from the raw positions: the current position, its first difference (velocity) and the previous position, for every axis.

| generic | default | meaning |
|---|---|---|
| `AXES` | 3 | number of axes |
| `HIST_DEPTH` | 2 | samples of history per axis ("2 covers vel/prev") |
| `INTER_SCALE` | 0.256 | nm per count |
| `G_STATE` | true | output the current position |
| `G_VELOCITY` | true | output the velocity |
| `G_PREV` | true | output the previous position |

| port | dir | type | meaning |
|---|---|---|---|
| `clk_i`, `init_i` | in | `std_logic` | PandA clock and reset |
| `tick_i` | in | `std_logic` | sample and advance the history |
| `pos_i` | in | `mac_data_vec(0 to AXES - 1)` | positions in counts, 42-bit |
| `x_o` | out | `mac_data_vec(0 to cond_width(...) - 1)` | the state vector, Q32.10 |
| `valid_o` | out | `std_logic` | one-cycle pulse when `x_o` is meaningful |

Each axis has its own `nm_conversion` running every cycle. On a tick, every axis's history shifts down one place and the newest converted position enters at index 0. The output is combinational from the history registers and channel-major, so with all three channels and three axes:

```
x_o:  0     1     2   | 3     4     5   | 6      7      8
      pos_x pos_y pos_z | vel_x vel_y vel_z | prev_x prev_y prev_z
```

The velocity is `poshist(ax)(0) - poshist(ax)(1)` computed one bit wider and saturated back to 42 bits (`g_diff`), so it is in Q32.10 nm per servo tick, not per second. A disabled channel removes its block and the following blocks move down (`VEL_BASE`, `PREV_BASE`).

`valid_o` stays low until the history is full: it pulses on the tick that sees `warm >= HIST_DEPTH - 1`, which with `HIST_DEPTH = 2` is the second tick after reset, and on every tick after that. In `lqr_top` that pulse is the matrix engine's `start_i`, so the first control pass waits for a valid velocity. The history is cleared by `init_i`.

A comment above the history update ("TODO - plausably misses timing (42x15 mul + round)") predates the pipelined `nm_conversion`. The multiply and the rounding are now in separate register stages of `nm_conversion`, and the history update is a plain register load.

### `servo_div`

`src/conditioning/servo_div.vhd` makes the controller's servo-rate tick from the 125 MHz clock.

| generic | default | meaning |
|---|---|---|
| `DIV` | 12500 | clock cycles per tick |

| port | dir | meaning |
|---|---|---|
| `clk_i`, `init_i` | in | PandA clock and reset |
| `tick_o` | out | high for one cycle every `DIV` cycles |

The rate is 125 MHz / `DIV`, so the default 12500 gives 10 kHz, which matches `lqr_top` ("12500 = 10KHz") and the 12 500-cycle servo period the NN reports. The comment on the generic in `servo_div.vhd` says "12500 = 20KHz", which is wrong. Only `lqr_top` instantiates `servo_div`. The PID and NN blocks take their tick from a PandA clock input.

## Package and block users

Every shared package and block, and who uses it. Users are given by directory where a whole directory uses it.

| package or entity | file | provides | used by |
|---|---|---|---|
| `panda_consts` | `src/boards/<board>/panda_consts.vhd` | board name, port width, clock, DSP widths | `panda_dsp`, `global_subtypes`, `cost_utils`, `matrix_consts`, `mac_utils`, every matrix-engine entity except `mac_array`, `cond_input`, `nm_conversion`, `servo_div`, `lqr_consts`, `lqr`, `lqr_top`, `nn_controller`, `nn_report`, and `pid_consts`, `pid_types`, `pid_formats`, `pid_ff_types`, `pid_timing`, `pid_core`, `pid_ff`, `servo_ff`, `servo_pid` |
| `panda_dsp` (entity) | `src/boards/<board>/panda_dsp.vhd` | one DSP48E1 or DSP48E2 multiply-accumulate | `mac_lane` |
| `num_utils` | `src/global/num_utils.vhd` | `ceil_log2`, `num_chunks`, `max_s`, `min_s`, ... | `fp_utils`, `cost_utils`, `cond_consts`, `nm_conversion`, `mac_utils`, every matrix-engine entity, `lqr`, `lqr_top`, `lqr_block`, `state_export`, `acp_write_master`, most of `src/nn`, `pid_consts`, `pid_formats`, `pid_ff_types` |
| `fp_utils` | `src/global/fp_utils.vhd` | rounding, saturation, scaling | `cond_consts`, `cond_input`, `nm_conversion`, `lqr`, `lqr_top`, every NN stage except `nn_activation` and `nn_relu`, the generated `nn_consts`, `pid_consts`, `pid_formats`, `pid_core`, `pid_ff`, `servo_ff` |
| `cost_utils` | `src/global/cost_utils.vhd` | `dsp_count`, `bram18_count`, `cost_line` | `nn_report`, `nn_controller`, `nn_features`, `nn_error_memory`, `nn_normalise`, `nn_network`, `nn_mlp`, `nn_dense`, `nn_pwl`, `nn_output`, `nn_denormalise`, `pid_core`, `pid_ff` |
| `global_subtypes` | `src/global/global_subtypes.vhd` | `panda_port` | `servo_pid`, `servo_ff` |
| `seq_divider` (entity) | `src/global/seq_divider.vhd` | sequential unsigned divider | `pid_timing` (twice) |
| `matrix_consts` | `src/matrix_engine/matrix_consts.vhd` | `LANE_A_W`, `LANE_B_W`, `LANE_ACC_W`, `mac_data_vec`, `acc_array`, ... | `cond_consts`, `cond_input`, `nm_conversion`, `lqr_consts`, `lqr`, `lqr_top`, `lqr_block`, `mac_array`, `mac_core`, `mac_engine`, `nn_types`, `nn_block` and most NN stages, `pid_core`, `pid_ff`, `servo_ff`, `servo_pid` |
| `mac_utils` | `src/matrix_engine/mac_utils.vhd` | `GEN_W`, engine FSM type, lane timing functions | the matrix engine, `lqr`, `lqr_top`, `lqr_block`, `nn_block`, `nn_controller`, `nn_network`, `nn_mlp`, `nn_report`, `pid_core`, `pid_ff`, `pid_formats`, `pid_ff_types` |
| `cond_consts` | `src/conditioning/cond_consts.vhd` | conversion constants, `cond_width` | `cond_input`, `nm_conversion`, `lqr_top`, `lqr_block`, `nn_block` |
| `nm_conversion` (entity) | `src/conditioning/nm_conversion.vhd` | counts to Q32.10 nm | `cond_input` (one per axis), `lqr_top` (one per setpoint), `nn_block` (nine) |
| `cond_input` (entity) | `src/conditioning/cond_input.vhd` | LQR state vector | `lqr_top` |
| `servo_div` (entity) | `src/conditioning/servo_div.vhd` | servo tick | `lqr_top` |

`matrix_consts` and `mac_utils` belong to the matrix engine but are used well beyond it: the PID and NN take the `acc_array` type and the lane timing functions from them. See [matrix-engine.md](matrix-engine.md).

## Name clashes in the legacy PIDs

The reference PID (`brett_pid`), `basic_pid` and `cascaded_pid` predate the shared packages. Their constant files, `src/pids/brett_pid/constants.vhd` and `src/pids/basic_pid/cascaded_consts.vhd`, each declare their own packages `global_constants`, `global_subtypes`, `global_enums` and `fp_utils`. Two of those names are the same as the shared `src/global` packages, and their `fp_utils` has a different interface (`round_sym` and `pad_signed` only). Since everything is compiled into the library `work`, a legacy PID and the shared `fp_utils` or `global_subtypes` cannot be analysed into the same library at once: the later one replaces the earlier. `scripts/run_vhdl_tests.sh` leaves `*/pids/*` out of its source list, and the PID benches build their own source lists (see [testing.md](testing.md) and [pid.md](pid.md)).
