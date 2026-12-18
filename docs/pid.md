# The PID family

This page describes the proportional-integral-derivative (PID) controllers in this repository. The main subject is the rewritten PID in `src/pids/pid/`: its control law, the fixed-point format of every register and intermediate, its integral gate and anti-windup, its timing, its feedforward socket, the PandA blocks that wrap it (`SERVO_PID` and `SERVO_FF`) and a cycle-by-cycle walk through one tick. It then covers the reference PID (`brett_pid`) that the rewrite was built to reproduce, and lists every deliberate difference between the two. It ends with the legacy `basic_pid` and `cascaded_pid` sources, the Python sketches in `sim/`, and the tests in `tb/pids/`. Shared building blocks are described on their own pages: the wide multiplier in [matrix-engine.md](matrix-engine.md) and [dsp-and-bram.md](dsp-and-bram.md), rounding and Q formats in [fixed-point.md](fixed-point.md), and image builds in [building-images.md](building-images.md).

## Terms used on this page

| term | meaning |
|---|---|
| PID | proportional-integral-derivative controller: an output made of a gain times the error, a gain times its integral and a gain times its rate of change |
| feedforward | a term computed from the setpoint alone (its velocity, acceleration, position), added to the output so the loop does not have to wait for an error to build up |
| PandA | the PandABox, an FPGA (field-programmable gate array) box built on a Xilinx Zynq-7000 XC7Z030. Its master clock runs at 125 MHz (`MASTER_CLK_HZ` in `src/boards/panda1/panda_consts.vhd`), so one cycle is 8 ns |
| block, field | a PandA block is a unit of FPGA logic the PandA server exposes, with named fields. A `.block.ini` file in `configs/` lists a block's fields |
| `bit_mux`, `pos_mux` | field types that select a 1-bit signal from the PandA bit bus or a 32-bit signal from the position bus |
| `param` | a 32-bit register written by software. `param scalar` carries a `scale`, `param int` is a raw integer, `param bit` a single bit |
| `bit_out`, `pos_out` | a block's outputs onto the bit bus and position bus |
| tick | one pulse on the `TICK` input: one control period |
| count | one encoder count, 256 pm (0.256 nm) |
| output units | the units of the PID's output. On the janus rig these are amplifier DAC (digital-to-analogue converter) counts passed through the CK3M |
| Q format | signed fixed point. `Q.n` means n fraction bits: the stored integer is the value times 2^n. `Qm.n` gives m integer bits including the sign as well. A 32-bit field with 25 fraction bits is Q7.25 |
| DSP48E1 | the multiply-accumulate slice of the 7-series FPGA in the PandA: a 25 x 18 bit signed multiplier with a 48-bit accumulator |
| `mac_lane` | the repository's wide multiplier, built from a grid of DSP48E1 slices (`src/matrix_engine/mac_lane.vhd`, see [matrix-engine.md](matrix-engine.md)) |
| sum grid | the binary point every term is rounded to before the terms are added: Q.`SUM_FRAC`, 25 fraction bits in this build |
| anti-windup | stopping the integral from growing while the output is saturated, so it does not have to unwind afterwards |
| integral gate | the rule deciding on which ticks the integral may change |
| derivative kick | a spike in the derivative term caused by a step in the setpoint, when the derivative is taken of the error rather than of the measured position |
| overrun | a tick that arrives while the previous one is still being computed. It is dropped |
| takeover, held output | while `ENABLE` is low the block outputs `HELD` and prepares its integral so that the first enabled output continues from it (bumpless transfer) |
| primed | the core has seen at least one tick since `INIT`, so it has previous samples to take differences against |
| oracle | the frozen copy of the reference PID that the bit-exact Python model is checked against |
| cocotb, GHDL | cocotb drives VHDL simulations from Python tests. GHDL is the open-source VHDL simulator it runs on |

## The source files

| file | contents |
|---|---|
| `src/pids/pid/pid_types.vhd` | package `pid_types`: `pid_word`, `pid_words`, the integral gate type `pid_gate`, the state machine's states `pid_state`, the product tags `pid_op`, and the step counts `PID_PRODUCTS`, `PID_GROUPS`, `PID_STEPS`, `PID_TICK_STEPS`, `PID_TO_SUM_STEPS` |
| `src/pids/pid/pid_formats.vhd` | package `pid_formats`: the `pid_format` record of fraction bits, `widths_of` deriving every width and rounding shift, `format_problem` (elaboration checks), `integral_limit`, and the cycle-count functions `pid_axis_cycles`, `pid_to_sum_cycles`, `pid_tick_cycles` |
| `src/pids/pid/pid_consts.vhd` | package `pid_consts`: the build's choices (`PID_*_FRAC`, `PID_POS_MULT`, `PID_ROUNDING`, `PID_INTEGRAL_GATE`, `PID_FEEDFORWARD`, `PID_FF_BUS_FRAC`) and everything derived from them |
| `src/pids/pid/pid_timing.vhd` | entity `pid_timing`: a tick's `dt` and `dt_inv`, from the parameters or measured from the tick period by two sequential dividers, with a one-entry cache |
| `src/pids/pid/pid_core.vhd` | entity `pid_core`: the PID for `N_AXES` axes on one shared `mac_lane` |
| `src/pids/pid/pid_ff_types.vhd` | package `pid_ff_types`: the feedforward kinds `pid_ff_kind`, the deltabot feedforward's formats, widths, products and cycle count |
| `src/pids/pid/pid_ff.vhd` | entity `pid_ff`, the feedforward socket, with architectures `none` and `deltabot` |
| `src/pids/pid/servo_pid.vhd` | entity `servo_pid`: the PandA block, one axis of `pid_core` plus the feedforward chosen by `PID_FEEDFORWARD` |
| `src/pids/pid/servo_ff.vhd` | entity `servo_ff`: the PandA block carrying the deltabot feedforward on its own, for a `servo_pid` built with `FF_EXTERNAL` |
| `configs/servo_pid.block.ini`, `configs/servo_ff.block.ini` | the two blocks' PandA field lists |
| `src/pids/brett_pid/brett_pid.vhd`, `constants.vhd` | the reference PID (`brett_pid`) as now kept, and its packages |
| `configs/brett_pid.block.ini` | its PandA field list |
| `tb/pids/reference/` | the frozen original reference PID, the oracle |
| `src/pids/basic_pid/`, `configs/pid.block.ini` | a legacy PID without the velocity and feedforward terms |
| `src/pids/cascaded_pid/` | an unfinished cascaded position and velocity PID |
| `sim/` | floating-point Python sketches |
| `tb/pids/` | the bit-exact model, stimulus and cocotb tests |

## Overview of the rewrite

`pid_core` rebuilds the reference PID on generics. Its header (`src/pids/pid/pid_core.vhd`) names the CK3M's C servo routine `PIDpositionalFF` as its reference (the behaviour it aims for) and the original PandA block as its oracle (the bit pattern it is tested against with each deliberate change switched off). The structure is:

```
             tick_i
               |
        +------v-------------------------------------------------------------+
        | pid_core                                                           |
        |   pid_timing --dt, dt_inv-->+                                      |
        |   (parameters or measured)  |                                      |
        |                             v                                      |
pos_i --+--> sample --> state machine --operands--> mac_lane (one wide       |
set_i --+    (at the    (issues one product a cycle,   multiplier, shared    |
held_i -+     tick)      takes each result a fixed      by every product     |
enable_i+                number of edges later)         and every axis)      |
        |                       |                                            |
        |                       +--> round terms --> integral --> sum --> clamp, toggle --> out_o
        |                                                          ^               valid_o
        |   step_o, set_o, dt_inv_o ---------+                     |
        +------------------------------------|---------------------|---------+
                                             v                     |
                                   pid_ff (the feedforward socket) |
                                   none | deltabot | external -----+ ff_i, ff_valid_i
```

Three choices shape the design.

- **One multiplier, many cycles.** Every product in the PID is at least 32 x 32 bits and some are 74 x 42. The reference PID infers a separate wide multiplier for each of its fifteen products and finishes in ten cycles. The rewrite issues its eight products one per cycle into a single `mac_lane` and waits for the results, so a tick takes 44 cycles instead of about 11. At a 10 kHz tick (12,500 cycles) the extra 33 cycles cost nothing, and the area saving is large: the janus app file (`/workspaces/janus-motus/fpga/apps/pandabox-lqr.app.ini`) records that an image carrying the reference PID filled 96% of the slices and missed 125 MHz timing, which is why that image leaves the reference PID out.
- **Every width derived, nothing truncated.** `widths_of` in `pid_formats.vhd` derives every register width from the fraction bits so that every product is kept at full width, every difference is saturated instead of wrapping, and the sum is exact. The rounding is chosen by a generic.
- **The same formats as the reference.** The fraction bits of each 32-bit parameter equal those of the reference PID, so gains tuned for it carry over unchanged. The PandA `scale` of each field is 2^-FRAC, which `tb/pids/test_pid_config.py` checks.

## The control law

Per axis and per tick, with the error `e = setpoint - position` in nm, `pid_core` computes (header of `pid_core.vhd`):

```
out = clamp( round( KP*e - KV*vel + integral + KD*DT_INV*de + ff ), +-MAX_OUTPUT )
      then negated if DIR_TOGGLE

vel       = (position - previous position) * DT_INV          nm/s
integral += KI * DT * e     (when the gate allows), clamped to +-MAX_INTEGRAL
de        = e - previous e,  or  previous position - position when DO_VEL_DIFF
ff        = the feedforward socket's term
```

Each term is rounded to the sum grid (Q.25 output units) by `ROUNDING`, the terms are added exactly, and the sum is rounded to whole output units before the clamp.

### What each gain multiplies

All gains are 32-bit signed fields. The real value is the field's integer divided by 2^FRAC. The block's `scale` performs that division for the PandA server, so a value written as `SERVO_PID1.KP_I=0.004` is stored as round(0.004 x 2^25) = 134,218.

| gain | field | format | range | resolution | multiplies | units of the gain |
|---|---|---|---|---|---|---|
| `KP` | `KP_I` | Q7.25 | -64 to 64 | 2.98e-8 | the error `e` (nm) | output units per nm |
| `KV` | `KV_I` | Q7.25 | -64 to 64 | 2.98e-8 | the measured velocity `vel` (nm/s), subtracted | output units per nm/s |
| `KI` | `KI_I` | Q7.25 | -64 to 64 | 2.98e-8 | `DT x e` (nm s), accumulated | output units per nm s |
| `KD` | `KD_I` | Q7.25 | -64 to 64 | 2.98e-8 | `DT_INV x de` (nm/s), times an extra 1024 (see below) | output units per nm/s, / 1024 |
| `KVFF` | `KVFF_I` | Q7.25 | -64 to 64 | 2.98e-8 | the setpoint velocity `vdes` (nm/s) | output units per nm/s |
| `KAFF` | `KAFF_I` | Q12.20 | -2048 to 2048 | 9.54e-7 | `dvdes`, the change in `vdes` over one tick (nm/s) | output units per nm/s |
| `KPFF1` | `KPFF1_I` | Q7.25 | -64 to 64 | 2.98e-8 | the setpoint (nm) | output units per nm |
| `KPFF0` | `KPFF0_I` | Q7.25 | -64 to 64 | 2.98e-8 | `|set| x set` (nm^2), times an extra 1024 | output units per nm^2, / 1024 |
| `DT` | `DT_I` | Q7.25 | 0 to 64 s | 29.8 ns | `KI` | seconds |
| `DT_INV` | `DT_INV_I` | Q23.9 | 0 to 4,194,304 Hz | 1/512 Hz | position and setpoint differences, and `KD` | 1/s |
| `MAX_INTEGRAL` | `MAX_INTEGRAL_I` | integer | 0 to 2^31 - 1 | 1 | the integral's limit | output units |
| `MAX_OUTPUT` | `MAX_OUTPUT_I` | integer | 0 to 2^31 - 1 | 1 | the output's limit | output units |

`KVFF`, `KAFF`, `KPFF0` and `KPFF1` belong to the deltabot feedforward (described under [the feedforward socket](#the-feedforward-socket)). `KP` to `KD` are the PID proper.

Two terms carry an extra factor of 2^`DES_FRAC` = 1024, inherited from the reference PID and kept so that its gains carry over (`pid_formats.vhd` and `pid_ff_types.vhd` headers say so). The derivative product `KD x DT_INV x de` has 25 + 9 + 10 = 44 fraction bits, but `d_shift = DT_INV_FRAC + KD_FRAC - SUM_FRAC = 9` removes only 9 of the 19 needed, leaving the value on Q.35 while the sum treats it as Q.25. The squared position feedforward `KPFF0 x |set| x set` has 25 + 10 + 10 = 45 fraction bits and `p0_shift = 10` leaves 35 in the same way. In physical units the derivative term is therefore `1024 x KD x DT_INV x de` and the squared term `1024 x KPFF0 x |set| x set`. `tb/pids/test_pid_reference.py` maps the C reference's gains with the same factor (`kpff0 = Kpff0 / 2^des_frac`).

`KV` gives velocity feedback separate from the derivative: it multiplies the measured position's rate of change, not the error's. In the CK3M's C routine it is `Kvfb`. With `KD` at zero and `KV` set, the loop has damping without any derivative kick.

### The tick's samples and the position conversion

`tick_i` is accepted only while the core is idle and `init_i` is low. On the accepting edge the core copies `pos_i`, `set_i`, `held_i` and `enable_i` into `pos_s`, `set_s`, `held_s` and `en_s`. Everything else is read live during the tick: each gain at the edge its product is issued, `MAX_INTEGRAL` in `S_INTEGRAL` (and `S_PRELOAD`), `MAX_OUTPUT` and `DIR_TOGGLE` in `S_OUTPUT`, `DO_VEL_DIFF` in `S_DIFFERENCES`. Each parameter is read once per tick (`MAX_INTEGRAL` twice when held), so a register write that lands mid-tick gives one tick with some old and some new parameters, never a torn value.

Positions arrive in counts and are converted to nm by one product, `OP_PM`:

```
ri = rescale(pos_s * POS_MULT, POS_FRAC - DES_FRAC)      -- Q.10 nm, 42 bits
```

In this build `PID_POS_MULT = 4294967` and `PID_POS_FRAC = 24` (`pid_consts.vhd`), so the factor is 4294967 / 2^24 = 0.2559999824, within 0.07 ppm of 0.256. The reference PID used 8389 / 2^15 = 0.2560120, 46.7 ppm high. Because the setpoint (in nm) does not share that error, the reference reads a stage held 500 um from zero as 23 nm further out than it is, and the loop drives it to a position 23 nm off. The finer multiplier is wider (24 bits instead of 15) but the extra bits are shifted straight off again (`pm_shift = 24 - 10 = 14` instead of 5), so the position width `ri` stays 42 bits and nothing downstream changes width.

The setpoint arrives in whole nm and is shifted onto the same grid: `set_new = set_s << DES_FRAC`, Q.10 nm in 42 bits.

### Formats of every register and intermediate

These widths come from `widths_of` in `pid_formats.vhd` with the formats in `pid_consts.vhd` (`PORT_W = 32`, `DT_FRAC = 25`, `DT_INV_FRAC = 9`, `KP_FRAC` to `KD_FRAC` = 25, `DES_FRAC = 10`, `SUM_FRAC = 25`, `INTEGRAL_HEADROOM = 8`). `SUM_FRAC` is the largest of every gain's fraction bits (`max_nat` in `pid_consts.vhd`), as in the reference, so no term has to be shifted left onto the sum grid.

| signal | `pid_widths` field | width | format | what it holds |
|---|---|---|---|---|
| `pm_r` | `pm_mul` | 56 | Q.24 nm | counts x `POS_MULT` |
| `ri`, `set_new`, `pos_err`, `dpos`, `dset`, `d_err`, `pos_store`, `set_store`, `prev_err` | `ri` | 42 | Q.10 nm | positions, the error and the differences, each saturated to 42 bits |
| `vel_r` | `vel` | 74 | Q.19 nm/s | `dpos x DT_INV` |
| `pmul_r` | `mul` | 74 | Q.35 | `pos_err x KP` |
| `imdt_r` | `dt` | 64 | Q.50 | `DT x KI` |
| `dmdt_r` | `dt` | 64 | Q.34 | `DT_INV x KD` |
| `vmul_r` | `wide` | 106 | Q.44 | `vel_r x KV` |
| `imer_r` | `dt_mul` | 106 | Q.60 | `imdt_r x pos_err` |
| `dmer_r` | `dt_mul` | 106 | Q.44 | `dmdt_r x d_err` |
| `p_t` | `p` | 64 | Q.25 | proportional term, `pmul_r` rounded by `p_shift = 10` |
| `v_t` | `v` | 87 | Q.25 | velocity term, `vmul_r` rounded by `v_shift = 19`, negated |
| `i_part` | `i_part` | 71 | Q.25 | this tick's integral step, `imer_r` rounded by `i_shift = 35` |
| `integral` | `i` | 79 | Q.25 | the integral, `i_part` plus `INTEGRAL_HEADROOM` = 8 bits |
| limit | `max_i` | 57 | Q.25 | `MAX_INTEGRAL << 25` |
| `d_t` | `d` | 97 | Q.25 (really Q.35, see above) | derivative term, `dmer_r` rounded by `d_shift = 9` |
| `ff_i` | `PID_FF_W` | 119, 49 or 1 | Q.25 | the feedforward term: 119 bits for `FF_DELTABOT`, 49 for `FF_EXTERNAL`, 1 for `FF_NONE` |
| `sums`, `total` | `sum` | 123 (101 without the deltabot term) | Q.25 | the exact sum of the five terms: `ceil_log2(5) + 1 = 4` bits above the widest |
| `sum_int` | `sum_int` | 98 (76) | integer | the sum rounded to whole output units |
| preload | `preload` | 125 (103) | Q.25 | the held output's integral, see [takeover](#enable-held-and-takeover) |
| `out_o` | | 32 | integer | the clamped, toggled output |

The products are full width by construction: `vmul_r` is 32 + 74 = 106 bits, so no gain and velocity can overflow it. The rounding shifts are all non-negative, which `format_problem` checks at elaboration together with two other rules: a setpoint in Q.`DES_FRAC` must fit the position width, and the integral limit must fit the integral.

The integral is 8 bits wider than one step (`INTEGRAL_HEADROOM`). With `MAX_INTEGRAL` at most 2^31 - 1, the limit `max_i` is 57 bits and the integral 79, so the clamp always binds before the integral could wrap.

### Rounding

Every rescale in the rewrite calls `rescale(x, shift, out_len, ROUNDING)` from `src/global/fp_utils.vhd`. `PID_ROUNDING = HALF_AWAY` (round half away from zero): a positive value gets 2^(shift-1) added and a negative one 2^(shift-1) - 1 before the arithmetic shift, so -2.5 rounds to -3 and 2.5 to 3. `HALF_EVEN` (round half to even) is the other `round_mode`. Rounding happens at six places: the position conversion, the four terms, and the final sum. See [fixed-point.md](fixed-point.md).

### Saturation and the output clamp

Every difference is computed one bit wider and saturated back to its width with `saturate` from `fp_utils.vhd`: the error, `dpos`, `dset` and `d_err`. In the reference these wrapped silently.

In `S_OUTPUT` the rounded sum is clamped to `+-max_out`, where `max_out = non_negative(MAX_OUTPUT)`, so a negative limit means zero. Only then is `DIR_TOGGLE` applied, so a saturated output keeps the sign the toggle asks for. The output is then resized to 32 bits, which cannot overflow because the clamp keeps it within `+-(2^31 - 1)`.

The same edge records whether the output was inside its limits:

```vhdl
-- src/pids/pid/pid_core.vhd, S_OUTPUT
if sum_int < max_out and sum_int > -max_out then
    inside(axis) <= '1';
else
    inside(axis) <= '0';
end if;
```

The test is strict, so a sum exactly at the limit counts as saturated. With `MAX_OUTPUT_I = 0` every output counts as saturated, so the integral never moves.

### The integral, its gate and anti-windup

`S_INTEGRAL` decides whether this tick's step `i_part` is added, then clamps the integral to `+-integral_limit(MAX_INTEGRAL)` every tick, whether or not the step was added:

```vhdl
-- src/pids/pid/pid_core.vhd, S_INTEGRAL
moving := dset /= 0 and dt_inv_r /= 0;
case GATE is
    when GATE_ALWAYS => allow := true;
    when GATE_MOVING => allow := moving;
    when GATE_STILL => allow := not moving;
end case;
allow := allow and inside(axis) = '1';
```

| `pid_gate` | the integral may move | origin, per `pid_types.vhd` |
|---|---|---|
| `GATE_ALWAYS` | on every tick | the CK3M C routine without `SwZvInt` (its zero-velocity integration switch) |
| `GATE_MOVING` | only while the setpoint moves | the original PandA PID |
| `GATE_STILL` | only while the setpoint is still | added for completeness |

"Moving" means the setpoint changed since the last tick (`dset /= 0`) and `DT_INV` is not zero, so the setpoint's velocity is not zero. The first tick after `INIT` always counts as still, because it has no previous setpoint.

Anti-windup is the `inside` flag: the step is added only if the last output was strictly inside `+-MAX_OUTPUT`, on either side. This is a conditional-integration scheme. It reads the previous tick's output, as the C routine does, because the current output is not known until the integral has been added.

The gate is a compile-time choice, `PID_INTEGRAL_GATE` in `pid_consts.vhd`, set to `GATE_ALWAYS`. The reason is practical: with `GATE_MOVING` the integral freezes during every hold, so whatever error exists when the setpoint stops stays for the whole hold. janus's `fpga/sources.toml` records exactly that: an image built with `GATE_MOVING` for a like-for-like comparison with the reference PID froze a -217 nm offset on its holds.

### The derivative: `DO_VEL_DIFF` and derivative kick

`S_DIFFERENCES` computes `d_err`, the change the derivative term multiplies:

| `DO_VEL_DIFF_I` bit 0 | `d_err` | behaviour on a setpoint step |
|---|---|---|
| 0 | `pos_err - prev_err`, the change in the error | the step enters `de` in full for one tick: derivative kick |
| 1 | `pos_store - ri`, minus the change in the measured position | no kick: the derivative sees only the stage's motion |

Both are saturated to 42 bits. Mode 1 is "derivative on measurement". Its sign is chosen so that `de` equals the error's change when the setpoint is constant, so `KD` keeps its meaning and sign between the two modes. The reference PID had a `DO_VEL_DIFF_I` field but both branches computed the error difference (`src/pids/brett_pid/brett_pid.vhd:307-315`, marked TODO).

### The first tick after `INIT`

`INIT` clears the stored position, setpoint and error, the integral, and sets `primed` to 0. On the first tick after it, `S_DIFFERENCES` sets `dpos`, `dset` and `d_err` to zero, as if the previous samples were this tick's own. Without this the first velocity would be the whole position times `DT_INV`, an enormous kick. `primed` is set in `S_DONE`. The output register is cleared to zero by `INIT`.

### `ENABLE`, `HELD` and takeover

`ENABLE` lets another source drive the actuator while the PID runs alongside it, then hand over without a bump. While `enable_i` was low at the tick, the core computes every term as usual and then, instead of `S_SUM_INT` and `S_OUTPUT`, runs:

- `S_PRELOAD`: `integral := (held << SUM_FRAC) - total + integral`, clamped to `+-MAX_INTEGRAL`. Since `total` already contains the integral, the new integral makes the sum of all terms equal `HELD`.
- `S_HOLD`: `out_o := held_s` and `inside := '1'`. The stored samples are kept as usual, so the differences on the next tick are valid.

On the first enabled tick the sum is `HELD` plus whatever the error, velocity and feedforward did in one tick, and one integral step. `tb/pids/test_pid_reference.py::test_takeover_continues_from_held` checks that bound. The takeover is only bumpless if `|HELD - (P + V + D + FF)|` fits within `MAX_INTEGRAL` (otherwise the preload is clamped) and `|HELD|` is within `MAX_OUTPUT` (the held output itself is not clamped). The held output is also not passed through `DIR_TOGGLE`, while the enabled output is, so with `DIR_TOGGLE_I = 1` the first enabled output is close to `-HELD`, not `HELD`.

## Timing: `TICK`, `DT` and `DT_INV`

The reference PID ran from an internal counter, `PID_PERIOD_I` master-clock cycles per period. The rewrite has no counter. It computes once per pulse on `tick_i`, which in PandA is a `bit_mux` field, normally wired to a `CLOCK` block's output. `tick_i` must be a one-cycle pulse: the core accepts a tick on any idle cycle where `tick_i` is high, so a level held high would start a new tick as soon as the last one finished, and raise `OVERRUN` on every cycle in between. A PandA `CLOCK` with `WIDTH` at zero outputs a half-period square wave, so its `WIDTH` must be set to one cycle (janus sets 0.008 us in `src/janus_motus/panda.py`).

`dt` and `dt_inv` come from `pid_timing`, chosen by `DT_SOURCE_I`:

| `DT_SOURCE_I` bit 0 | `dt`, `dt_inv` |
|---|---|
| 0 | the `DT_I` and `DT_INV_I` fields |
| 1 | measured from N, the master-clock cycles since the previous accepted tick |

Measured values are computed on the parameters' grids and rounded half up (`pid_timing.vhd`, `pid_formats.vhd`):

```
dt     = (2 N 2^DT_FRAC + CLK_HZ) / (2 CLK_HZ)      = round(N / CLK_HZ * 2^25)
dt_inv = (2 CLK_HZ 2^DT_INV_FRAC + N) / (2 N)       = round(CLK_HZ / N * 2^9)
```

both saturated to 2^31 - 1. At a 10 kHz tick N = 12,500, giving `dt = 3355` (99.987 us, 132 ppm short of 100 us) and `dt_inv = 5,120,000` (exactly 10,000 Hz). At 200 kHz, N = 625 gives `dt = 168` (0.14% long). The `dt` grid is coarse at high tick rates because `DT_FRAC = 25` puts its least significant bit at 29.8 ns.

The divisions use two `seq_divider` instances (`src/global/seq_divider.vhd`), restoring dividers that produce one quotient bit per cycle and use no DSP slices. The numerators are `dt_num = 32 + 25 + 2 = 59` and `dti_num = max(27 + 9 + 1, 32) + 1 = 38` bits wide (with `CLK_W = ceil_log2(125,000,001) = 27`), so the longer division takes 59 cycles. `pid_timing` caches the last measured period and its results, so with a steady tick only the first measured tick pays for the divisions. A tick whose period differs from the cached one divides again.

Two details matter in practice:

- After `INIT`, or before a second tick has been seen, `pid_timing` uses `DT_I` and `DT_INV_I` even when `DT_SOURCE_I` is 1, because there is no period yet. The first tick's integral step uses `DT_I`, so it should be set sensibly in both modes.
- `count` saturates at 2^32 - 1, so a long gap gives a small `dt_inv`, not a wrapped one. The period is taken as `count + 1`, though, and that sum does wrap: a gap of more than 2^32 - 1 cycles (about 34.4 s) gives a period of 0, so the divisions give `dt = 0` and, dividing by zero, `dt_inv` saturated to 2^31 - 1 (`pid_timing.vhd`, `T_IDLE` and `as_word`).

## Outputs and status

| port | `servo_pid` field | meaning |
|---|---|---|
| `out_o` | `OUTPUT` | the output, 32-bit signed output units. Written in `S_OUTPUT` or `S_HOLD`, held until the next tick. Cleared by `INIT` |
| `valid_o` | `VALID` | a one-cycle pulse in `S_DONE`, one cycle after the last axis' output was written |
| `overrun_o` | `OVERRUN` | a one-cycle pulse for every cycle on which `tick_i` is high while the core is busy. That tick is dropped |
| `busy_o` | none | high whenever the state is not `S_IDLE`. Left open in `servo_pid` |
| `step_o`, `set_o`, `dt_inv_o` | none | the feedforward socket's side: a pulse once the tick's timing is known, the sampled setpoints, the tick's `dt_inv` |

There is no sticky error flag. A missed tick shows only as an `OVERRUN` pulse, which janus or PCAP can count.

## The pipeline, cycle by cycle

`pid_core` works the axes in turn. Each axis issues three groups of products into the one `mac_lane`, waits for each group, and does single-cycle steps between them:

| group | products (`pid_types.vhd`) | needs |
|---|---|---|
| `GRP_POSITION` | `OP_PM`: counts x `POS_MULT` | the sample |
| `GRP_FIRST` | `OP_VEL`: `dpos x dt_inv`, `OP_PMUL`: `pos_err x KP`, `OP_IMDT`: `dt x KI`, `OP_DMDT`: `dt_inv x KD` | the position and differences |
| `GRP_SECOND` | `OP_VMUL`: `vel x KV`, `OP_IMER`: `(dt KI) x pos_err`, `OP_DMER`: `(dt_inv KD) x d_err` | the first group's results |

Each product is tagged with its `pid_op` as it is issued. The tag travels down a shift register of `W.capture` stages beside the lane, and when it reaches the end the lane's output is stored in that product's register. `W.capture = lane_result_cycles(lane_a, lane_b) + 2`: one edge for the operand register, the lane's own latency, and one edge to capture. The lane's operands are `lane_a = max(vel, dt) = 74` and `lane_b = max(bits_for(POS_MULT), 32, ri) = 42` bits. On the PandA's DSP48E1 (25-bit A port, 18-bit B port) the lane splits these into 4 x 3 = 12 cells, combined in a tree of `ceil_log2(12) = 4` registered levels. `lane_result_cycles = 2 + 4 = 6`, so `W.capture = 8`.

From these, `pid_formats.vhd` gives:

```
pid_axis_cycles  = PID_PRODUCTS + PID_GROUPS * capture + PID_STEPS        = 8 + 3*8 + 9 = 41
pid_to_sum_cycles = PID_PRODUCTS + PID_GROUPS * capture + PID_TO_SUM_STEPS = 8 + 3*8 + 4 = 36
pid_tick_cycles  = PID_TICK_STEPS + N_AXES * pid_axis_cycles               = 3 + 41    = 44
                   + divide + 2 when the measured timing is not cached     = 44 + 59 + 2 = 105
```

The elaboration note printed by `pid_core` confirms the worst case for `servo_pid`: `pid_core (worst: timing measured anew): 105 cycles, 12 DSP48E1, 0 RAMB18`. `tb/pids/test_pid_core.py` asserts that every tick takes exactly `tick_cycles(...)` cycles.

The table below walks one tick of `servo_pid` with `FF_DELTABOT`, timing from the parameters or the cache. E0 is the clock edge on which `pid_core` sees `tick_i` high in `S_IDLE`.

| edge | `pid_core` | `pid_timing` | `pid_ff(deltabot)` |
|---|---|---|---|
| E0 | `S_IDLE`: accept, sample positions, setpoint, held, enable. Clear `ff_seen` | `T_IDLE`: latch period, `DT_I`, `DT_INV_I` | |
| E1 | `S_START`: waiting | `T_DECIDE`: drive `dt_o`, `dt_inv_o`, pulse `valid_o` | |
| E2 | `S_START`: timing valid, pulse `step_o`, start axis 0 | | |
| E3 | `S_ISSUE`: `OP_PM` | | `F_IDLE`: see `start_i`, sample setpoint and `dt_inv` |
| E4 to E11 | `S_WAIT` (8 edges). `pm_r` captured at E11 | | E4 `F_DIFFERENCE`: `set_new`, `abs_set`, `dset`. E5 to E7 issue `FOP_VDES`, `FOP_P1`, `FOP_P0A`. Wait from E8 |
| E12 | `S_POSITION`: `ri`, `set_new` | | |
| E13 | `S_DIFFERENCES`: `pos_err`, `dpos`, `dset`, `d_err` | | |
| E14 to E17 | `S_ISSUE`: `OP_VEL`, `OP_PMUL`, `OP_IMDT`, `OP_DMDT` | | E15 `FOP_P0A` captured. E16 `F_ACCELERATION`: `a_sub`. E17 to E19 issue `FOP_VFFM`, `FOP_AMUL`, `FOP_P0M` |
| E18 to E25 | `S_WAIT`. `OP_DMDT` captured at E25 | | wait E20 to E27 |
| E26 to E28 | `S_ISSUE`: `OP_VMUL`, `OP_IMER`, `OP_DMER` | | E28 `F_ROUND` |
| E29 to E36 | `S_WAIT`. `OP_DMER` captured at E36 | | E29 `F_SUM`: `ff_o`, `valid_o` pulse. `ff_seen` set at E30 |
| E37 | `S_ROUND`: the four terms | | |
| E38 | `S_INTEGRAL`: gate, add, clamp | | |
| E39 | `S_SUM_PAIRS`: feedforward is in, `p + v` and `i + d` | | |
| E40 | `S_SUM_HALVES` | | |
| E41 | `S_SUM`: `total` | | |
| E42 | `S_SUM_INT`: round to whole units | | |
| E43 | `S_OUTPUT`: clamp, toggle, write `out_o`, set `inside` | | |
| E44 | `S_DONE`: pulse `valid_o`, back to `S_IDLE` | | |

So `OUTPUT` changes after E43 and `VALID` pulses after E44, 44 cycles (352 ns) after the tick was taken. With a timing cache miss, `pid_timing` instead starts the dividers at E1, and the divider for `dt` (59 bits) finishes after E61, so `valid_o` from `pid_timing` arrives at E62 instead of E1: 61 cycles later, 105 cycles (840 ns) in all.

A tick on E44 is still dropped (the state is `S_DONE`). The next tick can be accepted from E45, so ticks must be at least 45 cycles apart (106 with a cache miss on every tick) to avoid `OVERRUN`. A 10 kHz tick is 12,500 cycles apart, which leaves a margin of more than 100 times.

The feedforward is ready at E29 and needed at E39. `servo_pid` asserts at elaboration that `1 + deltabot_axis_cycles <= pid_to_sum_cycles`, that is 1 + 26 = 27 <= 36, so with `FF_DELTABOT` the core never waits.

These counts do not include PandA's own routing. In the PandA framework (`panda-fpga/common/hdl/` in the panda-bridge repository) a `pos_mux` field passes through one register (`posmux.vhd`) and a `bit_mux` field through two with its delay at zero (`bitmux.vhd`, `delay_line.vhd`). `TICK` therefore reaches `pid_core` two cycles after it appears on the bit bus, and `POSITION` one cycle after it appears on the position bus.

## The feedforward socket

The socket is the boundary between the PID and its feedforward. Its contract is in the headers of `pid_ff_types.vhd` and `pid_ff.vhd`:

- A feedforward sees only what a separate PandA block could see: per tick, the setpoints and `dt_inv`, its own gains and its own history. It does not see the measured position.
- `start_i` marks a tick. `set_i` (nm) and `dt_inv_i` hold until the next.
- `ff_o(k)` is axis k's term on the PID's sum grid (Q.`SUM_FRAC` output units), `FF_W` bits wide. It is valid from its `valid_o(k)` pulse until the next tick.
- `gains_i` holds `GAINS` words per axis, axis k's starting at `k * GAINS`, gain g with `GAIN_FRAC(g)` fraction bits.

`pid_core` provides `step_o` (pulsed in `S_START`, once the tick's timing is known), `set_o` (the sampled setpoints, `set_s`) and `dt_inv_o` (the tick's `dt_inv`). It latches each axis' `ff_valid_i` pulse into `ff_seen`, which is cleared when a tick is accepted, and `S_SUM_PAIRS` waits until `ff_seen(axis)` or `ff_valid_i(axis)` is high. `ff_i` is read at that edge and sign-extended into the sum. The wait is what makes any feedforward correct regardless of its latency: a slow feedforward lengthens the tick, it never gives a wrong sum.

### The choice: `PID_FEEDFORWARD`

`PID_FEEDFORWARD` in `pid_consts.vhd` selects the occupant, through the `gen_ff` case-generate in `servo_pid.vhd`:

| `pid_ff_kind` | what fills the socket | `PID_FF_W` | fields used |
|---|---|---|---|
| `FF_NONE` | `pid_ff(none)`: every term zero, `valid_o` always high | 1 | none |
| `FF_DELTABOT` (this build) | `pid_ff(deltabot)` on its own `mac_lane` | 119 | `KVFF_I`, `KAFF_I`, `KPFF0_I`, `KPFF1_I` |
| `FF_EXTERNAL` | another block's term from the `FF` field, with the `FF_VALID` field as its valid | 49 | `FF`, `FF_VALID` |

The fields an occupant does not use stay in the block but are left unconnected. In `FF_DELTABOT` the `FF` and `FF_VALID` fields do nothing. In `FF_EXTERNAL` the four gain fields do nothing.

### The deltabot feedforward

The deltabot is the stage the reference PID was written for. Its feedforward, from the original C, is (`pid_ff_types.vhd`):

```
ff = KVFF * vdes + KAFF * dvdes + KPFF1 * set + KPFF0 * |set| * set
vdes  = (set - previous set) * dt_inv          setpoint velocity, nm/s
dvdes = vdes - previous vdes                   its change over one tick
```

`pid_ff(deltabot)` computes it per axis with the same structure as the core: six products in two groups on its own `mac_lane`, with single-cycle steps between them.

| step or product | operation | width | format |
|---|---|---|---|
| `F_DIFFERENCE` | `set_new = set << 10`, `abs_set = |set_new|` (saturated), `dset` (saturated) | 42 | Q.10 nm |
| `FOP_VDES` | `dset x dt_inv` | 74 | Q.19 nm/s |
| `FOP_P1` | `set_new x KPFF1` | 74 | Q.35 |
| `FOP_P0A` | `abs_set x KPFF0` | 74 | Q.35 |
| `F_ACCELERATION` | `a_sub = vdes - prev_v_des` (saturated) | 74 | Q.19 nm/s |
| `FOP_VFFM` | `vdes x KVFF` | 106 | Q.44 |
| `FOP_AMUL` | `a_sub x KAFF` | 106 | Q.39 |
| `FOP_P0M` | `(abs_set KPFF0) x set_new` | 116 | Q.45 |
| `F_ROUND` | round by `vff_shift = 19`, `a_shift = 14`, `p1_shift = 10`, `p0_shift = 10` | 87, 92, 64, 116 | Q.25 (the squared term really Q.35) |
| `F_SUM` | the exact sum of the four, `ff_o` | 119 | Q.25 |

The squared term is kept at its product's full width, 116 bits, as the original did (`w.p0 := w.p0_mul`). This is the widest term anywhere in the PID, and it sets the 119-bit `PID_FF_W` and so the 123-bit sum. The lane is 74 x 42 bits like the core's, 12 DSP48E1 slices. `deltabot_axis_cycles = FF_PRODUCTS + FF_GROUPS * capture + FF_STEPS = 6 + 2*8 + 4 = 26` cycles per axis. On its first tick after `INIT` the setpoint difference and acceleration are zero, as in the core.

The gains' units are in the table under [what each gain multiplies](#what-each-gain-multiplies). `test_pid_reference.py` relates them to the C routine, which works per servo cycle: `kvff = Kvff dt`, `kaff = Kaff dt`, and `kpff0 = Kpff0 / 2^DES_FRAC`.

### The external feedforward and the `SERVO_FF` block

`FF_EXTERNAL` takes the term from the position bus, where any PandA block can put it. The bus carries the term in output units with `PID_FF_BUS_FRAC = 8` fraction bits, so a 32-bit bus value spans +-8,388,608 output units at a resolution of 1/256. `servo_pid` moves it onto the sum grid:

```vhdl
-- src/pids/pid/servo_pid.vhd, FF_EXTERNAL
ff(0) <= shift_left(resize(signed(ff_i), PID_FF_W), PID_FF_BUS_SHIFT);
ff_valid(0) <= ff_valid_i;
```

with `PID_FF_BUS_SHIFT = SUM_FRAC - FF_BUS_FRAC = 17` and `PID_FF_W = 32 + 17 = 49`.

`servo_ff` is a ready-made external feedforward: one axis of `pid_ff(deltabot)` in its own PandA block, with its own `pid_timing`. Given the same `TICK`, `SETPOINT`, `DT_I`, `DT_INV_I` and `DT_SOURCE_I` as the `servo_pid` it feeds, it computes the same `dt_inv` and the same term. On each tick it:

1. accepts `tick_i` when its timing is idle and `init_i` is low, sampling `SETPOINT`,
2. starts `pid_ff` on `pid_timing`'s `valid_o` (E2 relative to its own accepting edge),
3. when `pid_ff` pulses valid (E28), rounds the 119-bit term by 17 bits with `PID_ROUNDING`, saturates it to 32 bits and registers it on `FF` with a one-cycle `FF_VALID` pulse (E29).

The PID needs the term at E39 of its own tick. Both blocks see `TICK` through their own `bit_mux` with the same delay, so the term arrives ten cycles early, less whatever the PandA bus adds between `servo_ff`'s outputs and `servo_pid`'s `FF` and `FF_VALID` muxes (at least the two `bit_mux` registers). `FF` reaches the PID one cycle before `FF_VALID` does, since a `pos_mux` has one register and a `bit_mux` two, so the value is in place when the pulse arrives.

The split exists so that one PID block can be built once and paired with different feedforwards at run time, by rewiring `FF` and `FF_VALID`, and so that a feedforward can be shared or replaced without rebuilding the PID. Its cost is a second `pid_timing` and the requirement that the two blocks are wired consistently. If `FF_VALID` is never pulsed (left unwired, for example), a `servo_pid` built with `FF_EXTERNAL` waits in `S_SUM_PAIRS` for ever: it produces no output, and every later tick raises `OVERRUN` until `INIT` is pulsed.

### Plugging in a different feedforward

There are two ways.

**As an external block.** Write a PandA block that, once per tick, puts its term on the position bus in output units at `PID_FF_BUS_FRAC` fraction bits and pulses a bit when the term is in place. Build `servo_pid` with `PID_FEEDFORWARD := FF_EXTERNAL` and wire `SERVO_PID.FF` and `SERVO_PID.FF_VALID` to it. The block must pulse its valid for every tick the PID accepts, and before the PID reaches `S_SUM_PAIRS` if the PID is not to wait. This needs no change to the PID's source.

**Inside the socket.** Add an architecture to the entity `pid_ff` that keeps its contract (the ports and generics above), then:

1. add a kind to `pid_ff_kind` in `pid_ff_types.vhd` and give `ff_term_width` its term width,
2. add a `when` branch to `gen_ff` in `servo_pid.vhd` that instantiates it and connects its gains,
3. add the gains as `param scalar` fields to `configs/servo_pid.block.ini` with `scale` = 2^-FRAC, ports named after them in `servo_pid`, and `PID_<NAME>_FRAC` constants in `pid_consts.vhd`. `tb/pids/test_pid_config.py` checks that every field has a port, every port a field, and every scale its constant.

A feedforward whose term needs more than `pid_to_sum_cycles - 1` cycles is still correct, but the PID waits for it, which lengthens every tick. The deltabot branch asserts that it never waits. A new branch should do the same if that matters.

## The PandA blocks

PandA's generated wrapper (`panda-fpga/common/templates/block_wrapper.vhd.jinja2` in panda-bridge) connects each field to a port of the block's entity by name: a `bit_mux` or `pos_mux` field `X` to `x_i`, a `bit_out` or `pos_out` field `X` to `x_o`, and a `param` field to a port with the field's own name. That is why the parameter fields end in `_I`: `KP_I` connects to the port `kp_i`. `clk_i` is the master clock. `INIT` is an ordinary `bit_mux` field wired to `init_i`, not the framework's reset, so the block is reset by whatever bit `INIT` selects. A `param bit` field is a 32-bit register of which only bit 0 is used.

### `SERVO_PID` (`configs/servo_pid.block.ini`, entity `servo_pid`)

| field | type | scale | port | format | meaning |
|---|---|---|---|---|---|
| `INIT` | `bit_mux` | | `init_i` | bit | reset: clears the state, integral, stored samples and output, primes the timing afresh |
| `TICK` | `bit_mux` | | `tick_i` | one-cycle pulse | start a tick |
| `ENABLE` | `bit_mux` | | `enable_i` | bit, sampled per tick | high: drive the output. Low: output `HELD` and preload the integral |
| `POSITION` | `pos_mux` | | `position_i` | int32 counts | measured position |
| `SETPOINT` | `pos_mux` | | `setpoint_i` | int32 nm | setpoint |
| `HELD` | `pos_mux` | | `held_i` | int32 output units | the output while disabled |
| `KP_I` | `param scalar` | 2^-25 | `kp_i` | Q7.25 | proportional gain |
| `KV_I` | `param scalar` | 2^-25 | `kv_i` | Q7.25 | velocity feedback gain |
| `KI_I` | `param scalar` | 2^-25 | `ki_i` | Q7.25 | integral gain |
| `KD_I` | `param scalar` | 2^-25 | `kd_i` | Q7.25 | derivative gain |
| `KVFF_I` | `param scalar` | 2^-25 | `kvff_i` | Q7.25 | deltabot feedforward: velocity |
| `KAFF_I` | `param scalar` | 2^-20 | `kaff_i` | Q12.20 | deltabot feedforward: acceleration |
| `KPFF0_I` | `param scalar` | 2^-25 | `kpff0_i` | Q7.25 | deltabot feedforward: squared position |
| `KPFF1_I` | `param scalar` | 2^-25 | `kpff1_i` | Q7.25 | deltabot feedforward: position |
| `DT_I` | `param scalar` | 2^-25 | `dt_i` | Q7.25 s | tick period, for the integral |
| `DT_INV_I` | `param scalar` | 2^-9 | `dt_inv_i` | Q23.9 Hz | tick rate, for the differences and `KD` |
| `MAX_INTEGRAL_I` | `param int` | | `max_integral_i` | int32 output units | integral limit, negative means zero |
| `MAX_OUTPUT_I` | `param int` | | `max_output_i` | int32 output units | output limit, negative means zero |
| `DIR_TOGGLE_I` | `param bit` | | `dir_toggle_i` | bit 0 | negate the output after its clamp |
| `DO_VEL_DIFF_I` | `param bit` | | `do_vel_diff_i` | bit 0 | derivative of the measured position, not the error |
| `DT_SOURCE_I` | `param bit` | | `dt_source_i` | bit 0 | measure `DT` and `DT_INV` from the ticks |
| `FF` | `pos_mux` | | `ff_i` | int32, Q.8 output units | external feedforward term (`FF_EXTERNAL` only) |
| `FF_VALID` | `bit_mux` | | `ff_valid_i` | pulse | external feedforward valid (`FF_EXTERNAL` only) |
| `OUTPUT` | `pos_out` | | `output_o` | int32 output units | the PID's output |
| `VALID` | `bit_out` | | `valid_o` | pulse | one cycle after `OUTPUT` is written |
| `OVERRUN` | `bit_out` | | `overrun_o` | pulse | a tick dropped while busy |

`servo_pid` is one axis: it instantiates `pid_core` with `N_AXES => 1` and its format generics from `pid_consts`. `pid_core` itself supports several axes sharing one lane, in which case `pid_tick_cycles` grows by 41 cycles per axis.

Resources: one 74 x 42 `mac_lane` for the core (12 DSP48E1) and, with `FF_DELTABOT`, another for the feedforward (12 more), 24 DSP48E1 in all. The dividers and the rest are fabric. On the PandA 2 board (`src/boards/panda2`, Zynq UltraScale+ with DSP48E2 and a 27-bit A port) the same lanes need 3 x 3 = 9 slices each, with the same 8-cycle capture, so the cycle counts are unchanged.

janus builds `SERVO_PID` into its images from these files (its `fpga/sources.toml`), with `PID_FEEDFORWARD` pinned to `FF_DELTABOT`. See [building-images.md](building-images.md).

### `SERVO_FF` (`configs/servo_ff.block.ini`, entity `servo_ff`)

| field | type | scale | port | meaning |
|---|---|---|---|---|
| `INIT` | `bit_mux` | | `init_i` | reset |
| `TICK` | `bit_mux` | | `tick_i` | the `servo_pid`'s tick |
| `SETPOINT` | `pos_mux` | | `setpoint_i` | the `servo_pid`'s setpoint, nm |
| `KVFF_I`, `KPFF0_I`, `KPFF1_I` | `param scalar` | 2^-25 | `kvff_i`, `kpff0_i`, `kpff1_i` | velocity, squared position and position gains |
| `KAFF_I` | `param scalar` | 2^-20 | `kaff_i` | acceleration gain |
| `DT_I`, `DT_INV_I` | `param scalar` | 2^-25, 2^-9 | `dt_i`, `dt_inv_i` | as the `servo_pid`'s |
| `DT_SOURCE_I` | `param bit` | | `dt_source_i` | as the `servo_pid`'s |
| `FF` | `pos_out` | | `ff_o` | the term, Q.8 output units, rounded and saturated to 32 bits |
| `FF_VALID` | `bit_out` | | `ff_valid_o` | pulses when `FF` holds this tick's term |

`servo_ff` uses 12 DSP48E1. It has no overrun output. `SERVO_FF` is not in janus's current image.

## The reference PID (`brett_pid`)

The reference PID is the PID the PandA originally ran on the deltabot stage. The rewrite reproduces it bit for bit when every deliberate change is switched off (`pid_model.Fixes()` in `tb/pids/pid_model.py`). Two copies are kept:

- `tb/pids/reference/brett_pid.vhd` and `constants.vhd`: the frozen original, the oracle for `tb/pids/test_pid_oracle.py`. Its integral moves only while the setpoint moves.
- `src/pids/brett_pid/brett_pid.vhd` and `constants.vhd`: the same, except that the latest commit (`b720b9b`, "Integrate at rest in brett_pid") removed the setpoint-velocity condition from the integral, so it now integrates whenever its output is below `MAX_OUTPUT`. Its comment calls the old gate "the offset bug".

Both copies declare their own packages `global_constants`, `global_subtypes`, `global_enums` and `fp_utils` in `constants.vhd`. `global_subtypes` and `fp_utils` clash with packages of the same names in `src/global/`, so the reference PID cannot share a library with the rewrite: `test_pid_oracle.py` compiles the frozen copy into a library of its own, `pid_ref`.

### Structure and timing

`brett_pid` has no tick input. A counter `clk_count` raises `trigger` every `PID_PERIOD_I` cycles (12,500 for 10 kHz). The position path runs every cycle: `pm_mul = real_input_i x PV_SCALE` and `ri_nm = round_sym(pm_mul, 5)`, two registers. On the edge that sees `trigger` it computes the error and shifts the stored samples. Then a ten-state machine (`INITIAL`, `STAGE_2` to `STAGE_9`, `DONE`) runs, each state doing several full-width multiplications in parallel, and `DONE` writes `real_output_o`. The output is registered ten edges after the sampling edge (`WORK_EDGES = 10` in `test_pid_oracle.py`), and the position must be stable for the three cycles before the trigger because of the two-register conversion (`POSITION_HOLD = 3`). There is no valid or overrun output. It infers fifteen separate multipliers (the position scale, `vel`, `v_des_cal`, `p_mul`, `i_mul_dt`, `d_mul_dt`, `p1_des_mul`, `p0_des_abs`, `v_mul`, `i_mul_err`, `d_mul_err`, `v_des_mul`, `p0_des_mul`, `a_des_mul` and `sca_mul`), which is what made it costly in area and timing.

Its formats are the rewrite's (the rewrite copied them): `constants.vhd` sets `DT_FRAC = 25`, `DT_I_FRAC = 9`, `KP_I_FRAC` to `KD_I_FRAC`, `KVFF_I_FRAC`, `KP0FF_I_FRAC` and `KP1FF_I_FRAC` all 25, `KAFF_I_FRAC = 20`, `DES_FRAC = 10`, `MAX_FRAC = 25`, `I_ACCUM_BUFFER = 8`, and `PV_SCALE = natural(0.256 x 2^15) = 8389` with `PV_FRAC = 15`. It also has an output scale `K_TOT_I`, Q2.30 (`K_TOT_I_FRAC = 30`), multiplied into the rounded sum in `STAGE_8` and rounded off again in `STAGE_9`.

### `configs/brett_pid.block.ini`

| field | type | scale | port |
|---|---|---|---|
| `INIT` | `bit_mux` | | `init_i` |
| `PID_PERIOD_I` | `param int` | | `pid_period_i`: cycles per period |
| `K_TOT_I` | `param scalar` | 2^-30 | `k_tot_i`: output scale, 1.0 = 2^30 |
| `KP_I`, `KV_I`, `KI_I`, `KD_I`, `KVFF_I`, `KPFF0_I`, `KPFF1_I`, `DT_I` | `param scalar` | 2^-25 | as named |
| `KAFF_I` | `param scalar` | 2^-20 | `kaff_i` |
| `DT_INV_I` | `param scalar` | 2^-9 | `dt_inv_i` |
| `DO_VEL_DIFF_I`, `DIR_TOGGLE_I` | `param bit` | | as named |
| `MAX_INTEGRAL_I`, `MAX_OUTPUT_I` | `param int` | | as named |
| `REAL_INPUT` | `pos_mux` | | `real_input_i`: position, counts |
| `SETPOINT` | `pos_mux` | | `setpoint_i`: nm |
| `REAL_OUTPUT` | `pos_out` | | `real_output_o` |

The file keeps commented-out scales of 2^-21 beside each 2^-25 one. Gains carry over from `BRETT_PID` to `SERVO_PID` unchanged, field for field, with `K_TOT_I` at 1.0 (2^30) and `PID_PERIOD_I` replaced by a `CLOCK` driving `TICK`.

### How the rewrite differs

The list in the header of `pid_core.vhd` and the switches in `pid_model.Fixes` cover the same changes. Each of the first eleven rows is one switch of `Fixes` (named in brackets), so the model can be built in any mixture. The last four rows (the tick, the timing, the position scale and the takeover) have no switch.

| aspect | reference PID | rewrite | why |
|---|---|---|---|
| rounding (`rounding`) | `round_sym`: adds 2^(F-1) to positive values and nothing to negative ones, so positives round half up and negatives are floored. It drops the carry out of the top bit, so a value at the top of its range wraps | `rescale` with `ROUNDING` (`HALF_AWAY` here, or `HALF_EVEN`), on a register one bit wider, so it cannot wrap | a symmetric rounding has no bias towards negative outputs |
| integral gate (`gate`) | only while `v_des_cal /= 0` (the frozen original), or always (the current `src` copy) | `GATE`: `GATE_ALWAYS`, `GATE_MOVING` or `GATE_STILL`, `GATE_ALWAYS` in this build | a frozen integral leaves the error at the end of a move for the whole hold |
| anti-windup (`output_windup`) | integrate while the last `sum_int < MAX_OUTPUT`: the upper side only, and before `K_TOT` | integrate while the last output was strictly inside `+-MAX_OUTPUT` | the reference keeps winding up while saturated negative |
| integral clamp (`clamp_always`) | only on ticks where the integral moved (`STAGE_5` sits inside the same condition) | every tick | lowering `MAX_INTEGRAL` takes effect at once |
| direction toggle (`sign_after_clamp`) | applied only when the output is not clamped, so a clamped output is `+MAX_OUTPUT` or `-MAX_OUTPUT` regardless of `DIR_TOGGLE_I` | applied after the clamp | a saturated output had the wrong sign with the toggle on |
| differences and sum (`saturate`) | the error, velocities and `|set|` wrap at their width. The eight terms are added at the width of the wider operand of each `+` and resized | each difference saturated, the sum exact in a width that holds every term | no silent wrap on large errors or extreme gains |
| first tick after `INIT` (`prime`) | stored samples are not cleared, so the first velocity and error difference are taken against stale values: a velocity and derivative kick | stored samples cleared, the first tick takes its own samples as the previous ones | no kick on start |
| derivative (`vel_diff`) | `DO_VEL_DIFF_I` ignored: both branches take the error difference | `DO_VEL_DIFF_I = 1` takes minus the position difference | removes derivative kick on setpoint steps |
| limits (`positive_limits`) | a negative `MAX_OUTPUT_I` or `MAX_INTEGRAL_I` gives crossed limits | negative means zero (`non_negative`) | a typo cannot produce nonsense limits |
| output scale (`no_k_tot`) | `K_TOT_I` multiplies the rounded sum, rounded again | removed, equivalent to `K_TOT_I` = 1.0 | one fewer multiplier and one fewer rounding |
| feedforward (`separate_ff`) | the four deltabot terms computed inside, added as four of eight terms | a separate term through the socket | swappable feedforward, and the PID can run without one |
| tick | internal counter, `PID_PERIOD_I` | external `tick_i`, `VALID` and `OVERRUN` | the loop rate is set by a PandA `CLOCK` shared with the setpoint generators |
| `dt`, `dt_inv` | parameters only | parameters or measured (`DT_SOURCE_I`) | the timing follows the clock without retuning |
| counts to nm | 8389 / 2^15, +46.7 ppm | 4294967 / 2^24, -0.07 ppm | -23 nm of error on a 500 um hold, see [the tick's samples](#the-ticks-samples-and-the-position-conversion) |
| takeover | none | `ENABLE`, `HELD`, preloaded integral | bumpless handover from another source |

In the reference the derivative and squared feedforward carry the same extra 2^10 as in the rewrite (`D_SCA_FRAC = DT_I_FRAC + KD_I_FRAC - MAX_FRAC` leaves out `DES_FRAC`, and `P0_DES_SCA_SIZE` keeps the full product width). The rewrite keeps both so gains carry over.

## Legacy PIDs

### `basic_pid` (`src/pids/basic_pid/`, `configs/pid.block.ini`)

`src/pids/basic_pid/pid.vhd` (entity `pid`) is the reference PID without the velocity feedback, the feedforward and `K_TOT`: proportional, integral and derivative only, with the same internal `PID_PERIOD_I` counter, the same formats (`src/pids/basic_pid/cascaded_consts.vhd`, which declares the packages `global_constants`, `global_subtypes`, `global_enums` and `fp_utils` again) and the same `round_sym`. Its integral is gated on the setpoint moving and on `sum_int < MAX_OUTPUT`, like the frozen reference. Unlike the reference it does honour `DO_VEL_DIFF_I`, but with `d_err = pos_store - prev_pos`, the opposite sign of the error difference.

`configs/pid.block.ini` lists its fields: `INIT`, `PID_PERIOD_I`, `KP_I`, `KI_I`, `KD_I`, `DO_VEL_DIFF_I`, `DIR_TOGGLE_I`, `DT_I`, `DT_INV_I`, `MAX_INTEGRAL_I`, `MAX_OUTPUT_I`, `REAL_INPUT`, `SETPOINT` and `REAL_OUTPUT`, with the same scales as `brett_pid.block.ini`.

Status: superseded. No script or test builds it (`scripts/run_vhdl_tests.sh` skips every path containing `/pids/`), and its package file clashes by name with the reference PID's and with `src/global/`, so it cannot be compiled into the same library as them.

### `cascaded_pid` (`src/pids/cascaded_pid/`)

`top.vhd` (entity `cascaded_pid`) is a start on a cascaded controller: an outer loop every `10 x PID_PERIOD_I` cycles with gains `KPV_I`, `KIV_I`, `KDV_I`, and an inner loop every `PID_PERIOD_I` cycles with `KPP_I`, `KIP_I`, `KDP_I`, sharing one copy of the basic PID's state machine. The outer loop's result is never passed to the inner loop as its setpoint, so it is not yet a cascade. `reuse_pid.vhd` (entity `PidMain`) is a sketch of a reusable PID with every port typed `std_logic` and a trailing semicolon in its generic list, so it does not analyse. There is no block file for either.

Status: unfinished and unbuilt.

## Python models in `sim/`

These are floating-point sketches for exploring behaviour, not bit-exact models:

| file | contents |
|---|---|
| `sim/brett_pid/brett_pid.py` | the reference PID's law in floating point, with the setpoint-velocity integral gate and the deltabot feedforward, driven by a trapezoidal setpoint at 10 kHz and plotted |
| `sim/brett_pid/generic_pid.py` | a textbook PID with a feedforward input, driven by a sine |
| `sim/basic_pid/cas_pid_sim.py` | a textbook cascaded position and velocity PID on a toy plant |

The bit-exact model is `tb/pids/pid_model.py`.

## Tests in `tb/pids/`

### The model: `pid_model.py`

`pid_model.py` is a bit-exact Python model of both PIDs in one class. `Formats` holds the fraction bits (defaulting to the reference's, including its 8389 / 2^15 position scale). `Widths.of` derives every width as `widths_of` does. `Fixes` has one switch per deliberate change: `Fixes()` is the reference PID, `Fixes.rewrite(rounding, gate)` the rewrite. `Pid.tick` computes one tick with integer arithmetic, mimicking each `resize`, wrap, saturation and rounding, and counts which paths it took in a `Coverage`. `DeltabotFF` models `pid_ff(deltabot)`. `measured_timing` models `pid_timing`'s divisions.

### Stimulus: `pid_stimulus.py`

Random parameters (`random_params`: values near a typical gain, small, zero, any 32-bit value, or the extremes), quiet parameters that keep the output inside its limits (`quiet_params`), and trajectories made of holds, steps, ramps, sines and full-range noise. The typical tick is 200 kHz.

### The tests

| test | device under test | checks |
|---|---|---|
| `test_pid_oracle.py` | the frozen `tb/pids/reference/brett_pid.vhd` | the model with `Fixes()` matches it exactly over 1,500 ticks for each of 4 seeds, with random `INIT` pulses, and every path (gate open and closed, both integral clamps, both output clamps, the toggle clamped and not, a limited error, negative rounding) is exercised |
| `test_pid_reference.py` | the model only | `Fixes.rewrite()` with `DeltabotFF` stays within one output count of a double-precision port of the CK3M routine `PIDpositionalFF` while unsaturated, and a takeover continues from `HELD` |
| `test_pid_core.py` | `pid_core` | the model with every change on matches exactly, over 6 seeds of random axis counts, rounding modes, gates and (for 3 seeds) random formats, with random feedforward terms, held outputs, measured and parameter timing, `INIT` pulses and forced overruns. Every tick must take exactly the `pid_tick_cycles` count |
| `test_pid_ff.py` | `pid_ff(deltabot)` | matches `DeltabotFF` on the reference's and random formats, and its cycle count |
| `test_servo_pid.py` | `servo_pid` through its 32-bit fields | built with each of `FF_NONE`, `FF_DELTABOT` and `FF_EXTERNAL`, the last as a `servo_ff` wired straight into a `servo_pid` |
| `test_pid_config.py` | the block files | every scaled field's scale is 2^-`PID_<NAME>_FRAC`, every input format has a field, and fields and ports agree for `servo_pid` and `servo_ff` |

Run them with `scripts/run_cocotb_tests.sh -k pid` (cocotb 2 and GHDL with a VPI back end), or a single file with `python -m pytest tb/pids/test_servo_pid.py`. `PANDA_BOARD=panda2` builds for the other board. `test_servo_pid.py` wires `servo_ff` straight to `servo_pid`, so the PandA bus registers between them are not part of that test.

`tb/pids/pid_td.vhd` and `tb/pids/brett_pid_td.vhd` are older directed GHDL testbenches (entities `pid_tb` and `brett_pid_tb`) for the basic and reference PIDs. `run_vhdl_tests.sh` excludes the `pids` directory, so they are not run.

See [testing.md](testing.md) for the test infrastructure as a whole.
