# Testing

This page describes how the VHDL in this repository is tested in simulation. There are two suites: self-checking VHDL testbenches run with GHDL by `scripts/run_vhdl_tests.sh`, and cocotb tests (Python driving the simulator) run through pytest by `scripts/run_cocotb_tests.sh`. The page covers what each runner does and what it leaves out, the layout of `tb/`, the shared helpers in `tb/cocotb_common.py`, the oracle approach (bit-exact Python models checked against the RTL), the NN test vectors and fixtures, the mock bus slaves and simulation models, and how to add a test. It ends with the results of both suites at the time of writing. Terms are defined in the [glossary](glossary.md).

## Tools

| tool | used for | notes |
|---|---|---|
| GHDL | both suites | an open-source VHDL simulator. Everything is compiled with `--std=08 -frelaxed` (VHDL-2008, with some relaxed rules) |
| cocotb (2.x) | the Python suite | drives the simulation from Python coroutines through the simulator's VPI (Verilog Procedural Interface), which GHDL supports in its GCC and LLVM back ends. `tb/cocotb_common.py` uses `cocotb_tools.runner.get_runner("ghdl")`, the cocotb 2 runner API |
| pytest | the Python suite | collects the `test_*.py` files, one pytest test per simulation build |
| Python 3 | models and stimulus | the tests use the standard library only (`random`, `json`, `re`, `configparser`, `dataclasses`) apart from cocotb and pytest |

`scripts/run_cocotb_tests.sh` asks for "GHDL (GCC or LLVM back end, for VPI) and cocotb >= 2 in the active Python environment". The results below were produced with GHDL 4.1.0 (GCC back end), cocotb 2.1.0, pytest 9.0.2 and Python 3.11.

Neither suite needs Vivado. The Xilinx primitives the designs instantiate (DSP48E1, DSP48E2) are replaced by simulation models in `tb/sim_models/unisim/`.

## Choosing the board

Both runners build for one board, chosen with the environment variable `PANDA_BOARD` (default `panda1`). The board's directory `src/boards/<board>/` supplies the package `panda_consts` and the entity `panda_dsp`, and no other board's directory is compiled (both directories declare the same names, see [building-images.md](building-images.md)).

| board | device | DSP | `DSP_COEFF_W` x `DSP_DATA_W` | `MASTER_CLK_HZ` |
|---|---|---|---|---|
| `panda1` | Zynq-7000 XC7Z030 | DSP48E1 | 25 x 18 | 125 000 000 |
| `panda2` | Zynq UltraScale+ XCZU6CG | DSP48E2 | 27 x 18 | 125 000 000 |

The cocotb helpers read the clock and DSP widths from the chosen board's `panda_consts.vhd` with a regular expression (`read_board` in `tb/cocotb_common.py`), so the Python models follow the board.

## The VHDL suite: `scripts/run_vhdl_tests.sh`

```
[PANDA_BOARD=panda1|panda2] scripts/run_vhdl_tests.sh [testbench ...]
```

What it does, in order:

1. Creates `build/ghdl/<board>/` (or `$BUILD_DIR`) and removes the library index files there, so each run starts with fresh libraries.
2. Analyses the three unisim models (`vcomponents.vhd`, `dsp48e1.vhd`, `dsp48e2.vhd`) into library `unisim`.
3. Imports (`ghdl -i`) every `.vhd` file under `src/` and `tb/` into library `work`, except paths containing `/pids/`, `/sim_models/` or `/boards/`, then the chosen board's directory. Import only parses: a file is analysed later, when a bench that needs it is built.
4. Finds the benches: every entity in `tb/` (outside `tb/pids/`) whose name ends in `_td`. The comment in the script admits the suffix began as a typo for `_tb`. The file names still end in `_tb.vhd` while the entities end in `_td`, so `tb/matrix_engine/matrix_engine_tb.vhd` holds the entity `mac_engine_td`. Names given on the command line replace the discovered list.
5. For each bench, builds it with `ghdl -m` (analysing what it depends on) and runs it from the repository root with `--ieee-asserts=disable --stop-time=$STOP_TIME` (default `200ms`). Running from the root lets benches name fixture files relative to it (`tb/matrix_engine/examples/bram_init.mem`).
6. Prints `pass` when the run exits with 0 and its log contains `TESTS PASS` or `PASSED`, and `FAIL` (or `BUILD FAILED`) with the log's path otherwise. The script exits non-zero if any bench failed.

Each bench reports its own verdict: it counts failures in a `fail` signal and ends with `report "... TESTS PASS" severity note` or `report "... TESTS FAILED" severity failure`. The `severity failure` stops the simulation with a non-zero exit. A bench that hangs reaches the stop time without printing a pass line and is counted as failed. Several benches also have a timeout process that reports a failure if a pass or an export never completes.

### What the VHDL suite leaves out, and why

- **`src/pids/` and `tb/pids/`**. The legacy PIDs (`src/pids/basic_pid/` and the reference PID, `brett_pid`, in `src/pids/brett_pid/`) each carry their own packages called `global_constants`, `global_subtypes`, `global_enums` and `fp_utils`, which clash with each other and with `src/global/` in one `work` library. The current PID (`src/pids/pid/`) is tested by the cocotb suite instead, and the reference PID through a frozen copy in its own library (see the oracle below). The old benches `tb/pids/pid_td.vhd` and `tb/pids/brett_pid_td.vhd` (entities `pid_tb` and `brett_pid_tb`) depend on those clashing packages and are not run by either suite.
- **VHDL-2019 sources.** The generated LQR adapter `src/lqr/a3_m3_vel_prev_uprev_sp2_aff_exp/lqr_block.vhd` declares its ACP port as a VHDL-2019 mode view (`acp : view acp_module`) from the PandA framework's `interface_types` package, which is not in this repository. GHDL can parse the file, so the import succeeds, but no bench elaborates `lqr_block`. The LQR is tested from `lqr_top` down, and the export path through `state_export` with a mock ACP slave.
- **Packages declared twice under `tb/`.** `tb/nn/fixtures/network/nn_network_consts.vhd` and `tb/nn/fixtures/network_folded/nn_network_consts.vhd` both declare `nn_network_consts`. GHDL warns that the package "was also defined" when importing them, and the later file wins. No VHDL bench uses that package (the cocotb suite compiles each fixture in its own build), so the warning is harmless. It is the same one-library rule that governs PandA images.

### The benches

| bench entity | file | what it checks |
|---|---|---|
| `fp_utils_td` | `tb/global/fp_utils_tb.vhd` | the fixed-point helpers in `src/global/fp_utils.vhd`: requantising to fewer fraction bits with `HALF_AWAY` and `HALF_EVEN` rounding (ties of both signs), and saturation |
| `cond_input_td` | `tb/conditioning/cond_input_tb.vhd` | `cond_input`: counts to nm through `nm_conversion` against a golden conversion computed independently in the bench, the history warm-up (no valid until filled), state, velocity and previous state over a sequence, a half-away tie with negative counts, and `init_i` clearing the history |
| `bram_store_td` | `tb/matrix_engine/bram_store_tb.vhd` | `bram_store`, the BRAM (block RAM) wrapper: preload, write then read back, the two-cycle read latency (the BRAM's internal and output registers), and write-enable gating |
| `bram_init_td` | `tb/matrix_engine/bram_init_tb.vhd` | a `bram_buffer` initialised from `tb/matrix_engine/examples/bram_init.mem`: a 26-bit width that is not a whole number of hex digits, signed extremes, and the words past the file reading zero |
| `bram_buffer_td` | `tb/matrix_engine/bram_buffer_tb.vhd` | the double buffer: fill, commit and swap, a deferred swap with no torn read mid-pass, the generation counter, ping-pong over several swaps, and writes to the inactive bank never disturbing reads of the active one |
| `mac_lane_td` | `tb/matrix_engine/mac_lane_tb.vhd` | `mac_lane` with one DSP (1 x 1) and a cascaded 2 x 2 grid against a golden sum |
| `mac_engine_td` | `tb/matrix_engine/matrix_engine_tb.vhd` | `mac_engine`: u = K x against golden products, an aborted computation followed by a correct one, and a gain update during a pass that must not tear (the pass in flight finishes on the old bank) |
| `lqr_td` | `tb/lqr/lqr_tb.vhd` | the LQR core `lqr` in four configurations (plain, affine, feedback of the previous output, setpoint), including a mid-pass gain update |
| `lqr_top_td` | `tb/lqr/lqr_top_tb.vhd` | `lqr_top` end to end: raw counts in, a model scaling positions and setpoints to nm before K, outputs checked per servo pass |
| `lqr_top_frozen_td` | `tb/lqr/lqr_top_frozen_tb.vhd` | `lqr_top` at the deployed shape (velocity, previous state, previous output, two setpoint orders, affine), threading the previous output from pass to pass |
| `export_status_reg_td` | `tb/lqr/export_status_reg_tb.vhd` | the `EXPORT_STATUS` sticky register: nothing latched after reset, bits latch, `INIT` clears them |
| `state_export_td` | `tb/lqr/state_export_tb.vhd` | `state_export` against `mock_acp`: bursts in the order sequence, payload, sequence, line-aligned, every beat full width, the seqlock (an odd sequence number seen while a write is in flight, even at rest), the payload values, and error propagation |
| `lqr_export_integration_td` | `tb/lqr/lqr_export_integration_tb.vhd` | `lqr_top` with its export enabled into `mock_acp`, including an error response latched per burst |

The LQR benches share `tb/lqr/lqr_block_tb_pkg.vhd` (the deployment shape's sizes, `kg` to turn a real gain into Q7.25, `pv` for raw counts, and a golden model `nm_gold` of the counts-to-nm conversion) and `tb/lqr/acp_tb_pkg.vhd` (the types `word64_vec` and `addr_vec` for the mock ACP's memory and burst log). See [lqr.md](lqr.md) and [matrix-engine.md](matrix-engine.md) for the designs.

## The cocotb suite: `scripts/run_cocotb_tests.sh`

```
[PANDA_BOARD=panda1|panda2] scripts/run_cocotb_tests.sh [pytest args]
```

The script changes to the repository root and runs `python -m pytest -v tb "$@"`, so pytest's own arguments work: `scripts/run_cocotb_tests.sh -k nn_mlp`, `scripts/run_cocotb_tests.sh tb/pids/test_servo_pid.py`, `scripts/run_cocotb_tests.sh -x`. Builds land in `build/cocotb/<board>/<build name>/`, and files a test generates (wrappers, configurations, `.mem` files) in `build/cocotb/generated/<name>/`. Both are ignored by git.

### How a cocotb test file is laid out

Each `test_*.py` file holds two kinds of function:

- one or more `@cocotb.test()` coroutines, which run **inside** the simulator, drive the design's ports and compare against a model
- a plain pytest function (often `@pytest.mark.parametrize`d over seeds or configurations), which runs in pytest, writes any generated files, and calls `common.run(...)` to build the design and start the simulator with this same file as the cocotb test module.

Configuration crosses from the pytest side to the simulator side through environment variables (`PID_SEED`, `PID_CONFIG`, `FF_KIND`, `NN_TEST_CONFIG`, `NN_VECTOR_DIR`) or through VHDL generics (`parameters=` of `common.run`).

A test that needs a top level with plain ports writes a small VHDL wrapper. Hand-written wrappers live beside the tests with the suffix `_tw` (test wrapper): `tb/matrix_engine/mac_core_tw.vhd`, `tb/nn/nn_controller_tw.vhd`, `tb/nn/nn_block_tw.vhd`. Wrappers generated per configuration have the suffix `_rtw` (`pid_core_rtw`, `pid_ff_rtw`, `nn_network_rtw`, ...) and are written into `build/cocotb/generated/`.

### `tb/cocotb_common.py`

| name | what it is |
|---|---|
| `ROOT` | the repository root |
| `BOARD`, `read_board(name)` | the chosen board's `name`, `clk_hz`, `dsp_coeff_w`, `dsp_data_w`, parsed from its `panda_consts.vhd` |
| `CLK_NS` | the clock period in ns (8.0 for 125 MHz) |
| `SIM_MODELS` | the three unisim model files |
| `GLOBAL` | the board package, `src/global/` packages and the board's `panda_dsp`, in dependency order |
| `MATRIX_ENGINE` | `matrix_consts`, `mac_utils`, `bram_store`, `bram_buffer`, `mac_lane`, `mac_core` |
| `PID` | `seq_divider` and the `src/pids/pid/` files `pid_types`, `pid_formats`, `pid_ff_types`, `pid_timing`, `pid_core`, `pid_ff` (`pid_consts` is supplied per test) |
| `NN` | `export_status_reg`, the NN packages, `src/nn/generated/nn_consts.vhd` and the NN entities from `nn_scale_pipe` to `nn_controller` |
| `NN_GENERATED` | `src/nn/generated/`, the deployed network's constants and `.mem` files |
| `GHDL_ARGS` | `["--std=08", "-frelaxed"]` |
| `run(toplevel, test_module, sources, test_dir, parameters=None, build_name=None, extra_env=None, library="top")` | analyses `SIM_MODELS` into `unisim`, then `sources` into `library`, and runs `test_module` against `toplevel` with its generics set from `parameters`. Sets `PYTHONPATH` so the simulator finds the test module and `cocotb_common`, and passes `--ieee-asserts=disable`. `always=True` rebuilds every time |
| `config_dir(name)` | creates and returns `build/cocotb/generated/<name>/` |
| `vhdl_ints(values)` | an `integer_vector` aggregate for a generic, with a single element written `(0 => v)` |
| `write_mem(path, words, bits)` | one two's-complement hex word per line, the format `bram_store` reads |
| `round_shift(x, shift, mode)` | `x / 2^shift` rounded as `fp_utils` rounds: `"HALF_AWAY"` (half away from zero) or half to even |
| `saturate(x, bits)`, `signed_of(word, bits)` | two's-complement saturation and sign extension |
| `flatten(values, bits)`, `unflatten(word, n, bits)` | pack and unpack per-axis fields of a flat vector port, element 0 least significant |
| `mlp_lane_banks(lanes, weights)` | each MAC lane's weight bank, each layer's base address and the bank depth (a power of two), laid out as `nn_mlp` expects |
| `mlp_forward(cfg, weights, biases, x, out_w)` | an integer forward pass of `nn_mlp`: accumulate, rescale with `mult` and `shift`, round, saturate, ReLU where configured |

The default library is `top`. The reference PID's oracle test uses its own library, `pid_ref`, so the frozen reference's packages never meet the rest of the code.

### The tests

| file | pytest tests | design under test | checked against |
|---|---|---|---|
| `tb/global/test_seq_divider.py` | 3 (widths (8, 4), (42, 33), (89, 33)) | `seq_divider` | Python integer division: random and edge-case quotients, each `NUM_W` edges after its start |
| `tb/matrix_engine/test_mac_core.py` | 6 (lanes 1, 4, 16 x input latency 0, 2) | `mac_core` via `mac_core_tw` | exact integer matrix-vector products for random shapes, signed extremes, the bank swap between passes |
| `tb/pids/test_pid_config.py` | 5 | `configs/servo_pid.block.ini`, `configs/servo_ff.block.ini` (no simulation) | `src/pids/pid/pid_consts.vhd` and the entities: scales equal `2^-FRAC`, every input format has a field, fields and ports agree |
| `tb/pids/test_pid_reference.py` | 2 (no simulation) | `pid_model.Pid` with `Fixes.rewrite()` and the deltabot feedforward | a double-precision port of the CK3M C reference `PIDpositionalFF`, within 1 count while the output is under 90% of the DAC range, and a take-over from a held output |
| `tb/pids/test_pid_oracle.py` | 4 seeds | the frozen reference PID, `tb/pids/reference/brett_pid.vhd`, in library `pid_ref` | `pid_model.Pid` with the default `Fixes()` (the original behaviour), with required coverage of ten paths |
| `tb/pids/test_pid_core.py` | 6 seeds | `pid_core` via a generated `pid_core_rtw` | `pid_model.Pid` with `Fixes.rewrite()` over random axes, rounding, gate and (for some seeds) formats. Also measured timing, dropped ticks with `overrun_o` and the cycle count of every tick |
| `tb/pids/test_pid_ff.py` | 4 seeds | `pid_ff` via a generated `pid_ff_rtw` | `pid_model.DeltabotFF`, the original formats for seeds 1 and 2, random formats for 3 and 4 |
| `tb/pids/test_servo_pid.py` | 3 (`FF_NONE`, `FF_DELTABOT`, `FF_EXTERNAL`) | the PandA block `servo_pid` through its 32-bit fields, with `pid_consts.vhd` regenerated per kind. With `FF_EXTERNAL`, a generated `servo_chain` wiring `servo_ff` into it over the position and bit buses | `pid_model` |
| `tb/nn/test_nn_pwl.py` | 5 (seed 0 is the generated tanh tables, 1 to 4 random) | `nn_pwl` | a piecewise-linear (PWL) reference over sweeps |
| `tb/nn/test_nn_normalise.py` | 4 seeds | `nn_normalise` | `(x - mean) * mult >> shift`, rounded and saturated |
| `tb/nn/test_nn_error_memory.py` | 4 seeds | `nn_error_memory` | a reference tap update, both rounding modes, the integral limit, a clear |
| `tb/nn/test_nn_mlp.py` | 5 seeds | `nn_mlp` | `mlp_forward`, then a reload: a commit during a pass swaps only before the next pass, and the weights survive `init_i` |
| `tb/nn/test_nn_network.py` | 6 seeds + 2 exported fixtures | `nn_network` via `nn_network_rtw` | a reference forward pass with optional normalisation and de-normalisation, and the fixtures `network` and `network_folded` from the exporter |
| `tb/nn/test_nn_weight_loader.py` | 1 | `nn_weight_loader` | a word stream landing lane by lane. Only a complete image commits, once. An early commit, a word past the end and a second commit are refused with an error |
| `tb/nn/test_nn_controller.py` | 1 | `nn_controller` via `nn_controller_tw` with the deployed network (`src/nn/generated/`) | the closed-loop vectors in `tb/nn/vectors/`, bit-exact tick for tick, and `init_i` as a kill switch |
| `tb/nn/test_nn_block.py` | 2 | `nn_block` beside a reference `nn_controller` in `nn_block_tw`, and `configs/nn.block.ini` against the entity | equal DAC words tick for tick, the counts-to-nm conversion done in Python. Fields and ports agree |

That is 63 pytest tests in all. Most are seeded: the seed fixes the random configuration and stimulus, so a failure reproduces exactly with the same seed.

## The oracle approach

The arithmetic in these designs is fixed-point and deliberately bit-exact: rounding, saturation and widths are specified, so the right answer to any input is one integer, not a tolerance band. The tests exploit this by comparing the RTL against a **Python model that computes the same integers** (an **oracle**), with equality as the pass criterion. Random configurations and stimulus then explore far more of the input space than hand-written vectors could, and coverage counters in the model show that the rare paths (clamps, saturation, wrap-around) were actually taken.

### The PID model: `tb/pids/pid_model.py`

`pid_model.py` models both the reference PID (`brett_pid`) and the rewrite in `src/pids/pid/`, as one integer model with switches:

| class | role |
|---|---|
| `Formats` | the compile-time formats: the fraction bits of each 32-bit input (`dt_frac = 25`, `dt_inv_frac = 9`, `k_tot_frac = 30`, `kp_frac` ... `kpff1_frac = 25`, `kaff_frac = 20`), the position conversion (`pos_mult = round(0.256 * 2^15)`, `pos_frac = 15`), `des_frac = 10` and `integral_headroom = 8` |
| `Widths` | every internal width and rounding shift, derived from the formats as `pid_formats` derives them |
| `Fixes` | the deliberate differences of the rewrite, each a switch: a rounding mode for every rescale, the integral gate (`"always"`, `"moving"` or `"still"`), output anti-windup, clamping the integral every tick, applying the direction toggle after the clamp, saturating differences that could wrap, priming after `init_i`, honouring `do_vel_diff`, positive limits, no `k_tot` scaling, and a separate feedforward term. `Fixes()` is the original. `Fixes.rewrite(rounding="HALF_AWAY", gate="always")` turns them on |
| `Params` | the PandA parameters as signed 32-bit integers |
| `Pid` | one axis's state between ticks, with `tick(position_counts, setpoint, params, enable, held, ff)` returning the output |
| `DeltabotFF` | `pid_ff`'s deltabot feedforward: `kvff*vdes + kaff*dvdes + kpff1*set + kpff0*|set|*set`, each term rounded, summed exactly |
| `Coverage` | counts of the paths each tick took |
| `measured_timing(period, formats, clk_hz)` | `pid_timing`'s `dt` and `dt_inv` from the measured tick period |

`tb/pids/pid_stimulus.py` supplies the stimulus both PID tests share: `random_params` (realistic values, full 32-bit values and extremes of both signs), `quiet_params` (values that keep the output inside its limits) and `trajectory` (holds, steps, ramps, sines and full-range noise). Its constants fix the tick at 200 kHz (`TICK_HZ = 200_000`) and the encoder scale at 0.256 nm per count.

The model is itself checked from two sides:

- **against the C reference**: `test_pid_reference.py` ports the CK3M's `PIDpositionalFF` to Python in double precision and runs the rewrite's model (with the deltabot feedforward) beside it over random gains and trajectories. The gain mapping (`kv = Kvfb dt`, `kvff = Kvff dt`, `kaff = Kaff dt`, `ki = Ki / dt`) is in the file's docstring. Outputs must agree within 1 DAC count until the output nears saturation.
- **against the original RTL**: `test_pid_oracle.py` runs the reference PID's VHDL against `Pid` with `Fixes()` and requires every path in `REQUIRED` to be hit at least once: the integral gate open and closed, the integral clamp high and low, the output clamp high and low, the output toggled and the toggle clamped, a limited error, and negative rounding.

With the model anchored to both, `test_pid_core.py`, `test_pid_ff.py` and `test_servo_pid.py` check the rewrite's RTL against `Fixes.rewrite()` bit for bit.

### The frozen reference: `tb/pids/reference/`

`tb/pids/reference/brett_pid.vhd` and `constants.vhd` are a frozen copy of the reference PID, compiled into its own library `pid_ref`. The oracle test runs against this copy, not against `src/pids/brett_pid/`, so the model's `Fixes()` stays a description of a fixed design. The two have diverged: the copy in `src/pids/brett_pid/brett_pid.vhd` now integrates at rest (the `v_des_cal /= 0` condition on the integral gate and clamp is removed, commit `b720b9b`), while the frozen copy still gates the integral on a moving setpoint, which is what `Fixes(gate="moving")` models. `src/pids/brett_pid/` itself has no test in either suite.

### The NN: exported vectors and fixtures

The NN controller is trained and quantised in the `nn-motion-control` repository, whose exporter writes a **bit-exact integer model** of the network alongside the VHDL constants and weights. The tests use what it exports:

- **`src/nn/generated/`**: the deployed network's `nn_consts.vhd`, its `.mem` files (weights per lane, biases per layer, tanh values and slopes) and `nn_manifest.json` (the source checkpoint, the servo rate of 10 kHz, the fraction and width of every signal, and the rounding "half away from zero, saturating"). `test_nn_controller.py` and `test_nn_block.py` build against these, passing `MEM_DIR` as a generic.
- **`tb/nn/vectors/*.txt`**: five closed-loop runs of the integer model on a model of the stage with measured noise (`hold_far`, `hold_near_rest`, `line`, `spiral`, `PID-scale_move_200_um`). After three comment lines, each file has a take-over line and 499 tick lines. The take-over line is the state (previous position, previous reference, held command, three values each), every later line one tick: position and reference in (Q.10 nm), command (Q.8 counts) and DAC word out. `test_nn_controller.py` replays them and requires every command and DAC word to match, the error and overrun status bits to stay clear, and the worst cycles per tick to equal the reported `NN_TICK_CYCLES`, which must fit in the 10 kHz servo period (12 500 cycles at 125 MHz). `NN_VECTOR_DIR` points the test at another directory.
- **`tb/nn/fixtures/network/` and `tb/nn/fixtures/network_folded/`**: two networks as the exporter's `deploy.network` step writes them (`network.json`, `nn_network_consts.vhd`, lane and bias `.mem` files), the same shape (6 inputs, layers of 20, 12 and 3, 4 lanes), `network` with `"normalise": true` and `network_folded` with `"normalise": false`, its input normalisation folded into the weights as the directory name says. `test_nn_network_exported` builds `nn_network` from each package and checks it against the reference forward pass, so an exporter change that breaks the VHDL's expectations fails here.

`test_nn_block.py` adds the PandA side. `nn_block_tw.vhd` places `nn_block` (encoder counts on 32-bit bus words) beside a bare `nn_controller` fed the same samples already converted to Q.10 nm in Python by the rule the block claims (counts times `round(0.256 * 2^15)`, rounded half away from zero), delayed by the conversion latency. Equal DAC words tick for tick prove the block's conversion, timing and wiring.

See [nn.md](nn.md) for the network itself.

## Mock slaves and simulation models

### `tb/lqr/mock_acp.vhd`

A behavioural AXI3 write-only slave that stands in for the Zynq's ACP (Accelerator Coherency Port) in the LQR export benches. It accepts one write burst at a time and stores each 64-bit beat in a backing memory indexed by `awaddr / 8` (`MEM_WORDS` words, exposed on `mem_o` for inspection). It asserts that a burst never spills past its declared length and that `WLAST` lands on the last beat. Two inputs make it adversarial: `w_wait_i` holds `WREADY` low for that many cycles before each beat (back-pressure), and `berr_i` makes it answer the burst with `SLVERR`. The benches check the writer's response to both.

### `tb/lqr/mock_dma.vhd`

A behavioural model of the PandA framework's DMA read engine, as a `type: dma` block sees it: on `dma_req_i` it acknowledges for one cycle, then streams `dma_len_i` words from `mem_i` starting at word `dma_addr_i / 4`, with `GAP` idle cycles before each word, and pulses `dma_done_o` with the last word. It asserts that a read never runs past `DEPTH`. It is meant for the LQR's tier-1 (`--dma`) variant, which loads gains through a long table. No bench instantiates it at commit `b720b9b`.

### `tb/sim_models/unisim/`

| file | what it is |
|---|---|
| `vcomponents.vhd` | a stand-in for Xilinx's `unisim.vcomponents` package: the component declarations of `DSP48E1` and `DSP48E2` with their generics and ports |
| `dsp48e1.vhd` | a simulation-only behavioural `DSP48E1` (7-series DSP slice) for simulators without Vivado's unisim library |
| `dsp48e2.vhd` | the same for `DSP48E2` (UltraScale+) |

They model only what `panda_dsp` uses: one register each on A, B, M (the product), OPMODE and P, a plain multiply (`INMODE` and `ALUMODE` zero, X and Y selecting the product), and a Z multiplexer of zero (load), P (accumulate) or `PCIN` (the cascade from the previous DSP). Any other setting stops the simulation with an assertion, so a design cannot silently depend on behaviour the model lacks. They are analysed into library `unisim` so `src/boards/<board>/panda_dsp.vhd` compiles unchanged. Vivado uses the real primitives. See [dsp-and-bram.md](dsp-and-bram.md).

## `sim/`: exploratory floating-point models

`sim/` holds early floating-point Python sketches of PID behaviour, not used by any test:

| file | what it is |
|---|---|
| `sim/basic_pid/cas_pid_sim.py` | a textbook PID class timed with `time.time()` |
| `sim/brett_pid/brett_pid.py` | a floating-point PID with the reference PID's gains (`kp`, `kv`, `ki`, `kd`, `kvff`, `kaff`, `kpff1`, `kpff0`) and plotting with NumPy and Matplotlib |
| `sim/brett_pid/generic_pid.py` | a simpler PID with one feedforward gain |

The bit-exact models the tests rely on are in `tb/pids/pid_model.py` and the NN exporter, not here.

## Adding a test

### A self-checking VHDL bench

1. Create `tb/<area>/<name>_tb.vhd` with an entity named `<name>_td` and no ports. Outside `tb/pids/` it is found automatically.
2. Generate the clock from `MASTER_CLK_PERIOD` (`work.panda_consts`) and stop it with a `sim_done` signal at the end.
3. Count failures (for example in a `fail` signal set by each check) and end with `report "<NAME> TESTS PASS" severity note` or `report "<NAME> TESTS FAILED" severity failure`. The runner needs both the exit code and the pass text.
4. Add a timeout process for anything that waits on the design, so a hang fails clearly instead of running to the stop time.
5. Name fixture files relative to the repository root (`tb/<area>/examples/...`).
6. Run it alone: `scripts/run_vhdl_tests.sh <name>_td`.

Remember that every file under `src/` and `tb/` (except `pids`, `sim_models` and `boards`) goes into one `work` library: a new package must not reuse a name already declared there.

### A cocotb test

1. Create `tb/<area>/test_<name>.py`. At the top, put `tb/` on `sys.path` and `import cocotb_common as common`, as the existing files do.
2. Write the model of the design in integers (reuse `round_shift`, `saturate`, `flatten`, `unflatten`, `mlp_forward`, or `pid_model`).
3. Write one or more `@cocotb.test()` coroutines that start a `Clock(dut.clk_i, common.CLK_NS, unit="ns")`, drive the ports, and assert equality with the model. Use `ClockCycles` and `with_timeout` (or a cycle budget) so a stuck design fails.
4. Write a pytest function that writes any generated files into `common.config_dir(...)` and calls `common.run(toplevel, "test_<name>", sources, Path(__file__).parent, ...)`, with the sources in dependency order, usually `[*common.GLOBAL, *common.MATRIX_ENGINE, ...]`. Give each parametrised case its own `build_name` so builds do not overwrite each other.
5. If the design's ports are records, arrays of vectors or generics that pytest cannot set directly, add a `_tw` wrapper with plain `std_logic_vector` ports, or generate an `_rtw` wrapper per configuration.
6. Seed every random choice, parametrise over a few seeds, and count the rare paths so the test can require they were exercised.
7. Run it alone: `scripts/run_cocotb_tests.sh tb/<area>/test_<name>.py`.

For a new PandA block, add a fields-and-ports test like `test_fields_and_ports_agree` (see [building-images.md](building-images.md) for the port naming rule).

## Results at the time of writing

Both suites were run once on commit `b720b9b` with `PANDA_BOARD` unset (`panda1`), GHDL 4.1.0 (GCC back end), cocotb 2.1.0 and pytest 9.0.2.

| suite | passed | failed | wall time |
|---|---|---|---|
| `scripts/run_vhdl_tests.sh` | 13 of 13 benches | 0 | about 7 s |
| `scripts/run_cocotb_tests.sh` | 63 of 63 pytest tests | 0 | about 89 min (5326 s) |

The thirteen VHDL benches were `bram_buffer_td`, `bram_init_td`, `bram_store_td`, `cond_input_td`, `export_status_reg_td`, `fp_utils_td`, `lqr_export_integration_td`, `lqr_td`, `lqr_top_frozen_td`, `lqr_top_td`, `mac_engine_td`, `mac_lane_td` and `state_export_td`. The cocotb suite's time is dominated by the full-length NN and PID simulations (`test_nn_controller.py` replays every vector file in one simulation). Use `-k` or a single file while developing, and the whole suite before a commit or an image build. Both were started together on the same machine (the VHDL suite finished in its first seconds), and pytest ran the cocotb tests one at a time.
