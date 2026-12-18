# The matrix engine

The matrix engine in `src/matrix_engine` computes matrix-vector products `y = W x` in fixed point with DSP slices, reading the matrix from double-buffered block RAM so it can be replaced while the controller runs. The LQR uses it for its gain matrix and the NN uses it for every dense layer. This page covers its structure (`mac_lane`, `mac_core`, `mac_engine`, `mac_array`, `bram_buffer`, `bram_store` and the packages `matrix_consts` and `mac_utils`), the pipeline and its latency, how a matrix is laid out in BRAM, initialisation from `.mem` files, the bank-swap protocol, scheduling, how the LQR and NN drive it, and what the test benches in `tb/matrix_engine` establish. The fixed-point conventions are in [fixed-point.md](fixed-point.md), the DSP and BRAM primitives in [dsp-and-bram.md](dsp-and-bram.md), and the two users in [lqr.md](lqr.md) and [nn.md](nn.md).

## Terms

| term | meaning |
|---|---|
| MAC | multiply-accumulate: `acc += a * b` |
| DSP slice, DSP cell | one hard DSP48E1 (panda1) or DSP48E2 (panda2) block, wrapped as `panda_dsp`. A **cell** in this code is one such slice inside a lane |
| BRAM | block RAM: the FPGA's dedicated synchronous memories (RAMB18 and RAMB36 on these devices) |
| lane | one `mac_lane`: computes one row's dot product, one term per cycle |
| bank | one lane's weight store, a `bram_buffer` of two `bram_store`s |
| job | one `y = W x` for a run-time `ROWS x COLS` shape at a base address |
| group | the `G_LANES` rows a `mac_core` computes at once |
| pass | one complete use of the weights: one LQR evaluation, or all layers of one NN evaluation |
| generation (`gen`) | a 16-bit count of bank swaps, read back by the writer |

## Structure

```
  mac_array (G_ENGINES = 1 only)
    └─ mac_engine          LQR's fixed-shape wrapper: one lane, M x N, live state vector
         └─ mac_core       the general engine: G_LANES lanes, run-time ROWS x COLS
              ├─ bram_buffer  x G_LANES   double-buffered weight bank per lane
              │    └─ bram_store x 2      one inferred block RAM each
              └─ mac_lane     x G_LANES   one row's multiply-accumulate
                   └─ panda_dsp x N_A*N_B one DSP slice per operand chunk pair
```

The NN's `nn_mlp` instantiates `mac_core` directly with 16 lanes. The PID's `pid_core` and `pid_ff` instantiate `mac_lane` directly, without `mac_core`, as a pipelined wide multiplier (see [pid.md](pid.md)).

## Packages

### `matrix_consts`

`src/matrix_engine/matrix_consts.vhd` fixes the LQR's widths and the array types every block shares.

| item | value | meaning |
|---|---|---|
| `LANE_A_W` | 42 | the input vector's width: Q32.10 nm (see [fixed-point.md](fixed-point.md#formats-in-use)) |
| `LANE_B_W` | 32 | the gain width: Q7.25 |
| `ACCUM_GUARD` | 8 | extra accumulator bits: room for 2^8 = 256 full-scale products |
| `LANE_ACC_W` | 82 | `LANE_A_W + LANE_B_W + ACCUM_GUARD` |
| `mac_data_vec` | array of `signed(LANE_A_W - 1 downto 0)` | state vectors, positions |
| `mac_gain_mat` | 2-D array of `signed(LANE_B_W - 1 downto 0)` | used by test benches |
| `mac_acc_vec` | array of `signed(LANE_ACC_W - 1 downto 0)` | the LQR's raw outputs |
| `acc_array` | array of unconstrained `signed` | generic results, used by `mac_core`, the PID and the NN |

### `mac_utils`

`src/matrix_engine/mac_utils.vhd` holds the engine's state type and every timing constant, so that callers (the NN's cycle reports, the PID's capture timing) compute the same latencies as the engine.

| item | value | meaning |
|---|---|---|
| `GEN_W` | 16 | width of the generation tag |
| `engine_state` | `IDLE, FEED, DRAIN, CAPTURE, DONE` | `mac_core`'s state machine |
| `MAC_PIPE_CYCLES` | 4 | cycles from the last feed to the sum leaving the DSP cells: 2 to read the weight, 2 more through a cell |
| `MAC_CAPTURE_CYCLES` | 1 | the cycle in which a group's sums are presented |
| `LANE_CELL_CYCLES` | 2 | edges from the edge a lane takes its operands to its cells' sums |
| `lane_cells(a_w, b_w)` | `num_chunks(a_w, DSP_COEFF_W) * num_chunks(b_w, DSP_DATA_W)` | DSP cells in one lane |
| `lane_latency(a_w, b_w)` | `ceil_log2(lane_cells)` | registered levels of the lane's combining tree (0 for one cell) |
| `mac_drain_cycles(a_w, b_w)` | `MAC_PIPE_CYCLES + lane_latency` | `mac_core`'s DRAIN length |
| `lane_result_cycles(a_w, b_w)` | `LANE_CELL_CYCLES + lane_latency` | operand edge to lane output, for callers that use `mac_lane` alone |
| `lane_file(prefix, l)` | `"<prefix>_lane<l>.mem"`, or `""` | init-file name of lane l (not called: `mac_core` has its own copy) |

## `mac_lane`: a wide multiply-accumulate

`src/matrix_engine/mac_lane.vhd` multiplies an `A_W`-bit operand by a `B_W`-bit operand and accumulates, for any widths, by splitting both operands into DSP-sized chunks.

| generic | default | meaning |
|---|---|---|
| `A_W` | `DSP_COEFF_W` | the wide operand, on the DSP's A port |
| `B_W` | `DSP_DATA_W` | the narrow operand, on the B port |
| `ACC_W` | `DSP_ACC_W` | the result width |

| port | dir | meaning |
|---|---|---|
| `clk_i`, `init_i` | in | PandA clock and reset (resets every DSP register) |
| `a_i` | in | `signed(A_W - 1 downto 0)` |
| `b_i` | in | `signed(B_W - 1 downto 0)` |
| `load_i` | in | `'1'`: start a new sum with this product. `'0'`: add it to the sum |
| `en_i` | in | this cycle's operands are valid |
| `acc_o` | out | `signed(ACC_W - 1 downto 0)` |

### Splitting the operands

With `N_A = num_chunks(A_W, DSP_COEFF_W)` and `N_B = num_chunks(B_W, DSP_DATA_W)`, the operand `a_i` is cut into `N_A - 1` low chunks of `DSP_COEFF_W - 1` bits (`A_STRIDE`), each zero-extended so the DSP reads it as non-negative, and one top chunk of the remaining bits, sign-extended. `b_i` is cut the same way with `B_STRIDE = DSP_DATA_W - 1`. Each pair `(i, j)` drives one `panda_dsp` cell, which accumulates `a_chunk(i) * b_chunk(j)` in its own 48-bit P register. Because the low chunks are unsigned, the signed product is the exact sum

```
a * b = Σ_i Σ_j  a_chunk(i) * b_chunk(j) * 2^(A_STRIDE*i + B_STRIDE*j)
```

and so is the accumulated sum of products.

| lane | board | A chunks | B chunks | cells | tree levels |
|---|---|---|---|---|---|
| LQR, 42 x 32 | panda1 (25 x 18) | 24 + 18 bits | 17 + 15 bits | 4 | 2 |
| LQR, 42 x 32 | panda2 (27 x 18) | 26 + 16 bits | 17 + 15 bits | 4 | 2 |
| NN, 24 x 16 | either | 1 | 1 | 1 | 0 |

### Combining the cells

Each cell's 48-bit sum is sign-extended to `ACC_W`, shifted left by `A_STRIDE*i + B_STRIDE*j` (level 0 of the tree, wiring only), and the terms are added in pairs through `LEVELS = lane_latency(A_W, B_W)` registered adder levels, "modulo ACC_W". A single-cell lane has no tree and `acc_o` is the cell's P register directly. Each tree level holds one `ACC_W`-bit adder per pair, so the longest path between registers is one 82-bit addition for the LQR lane.

The cells could have been chained through the DSP's PCIN/PCOUT cascade instead of a fabric tree. `panda_dsp` exposes `pcin_i` and `pcout_o`, but `mac_lane` ties `pcin_i` to zero and leaves `pcout_o` open, and `panda_dsp`'s OPMODE never selects the cascade input. [dsp-and-bram.md](dsp-and-bram.md#cascades-pcin-and-pcout) discusses this choice.

### Lane latency

From the edge on which the lane takes `a_i`, `b_i`, `load_i` and `en_i`:

| edge | what happens |
|---|---|
| +0 | DSP A and B registers take the chunks. `load_i` and `en_i` enter `panda_dsp`'s delay registers |
| +1 | the M (multiplier) register holds the product. The OPMODE register takes load or accumulate |
| +2 | the P register adds the product (or loads it). Cell sums are valid (`LANE_CELL_CYCLES = 2`) |
| +2 + k | tree level k |

So `acc_o` is valid `lane_result_cycles = 2 + LEVELS` edges after the operands are taken: 4 for the LQR lane, 2 for the NN lane.

### The accumulation limit of a split lane

Each cell accumulates in 48 bits, and its sum is sign-extended before the shift. The final result is therefore exact only while every cell's running sum stays inside the signed 48-bit range. For the cell that multiplies the two unsigned low chunks this is the binding limit: its products are non-negative and as large as `2^(A_STRIDE + B_STRIDE)`, so after more than `2^(47 - A_STRIDE - B_STRIDE)` terms the sum can pass 2^47, read as negative, and be sign-extended wrongly. The 8-bit `ACCUM_GUARD` does not help because the overflow happens inside the cell.

| board | `A_STRIDE + B_STRIDE` | terms always exact |
|---|---|---|
| panda1 | 24 + 17 = 41 | 64 |
| panda2 | 26 + 17 = 43 | 16 |

The shipped LQR runs 19 columns. That is safe on panda1. On panda2 a worst-case input can give a wrong result: a lane with `A_W = 42`, `B_W = 32`, `ACC_W = 82`, fed 19 terms of `a = 2^26 - 1` and `b = 2^17 - 1`, returns `0x...F97FFB3DA0013` (negative) on panda2 instead of `0x97FFB3DA0013`, while panda1 returns the right value (checked with GHDL and the simulation models in `tb/sim_models/unisim`). The NN's lanes use a single cell, so its 128-column layers are not affected: a 24 x 16 product is at most 2^38 in magnitude and 128 of them fit in 47 bits. No assertion in the code checks this limit. Treating the low-low cell's sum as unsigned (zero-extending it), or asserting `cols <= 2^(47 - A_STRIDE - B_STRIDE)`, would close the gap.

## `bram_store`: one block RAM

`src/matrix_engine/bram_store.vhd` is a simple dual-port memory: one write port and one read port on the same clock.

| generic | default | meaning |
|---|---|---|
| `DEPTH` | 9 | words (the address is `ceil_log2(DEPTH)` bits, and the array is rounded up to a power of two) |
| `DATA_W` | 32 | word width |
| `INIT_FILE` | `""` | initial contents. Empty means uninitialised |

| port | dir | meaning |
|---|---|---|
| `clk_i` | in | PandA clock |
| `wr_addr_i`, `wr_data_i`, `wr_en_i` | in | write port |
| `rd_addr_i` | in | read address |
| `rd_data_o` | out | the word, valid two edges after `rd_addr_i` |

The memory is an array signal with `attribute ram_style of ram : signal is "block"`, which tells synthesis to build it from block RAM rather than distributed (LUT) RAM. The read has two registers, `rd_m` (the RAM's own read register) and `rd_r` (an output register): "PandA has the cycle budget for the output register, thus we can benefit from higher Fmax". The block RAM is inferred, not instantiated. [dsp-and-bram.md](dsp-and-bram.md#block-ram-inferred-with-a-style-attribute) explains what that means for portability and timing.

### Initialisation from `.mem` files

When `INIT_FILE` is not empty, the impure function `load_ram` reads it at elaboration with `std.textio`:

- one word per line, in hexadecimal (`hread`), `HEX_W = 4 * ceil(DATA_W / 4)` bits per word
- the low `DATA_W` bits are kept, so a 26-bit word is written as 7 hex digits and the top two bits are ignored
- empty lines are skipped
- words past the end of the file read zero, and lines past `2^ADDR_W` words are not read
- the path is relative to the tool's working directory: the test scripts run benches from the repository root, and the NN passes a directory prefix (`MEM_DIR`)

The fixture `tb/matrix_engine/examples/bram_init.mem` holds seven 26-bit words (`0000000`, `0000001`, `3ffffff`, ...), which `tb/matrix_engine/bram_init_tb.vhd` reads back as 0, 1, -1, 2^25 - 1, -2^25, 0x1234567, -12345 and a trailing 0.

Without a file the RAM starts uninitialised: `'U'` in simulation, and zero in hardware (Vivado configures block RAM that has no initial value with zeros). The LQR's gain banks have no file, so its gains are undefined in simulation and zero in hardware until the first upload and commit.

## `bram_buffer`: a double-buffered bank

`src/matrix_engine/bram_buffer.vhd` puts `G_NUM_BUFFERS` `bram_store`s (two, in every user) behind one interface, so a writer can fill one while the reader uses the other, and the two swap only between passes. Its header calls this the "coherency protocol for the DMA/BRAM release/acquire handshake".

| generic | default | meaning |
|---|---|---|
| `G_NUM_BUFFERS` | 2 | RAMs in the bank |
| `DEPTH`, `DATA_W` | 9, 32 | as `bram_store` |
| `INIT_FILE` | `""` | initial contents of the buffer that is active after configuration |

| port | dir | meaning |
|---|---|---|
| `clk_i` | in | PandA clock (there is no reset input) |
| `wr_addr_i`, `wr_data_i`, `wr_en_i` | in | write the inactive buffer |
| `commit_i` | in | the inactive buffer is complete: swap at the next pass |
| `rd_addr_i` | in | read the active buffer |
| `rd_data_o` | out | two edges after `rd_addr_i` |
| `pass_start_i` | in | a pass is starting: a pending swap may land now |
| `gen_o` | out | `unsigned(GEN_W - 1 downto 0)`: swaps so far |

The write address and data go to every RAM, and only the inactive one's write enable is raised (`write_buff = (active_buf + 1) mod G_NUM_BUFFERS`). The read address goes to every RAM, and `rd_data_o` selects the active one's output. `active_buf` starts at `G_NUM_BUFFERS - 1`, so the first fill goes to buffer 0, and only buffer `G_NUM_BUFFERS - 1` receives `INIT_FILE`.

### The swap protocol

1. The writer writes the whole matrix into the inactive buffer.
2. The writer pulses `commit_i`. The buffer sets `pending`.
3. On the next edge where `pass_start_i` and `pending` are both high, `active_buf` becomes the filled buffer, `pending` clears and `gen` increments.
4. The writer waits for `gen_o` to change before writing again.

Step 4 matters for two reasons the code states. A commit that arrives while a swap is landing is lost, since the swap clears `pending` on the same edge ("Writer must not pulse commit again until this increments!"). And a write on the swap edge still targets the old inactive buffer, which has just become active (the matrix-engine bench notes "writing on the swap edge races write_buff"). The generation counter also solves the A-B-A problem the header mentions: a writer that reads `gen` cannot mistake two swaps for none.

After a swap the new inactive buffer holds the matrix from two commits ago, not a copy of the active one, so every fill must write the complete matrix.

There is no reset: "loaded contents and the active buffer survive the PandA reset, and only configuration starts from the INIT_FILE buffer". `active_buf`, `pending` and `gen` are not cleared by `init_i` either, so after a PandA reset the controller keeps its last committed gains and `gen` keeps counting.

## `mac_core`: the general engine

`src/matrix_engine/mac_core.vhd` computes `y = W x` for a run-time job of `ROWS x COLS`, `G_LANES` rows at a time.

| generic | default | meaning |
|---|---|---|
| `G_LANES` | 16 | rows computed at once, one `mac_lane` and one bank each |
| `A_W` | `DSP_COEFF_W` | input (x) width |
| `B_W` | `DSP_DATA_W` | weight width |
| `ACC_W` | `DSP_ACC_W` | result width |
| `DEPTH` | 1024 | words per lane bank |
| `MAX_ROWS`, `MAX_COLS` | 128, 128 | the largest job |
| `G_X_LAT` | 0 | cycles from `x_addr_o` to `x_i`: 0 for a live vector, 2 for a `bram_store` (asserted) |
| `INIT_PREFIX` | `""` | lane l's bank starts from `<INIT_PREFIX>_lane<l>.mem` |

| port | dir | meaning |
|---|---|---|
| `clk_i`, `init_i` | in | PandA clock and reset |
| `wr_lane_i`, `wr_addr_i`, `wr_data_i`, `wr_en_i` | in | write one word of one lane's inactive bank |
| `commit_i` | in | swap every lane's bank at the next pass |
| `gen_o` | out | lane 0's generation (all lanes swap on the same edge) |
| `start_i` | in | start a job: `rows_i`, `cols_i`, `w_base_i` and `new_pass_i` are sampled with it |
| `new_pass_i` | in | this job starts a pass and may take a pending swap (default `'1'`) |
| `rows_i`, `cols_i` | in | the job's shape |
| `w_base_i` | in | the job's first word in every lane's bank |
| `x_addr_o` | out | the column wanted this cycle |
| `x_i` | in | that column's input, `G_X_LAT` cycles later |
| `res_valid_o` | out | high for the one cycle a group's sums are presented |
| `res_row_o` | out | the group's first row |
| `res_o` | out | `acc_array(0 to G_LANES - 1)`: lane l's sum is row `res_row_o + l` |
| `busy_o` | out | not idle |
| `done_o` | out | one-cycle pulse after the last group |

### Matrix layout in BRAM

Rows are dealt to lanes in turn: lane l computes rows l, l + `G_LANES`, l + 2 `G_LANES`, ... Group g covers rows `g * G_LANES` to `g * G_LANES + G_LANES - 1`, and the weight for row `g * G_LANES + l`, column `c` lives in lane l's bank at

```
W_BASE + g * COLS + c
```

One read address (`rd_addr = group_base + col`) therefore serves every lane in the same cycle, and the input `x(c)` is broadcast to all of them. A matrix of R rows uses `ceil(R / G_LANES) * COLS` words of each bank, so several matrices (the NN's layers) can sit in one bank at different bases. With one lane (the LQR) the layout is plain row-major: `W(r, c)` at `r * COLS + c`.

```
lane 0 bank:  [ W(0,0) W(0,1) ... W(0,C-1) | W(L,0)   ... W(L,C-1)   | W(2L,0) ... ]
lane 1 bank:  [ W(1,0) W(1,1) ... W(1,C-1) | W(L+1,0) ... W(L+1,C-1) | ...         ]
   ...
lane L-1:     [ W(L-1,0)    ... W(L-1,C-1) | W(2L-1,0) ...           | ...         ]
               ^ W_BASE        group 0       ^ W_BASE + C   group 1
```

In the last group, lanes past the last row compute with whatever their banks hold at those addresses, and the caller must ignore them (`test_mac_core.py` reads "only the valid lanes' slices").

### The state machine

| state | lasts | does |
|---|---|---|
| `IDLE` | until `start_i` | samples the job, sets `group_row = 0`, `group_base = w_base_i`, raises `pass_start` for one cycle if `new_pass_i` |
| `FEED` | `COLS` cycles | presents `rd_addr = group_base + col` and `x_addr_o = col`, `col` counting up |
| `DRAIN` | `mac_drain_cycles(A_W, B_W)` cycles | waits for the last product to reach the lane outputs |
| `CAPTURE` | 1 cycle | `res_valid_o` is high and `res_o` holds the group. Then the next group (`group_row += G_LANES`, `group_base += COLS`) or `DONE` |
| `DONE` | 1 cycle | sets `done_o` for the following cycle and returns to `IDLE` |

`start_i` is only looked at in `IDLE`, so a start while busy is ignored, without an overrun flag. `init_i` returns the machine to `IDLE` and clears the pipeline flags, and resets every DSP register through the lanes. `res_valid_o`, `res_row_o` and `res_o` are combinational from the state and the lane outputs, so a caller must take them in the `CAPTURE` cycle.

### The pipeline

Two pipeline stages in `mac_core` line the input up with the weight before the lane:

```
 FEED cycle (col c)    edge +1                    edge +2                  edge +3 .. +5          + tree
 ------------------    -----------------------    ---------------------    ------------------     ------
 rd_addr = base + c -> bram rd_m              ->  bram rd_r = W(.,c)    \
 x_addr_o = c       -> xa_p1 = x_i (G_X_LAT=0) -> lane_a = x(c)         -> panda_dsp A,B / M / P -> acc
 state = FEED       -> en_p1, ld_p1 (c = 0)    ->  lane_en, lane_load   /
```

With `G_X_LAT = 0` the live input is registered twice (`xa_p1`, `lane_a`) to meet its weight two edges later. With `G_X_LAT = 2` the input comes from a `bram_store` with the same two-edge latency, so it is wired straight to the lane. `lane_load` is high for column 0, so each group starts a fresh sum without a separate clear.

From the last FEED cycle the product takes two edges to reach the lane and three more to reach the cells' P registers. The DRAIN state accounts for this as `MAC_PIPE_CYCLES = 4` cycles plus one per tree level, and the CAPTURE cycle follows.

### Latency

For a job of R rows and C columns on `L = G_LANES` lanes, with `D = mac_drain_cycles(A_W, B_W)`:

```
groups         = ceil(R / L)
cycles/group   = C + D + 1
done_o rises   = groups * (C + D + 1) + 1 edges after the edge that takes start_i
```

Every number here is fixed by generics and the job's shape. The engine never stalls and has no data-dependent path, so the latency of a pass is the same every time.

| job | L | D | groups | cycles/group | `done_o` after start | at 125 MHz |
|---|---|---|---|---|---|---|
| LQR, 3 x 19, 42 x 32 | 1 | 4 + 2 = 6 | 3 | 26 | 79 edges | 632 ns |
| NN layer 0, 128 x 24, 24 x 16 | 16 | 4 | 8 | 29 | 233 edges | 1.86 µs |
| NN layer 1, 128 x 128 | 16 | 4 | 8 | 133 | 1065 edges | 8.52 µs |
| NN layer 2, 3 x 128 | 16 | 4 | 1 | 133 | 134 edges | 1.07 µs |

The LQR figure was confirmed in simulation: a `mac_engine` with `M = 3`, `N = 19` raised `done_o` 79 edges after the start edge and produced the expected sums. The NN's own report, which adds `nn_mlp`'s per-layer overhead, gives 1504 cycles for the whole network (`nn_mlp: 1504 cycles, 16 DSP48E1, 67 RAMB18`). Both are small against the 12 500-cycle servo period at 10 kHz.

The engine does not overlap groups: the pipeline drains completely before CAPTURE, so a group costs `D + 1` cycles beyond its `C` useful ones. For the LQR that is 19 of every 26 cycles. The simplicity buys an exact, fixed schedule, and the servo period leaves ample room.

## `mac_engine`: the LQR's interface

`src/matrix_engine/mac_engine.vhd` is "the single-lane, fixed-shape interface for the LQR built on mac_core".

| generic | default | meaning |
|---|---|---|
| `G_LANES` | 1 | accepted but not used: the core is always built with one lane |
| `M` | 3 | rows (outputs) |
| `N` | 3 | columns (inputs) |

| port | dir | meaning |
|---|---|---|
| `clk_i`, `init_i` | in | PandA clock and reset |
| `wr_addr_i` | in | `unsigned(ceil_log2(M * N) - 1 downto 0)`: row-major gain address |
| `wr_data_i`, `wr_en_i` | in | one `LANE_B_W` gain word |
| `commit_i`, `gen_o` | in, out | as `mac_core` |
| `x_i` | in | `mac_data_vec(0 to N - 1)`: the whole input vector, held for the pass |
| `start_i` | in | start a pass |
| `done_o` | out | one-cycle pulse once every row of `u_o` is in place |
| `u_o` | out | `mac_acc_vec(0 to M - 1)`: one `LANE_ACC_W`-bit sum per row |

It instantiates `mac_core` with `G_LANES => 1`, `A_W => LANE_A_W`, `B_W => LANE_B_W`, `ACC_W => LANE_ACC_W`, `DEPTH => M * N`, `G_X_LAT => 0`, `rows_i => M`, `cols_i => N`, `w_base_i => 0`, and no init file. The core's `x_addr_o` selects the column from the parallel `x_i` (`x_sel <= x_i(x_addr)`), and a process latches each `res_o(0)` into `u_o(res_row)` in the `CAPTURE` cycle. `u_o` is cleared by `init_i`. Every row is latched before `done_o` rises, so a caller may read all of `u_o` on `done_o`.

`x_i` is read live, one column per FEED cycle, so it must not change during a pass. In the LQR, `cond_input` updates its history only on a tick, 12 500 cycles apart.

## `mac_array`: the top-level placeholder

`src/matrix_engine/mac_array.vhd` has the same ports as `mac_engine` plus a generic `G_ENGINES`. With `G_ENGINES = 1` it instantiates one `mac_engine`. With `G_ENGINES > 1` it elaborates a generate block whose constant `unsupported : positive := 0` and `assert false` ("Pipelined topology not yet implemented") stop elaboration. A `TODO` notes the intent: several engines, each with its own dimensions. The LQR instantiates `mac_array` with the default `G_ENGINES = 1`.

## How the LQR uses the engine

```
 lqr_block (PandA registers GAINS_START/GAINS_DATA, COMMIT, GEN)
   └─ lqr_top
        ├─ servo_div  -> tick (10 kHz)
        ├─ cond_input -> x = [pos | vel | prev]  (9 x Q32.10), valid_o = start
        └─ lqr
             x_eng = [ x (9) | u_prev (3) | setpoints (6) | 1.0 (affine) ]   N_INT = 19
             └─ mac_array -> mac_engine -> mac_core (1 lane, 42 x 32 -> 82)
                  u_raw (3 x 82 bits, 35 fraction bits) -> requantise -> u_o (3 x 32 bits)
```

- **Shape.** The shipped block (`src/lqr/a3_m3_vel_prev_uprev_sp2_aff_exp/lqr_block.vhd`) has `M = 3` outputs and `N_INT = n_int(9, 3, 6, 0, true, true, true) = 9 + 3 + 6 + 1 = 19` inputs, so the gain matrix has 57 words and the bank address is `ceil_log2(57) = 6` bits.
- **Gains.** `lqr_block` streams the flattened gain matrix (row-major, Q7.25, per its `.block.ini`) into the inactive bank: a write to `GAINS_START` resets a word counter, and each write to `GAINS_DATA` writes one word at the counter and advances it. The `COMMIT` register's write strobe drives `commit_i`. The generation is readable as `GEN`. The swap lands at the start of the next pass, which comes within one servo period.
- **Start.** `cond_input`'s `valid_o` starts each pass, once per tick after the history is full.
- **Output.** `lqr` rounds each 82-bit row (35 fraction bits) half away from zero to a 32-bit integer and saturates it (`requantise(u_raw(r), PROD_F - OUT_F, OUT_W, HALF_AWAY)`). With `G_UPREV`, the same rows rounded to Q32.10 are stored on `done_o` and fed back as the next pass's `u_prev` columns.

[lqr.md](lqr.md) covers the controller itself.

## How the NN uses the engine

The NN's `nn_mlp` (`src/nn/nn_mlp.vhd`) runs every dense layer on one `mac_core`:

| generic of `mac_core` | value |
|---|---|
| `G_LANES` | `NN_LANES = 16` |
| `A_W`, `B_W`, `ACC_W` | `NN_ACT_W = 24`, `NN_WEIGHT_BITS = 16`, `NN_ACC_BITS = 48` |
| `DEPTH` | `NN_WEIGHT_DEPTH = 2048` |
| `MAX_ROWS`, `MAX_COLS` | the largest layer dimension |
| `G_X_LAT` | 2: each layer's input is a `bram_store` |
| `INIT_PREFIX` | `MEM_DIR & "weights"`: banks start from `weights_lane0.mem` ... `weights_lane15.mem` |

- **Layers as jobs.** Layer k is a job of `NN_LAYER_ROWS(k) x NN_LAYER_COLS(k)` at `NN_LAYER_BASE(k)`. For the generated network these are 128 x 24 at 0, 128 x 128 at 192 and 3 x 128 at 1216. Each lane bank holds 8 x 24 + 8 x 128 + 1 x 128 = 1344 words, which is the line count of each `src/nn/generated/weights_lane<l>.mem`.
- **One swap per pass.** `nn_mlp` raises `new_pass_i` only for layer 0, so a committed weight set is swapped in before the first layer and never between layers ("A pass is one atomic use of the weights").
- **Layer buffers.** Each layer reads its input from its own `bram_store` (one for the normalised inputs, then one per hidden layer), addressed by the core's `x_addr_o`, which is why the core runs with `G_X_LAT = 2`.
- **Draining groups.** `nn_dense` takes a group's `G_LANES` sums and drains them one row per cycle while the core computes the next group, so `nn_mlp` asserts that a multi-group layer has `COLS + D + 1 >= G_LANES` cycles per group.
- **Layout checks.** `nn_mlp` asserts that every layer's `ceil(rows / G_LANES) * cols` words fit below `WEIGHT_DEPTH` from its base.
- **Weights at run time.** `nn_controller` has a weight loader (`nn_weight_loader`) that writes `wr_lane_i`, `wr_addr_i` and `wr_data_i` and pulses `commit_i`, but the PandA block `nn_block` ties its inputs off ("a retrained network means a rebuilt image"). The weights therefore come only from the `.mem` files.

[nn.md](nn.md) covers the network.

## How the PID uses `mac_lane`

`pid_core` and `pid_ff` each own one `mac_lane` sized for their widest product (`W.lane_a`, `W.lane_b` from `pid_formats` and `pid_ff_types`) and drive it with `load_i => '1'`, so every product is a fresh multiply and nothing accumulates in the DSPs. The lane serves as a fully pipelined wide multiplier: the PID issues one product per cycle and takes each result back `W.capture = lane_result_cycles(...) + 2` edges later. On panda1 each lane has 12 cells according to the blocks' own reports. See [pid.md](pid.md).

## Evidence from the test benches

| bench | kind | establishes |
|---|---|---|
| `tb/matrix_engine/mac_lane_tb.vhd` (`mac_lane_td`) | GHDL, self-checking | a 1 x 1-cell lane (`DSP_COEFF_W x DSP_DATA_W`) and a 2 x 2-cell lane (`LANE_A_W x LANE_B_W`) multiply-accumulate three-term sums exactly, `LANE_SETTLE + lane_latency` edges after the enable drops (3 and 5) |
| `tb/matrix_engine/bram_store_tb.vhd` (`bram_store_td`) | GHDL | writes and two-cycle reads |
| `tb/matrix_engine/bram_init_tb.vhd` (`bram_init_td`) | GHDL | `.mem` loading with a 26-bit width that is not a whole number of hex digits, sign handling, zeros past the file |
| `tb/matrix_engine/bram_buffer_tb.vhd` (`bram_buffer_td`) | GHDL | fill, commit, deferred swap at the pass start, generation count |
| `tb/matrix_engine/matrix_engine_tb.vhd` (`mac_engine_td`) | GHDL, `mac_engine` 3 x 3 | identity, lower-triangular, negative, extreme (gains up to 2^24 - 1, inputs of ±(2^17 - 1)) and wide (inputs up to 5 x 10^7) matrices, all as raw integers. Recovery after `init_i` in mid-pass. A gain set staged while a pass runs is not used by that pass ("must not tear"), only by the next |
| `tb/matrix_engine/test_mac_core.py` with `mac_core_tw.vhd` | cocotb | exact products against Python for random shapes (3 x 24, 128 x 24 at base 64, 17 x 128 at base 8, 5 x 1), full-scale operands (20 x 128 of ±2^15 weights and ±2^23 inputs), and a swap between passes with `gen_o` advancing by one. Run for every combination of `G_LANES` in {1, 4, 16} and `G_X_LAT` in {0, 2} with 24 x 16 operands |

All of the GHDL benches above pass on both boards (`PANDA_BOARD=panda1` and `PANDA_BOARD=panda2` with `scripts/run_vhdl_tests.sh`). None of them exercises a split lane with more than three terms, which is why the accumulation limit described above is not caught. See [testing.md](testing.md) for how to run them.
