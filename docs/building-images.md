# Building PandA images

This page explains how the controllers in this repository get into a PandA FPGA image. It describes the PandABlocks-FPGA framework that every PandA image is built with: how a module is described by a `block.ini` file, how an app lists blocks and how the framework gives each block its register addresses and bus entries, what the generator writes, and why every module's HDL ends up in one VHDL library. It then follows the whole flow from module sources to a flashed and verified board, and ends with a checklist for adding a new controller module. Terms are defined in the [glossary](glossary.md).

## The pieces

An image for the PandA is built from three kinds of sources:

| source | where it lives | what it contributes |
|---|---|---|
| The PandABlocks-FPGA framework | its own repository (this project uses a fork of it, kept in the `panda-bridge` repository under `panda-fpga/`) | the generator, the templates, the carrier top level for each board, the standard blocks (TTLIN, INENC, PCAP, PGEN, ...), the Vivado scripts |
| Controller modules | this repository: the VHDL under `src/` and the block descriptions in `configs/` and `src/lqr/<shape>/` | the motion-controller blocks (the LQR, `servo_pid`, `servo_ff`, the NN block, the reference PID) |
| The root filesystem | a Yocto build (driven by kas) on top of the PandABlocks `meta-panda` layer | the Linux system, the PandA server, and a package that carries the bitstream and its register map |

**PandA** is the PandABox, a Zynq-7000 (XC7Z030) board: an FPGA fabric (the programmable logic, PL) beside a dual-core ARM processing system (PS) running Linux. The **PandA server** on the PS exposes every block's fields over a TCP control port. The FPGA image is a **bitstream** (`panda_top.bin`) plus a **config_d** directory that tells the server which blocks exist and where their registers are.

This repository does not contain a copy of the framework. Building an image means copying the modules into a framework checkout and running the framework's build there.

## The framework model

### Modules, blocks and apps

The framework organises the FPGA design as **modules**, **blocks** and **apps**:

- A **module** is a directory `modules/<name>/` in the framework tree. It holds a block description `<name>.block.ini` and an `hdl/` directory with the VHDL. It can also have `hdl_<platform>/` (platform-specific HDL), `const/` (constraint templates) and other files.
- A **block** is one entry in an app: a named, numbered instance of a module (`LQR`, `PGEN` with `number: 3`, ...). Block names must be upper case with no trailing digits (the generator asserts `([A-Z][0-9A-Z_]*[A-Z]$)|([A-Z]$)`), because the server appends the instance number (`PGEN1`, `PGEN2`, ...).
- An **app** is a file `apps/<app>.app.ini` that lists the blocks one image carries. The app's name must contain only lower-case letters, digits and `-` (it becomes a Yocto package name). The first word of the name before a `-` selects the target board: `pandabox-lqr` builds for `targets/pandabox/`.

A minimal app, from the framework fork (`apps/pandabox-lqr.app.ini`):

```ini
[.]
description: PandABox with the LQR / nonlinear state-feedback motion controller.
target: pandabox
options: !pcap_std_dev
includes: common_soft_blocks.include.ini

[LQR]
module: lqr
site: acp 1
```

| key | in section | meaning |
|---|---|---|
| `target` | `[.]` | the board: `targets/<target>/<target>.target.ini` declares its carrier blocks (TTLIN, TTLOUT, LVDSIN, LVDSOUT, INENC, OUTENC, PCAP, SYSTEM on the PandABox) and its IO sites |
| `includes` | `[.]` | shared block lists read before the app, from `includes/` (`common_soft_blocks.include.ini` lists BITS, CALC, CLOCK, COUNTER, DIV, FILTER, LUT, PCOMP, PULSE, SEQ, PGEN, SRGATE) |
| `options` | `[.]` | FPGA options to switch on or off (`!` negates). Fields can be filtered on them with `if-option` |
| `module` | block | the module directory, by default the section name in lower case |
| `number` | block | how many instances, 1 by default |
| `site` | block | binds the block to an IO site of the target, here the ACP port (see below) |
| `ini` / `block` | block | a block.ini other than `<module>.block.ini` |

The includes and the app are read by one `ConfigParser`, includes first. A section that appears in both keeps its position from the include and takes its values from the app. This is how an app changes the number of a shared soft block (for example `[PGEN]` `number: 3`) without editing the shared include.

### The block.ini file

A `block.ini` describes one module's interface to the rest of the PandA: its VHDL entity and its **fields**. The `[.]` section holds the block's keys, every other section is a field. An excerpt from `configs/nn.block.ini`:

```ini
[.]
description: Neural-network motion controller, three axes (weights built in)
entity: nn_block

[TICK]
type: bit_mux
description: Servo tick: one controller update per rising edge

[POS0]
type: pos_mux
description: Axis 0 position, encoder counts

[REST0]
type: param int
description: Axis 0 rest position, encoder counts: the frame the network was trained in

[STATUS]
type: read
description: Bit 0 busy, bit 1 weight loader error, bit 2 tick overrun (sticky until INIT)

[OUT0]
type: pos_out
description: Axis 0 command, DAC counts
```

Block keys used in this project:

| key | meaning |
|---|---|
| `entity` | the VHDL entity the generated wrapper instantiates (required) |
| `description` | shown by the server and the web interface (required) |
| `interfaces` | IO interfaces the entity needs, carried to it as ports by the wrapper. `interfaces: acp` gives the LQR block its `acp` port to the PS's ACP slave |
| `type` | `dma` switches on the wrapper's DMA master section, for blocks with a long table |
| `constraints`, `ip`, `extra_ios`, `extension`, `block_suffixes`, `gen_wrapper` | used by other framework blocks, not by the modules here |

Every field needs a `type` and a `description`. A field name must match `[A-Z][0-9A-Z_\.]*`.

### Field types

The field type decides three things: which registers the field takes in the block's register page, whether it takes entries on the system buses, and which port the generated wrapper connects it to. The generator (`common/python/configs.py` in the framework) matches the type string against a list of field classes, most specific first.

| type | registers or bus entries | the entity port the wrapper connects | used for |
|---|---|---|---|
| `bit_mux` | two registers: `NAME` (which bit-bus entry to follow) and `NAME_DLY` (a delay in clock cycles) | `name_i : std_logic` | clocks, enables, resets (`INIT`, `TICK`, `ENABLE`) |
| `pos_mux` | one register `NAME` (which position-bus entry to follow) | `name_i : std_logic_vector(31 downto 0)` | positions, setpoints, held commands |
| `param`, `param int`, `param scalar`, `param bit`, `param enum`, `param uint` | one register, written by the host | `NAME : std_logic_vector(31 downto 0)`, plus `NAME_wstb : std_logic` with `wstb: true` | gains, limits, switches |
| `read` (and `read int`, `read scalar`, ...) | one register, read by the host | `NAME`, driven by the entity | status, generation counters |
| `write` (`write action`, ...) | one register, a write strobe with or without a value | `NAME`, plus `NAME_wstb` with `wstb: true` | one-shot actions such as the LQR's `COMMIT` |
| `time` | two registers `NAME_L` and `NAME_H` (a 48-bit time in clock ticks) | `NAME_L`, `NAME_H` | not used here |
| `table` | `NAME_ADDRESS` and `NAME_LENGTH` registers, the data moved by DMA (direct memory access) from a host buffer | the DMA ports of a `type: dma` block | the LQR's tier-1 (`--dma`) variant |
| `table short` | `NAME_START`, `NAME_DATA` and `NAME_LENGTH` registers, the host writing the table word by word into `NAME_DATA` | `NAME_START`, `NAME_DATA`, `NAME_LENGTH` and their `_wstb` strobes with `wstb: true` | the LQR's `GAINS` |
| `bit_out` | one entry on the bit bus per instance | `name_o : std_logic` | `VALID`, `U_VALID`, `OVERRUN` |
| `pos_out` | one entry on the position bus per instance | `name_o : std_logic_vector(31 downto 0)` | controller outputs |
| `ext_out` | one entry on the extension bus (two for `ext_out timestamp`) | as `pos_out` | capture-only values, not used here |

`param scalar` fields carry a `scale:` key, the value of one least-significant bit. The server multiplies the register by it to show a physical value. The scales in this repository are powers of two that match the fixed-point fraction of the parameter (see [fixed-point](fixed-point.md)):

| scale in the block.ini | power of two | used by |
|---|---|---|
| `0.0000000298023223876953125` | 2^-25 | `KP_I`, `KV_I`, `KI_I`, `KD_I`, `KVFF_I`, `KPFF0_I`, `KPFF1_I`, `DT_I` |
| `0.00000095367431640625` | 2^-20 | `KAFF_I` |
| `0.001953125` | 2^-9 | `DT_INV_I` |
| `0.0000000009313225746154785` | 2^-30 | `K_TOT_I` (reference PID only) |

`tb/pids/test_pid_config.py` checks that each scale in `configs/servo_pid.block.ini` and `configs/servo_ff.block.ini` equals `2^-PID_<NAME>_FRAC` from `src/pids/pid/pid_consts.vhd`, so a change of format in the VHDL cannot leave the server showing wrong units.

### Port naming

The generated wrapper connects fields to entity ports by name, so the entity must follow the framework's rule (`common/templates/block_wrapper.vhd.jinja2`):

| field type | port name |
|---|---|
| `bit_mux`, `pos_mux` | `<FIELD>_i` |
| `bit_out`, `pos_out`, `ext_out` | `<FIELD>_o` |
| anything with registers (`param`, `read`, `write`, `table short`, `time`) | each register's name, for example `REST0`, `GAINS_DATA` |
| a field with `wstb: true` | also `<REGISTER>_wstb` for each register |
| `interfaces` | the interface name (`acp`) |
| always | `clk_i` |

VHDL is case-insensitive, so `rest0` in `src/nn/nn_block.vhd` matches the field `REST0`. The wrapper drives no reset port: blocks reset through a `bit_mux` field (`INIT` in every block here). Two tests check the rule before any build: `test_fields_and_ports_agree` in `tb/pids/test_pid_config.py` (for `servo_pid` and `servo_ff`) and in `tb/nn/test_nn_block.py` (for `nn_block`). Each parses the block.ini and the entity and fails on a field without a port or a port without a field.

### The block.ini files in this repository

| file | entity | source |
|---|---|---|
| `configs/servo_pid.block.ini` | `servo_pid` | `src/pids/pid/servo_pid.vhd` |
| `configs/servo_ff.block.ini` | `servo_ff` | `src/pids/pid/servo_ff.vhd` |
| `configs/nn.block.ini` | `nn_block` | `src/nn/nn_block.vhd` |
| `configs/brett_pid.block.ini` | `brett_pid` | `src/pids/brett_pid/brett_pid.vhd` (the reference PID, `brett_pid`) |
| `configs/pid.block.ini` | `pid` | `src/pids/basic_pid/pid.vhd` (an early PID) |
| `src/lqr/a3_m3_vel_prev_uprev_sp2_aff_exp/lqr.block.ini` | `lqr_block` | `src/lqr/a3_m3_vel_prev_uprev_sp2_aff_exp/lqr_block.vhd`, both generated |

Their field budgets, counted from the files:

| block | bit_mux | pos_mux | registers for params, reads and writes | bit_out | pos_out |
|---|---|---|---|---|---|
| `servo_pid` | 3 (`INIT`, `TICK`, `ENABLE`) plus `FF_VALID` | 4 (`POSITION`, `SETPOINT`, `HELD`, `FF`) | 15 | 2 (`VALID`, `OVERRUN`) | 1 (`OUTPUT`) |
| `servo_ff` | 2 (`INIT`, `TICK`) | 1 (`SETPOINT`) | 7 | 1 (`FF_VALID`) | 1 (`FF`) |
| `nn_block` | 3 (`INIT`, `TICK`, `ENABLE`) | 9 (`POS0-2`, `REF0-2`, `HELD0-2`) | 5 (`REST0-2`, `GEN`, `STATUS`) | 1 (`VALID`) | 3 (`OUT0-2`) |
| `lqr_block` (the committed shape) | 1 (`INIT`) | 9 (`POS0-2`, `SP0-2`, `SV0-2`) | `GAINS` (3 registers), `COMMIT`, `GEN`, `EXPORT_STATUS` | 1 (`U_VALID`) | 3 (`U0-2`) |

### Generating the LQR block: `scripts/gen_lqr_block.py`

The LQR's interface depends on its shape: how many axes, how many outputs, which state channels (velocity, previous state, previous output), how many setpoint orders, whether there is an affine (bias) column and whether the state is exported over ACP. The number of gains, and so the `GAINS` table length and the gain-memory address width, follows from these. Writing the block.ini and the adapter entity by hand for each shape would let them drift from the engine's sizing functions, so `scripts/gen_lqr_block.py` writes both from one `Config`.

```
python3 scripts/gen_lqr_block.py [--axes 3] [--m 3] [--div 12500] [--scale 0.256]
    [--no-velocity] [--no-prev] [--no-uprev] [--no-setpoint] [--sp-orders 2]
    [--no-affine] [--no-export] [--base-addr 3FFF0000] [--chunk 8] [--dma] [--stdout]
```

The script uses only the Python standard library and targets Python 3.6 (its docstring notes the older interpreters on the build machines). It:

1. computes the sizes with Python copies of the VHDL sizing functions (`cond_width`, `n_int`, `resolve_ref`), so the table length equals `M * NI` as `lqr_top` computes it
2. writes `lqr.block.ini` (or `lqr_dma.block.ini` with `--dma`) and `lqr_block.vhd` (or `lqr_block_dma.vhd`), the adapter around `lqr_top` with the shape frozen as constants
3. puts them in `src/lqr/<slug>/`, where the slug fingerprints the shape (`a3_m3_vel_prev_uprev_sp2_aff_exp` is 3 axes, 3 outputs, velocity, previous state, previous output, 2 setpoint orders, affine, export). Different shapes never overwrite each other.

With the defaults it prints `# 3 axes, 3 outputs, N=9, REF=6 -> 57 gains (table lines=57, wr_addr=6 bits), setpoint x2, export`. Running it with `--stdout` reproduces the committed files in `src/lqr/a3_m3_vel_prev_uprev_sp2_aff_exp/` exactly (checked at commit `b720b9b`, ignoring blank lines). Both files carry an `AUTOGENERATED` banner: change the shape through the script, not by editing them.

The two tiers differ in how gains arrive: the default (tier 2) block has a `table short` `GAINS` field streamed through registers, `--dma` (tier 1) a long `table` moved by the framework's DMA engine, with `type: dma` on the block and a separate entity name (`lqr_block_dma`) so both can sit in one library. The generated adapter for the export uses a VHDL-2019 **mode view** (`acp : view acp_module`), declared in the framework's `interface_types` package. It can only be compiled inside the framework (see [testing](testing.md) for how the simulations work around it). The LQR's design is in [lqr.md](lqr.md).

## What the generator produces

The framework's generator is `common/python/generate_app.py`, run as `python -m common.python.generate_app <out_dir> apps/<app>.app.ini` from the framework root (the Makefile's `autogen` target does this into `build/apps/<app>/autogen`). It reads the target, the includes and the app, builds a `BlockConfig` for each block and a `FieldConfig` for each field, allocates addresses, then expands Jinja2 templates:

| output | what it is |
|---|---|
| `usage.txt` | the resource summary (block addresses, bit, position and extension bus use against their limits) |
| `config_d/config` | every block and field with its type, for the server |
| `config_d/registers` | every block's base and every field's register numbers or bus indices |
| `config_d/description` | the descriptions |
| `hdl/<entity>_ctrl.vhd` | for every block: the register decode, the bit and position muxes and the `_DLY` delays |
| `hdl/<entity>_wrapper.vhd` | for every soft block: `NUM` instances of the ctrl and the entity, wired by the port rule above |
| `hdl/soft_blocks.vhd` | the instance of every wrapper, its chip select, its bus outputs and any interface (`acp => acp.acp_ARR(0)` for the LQR) |
| `hdl/addr_defines.vhd` | one chip-select constant per block, `<NAME>_CS` |
| `hdl/top_defines_gen.vhd`, `hdl/reg_defines.vhd` | bus lengths and system register numbers |
| `const/constraints.tcl` | the Vivado script fragment that adds each module's `hdl/` and constraints |
| `ip.make`, `sim_server` | the Xilinx IP each block needs, and a simulated server description |

The Makefile adds `hdl/version.vhd` (from `GIT_VERSION`) and `hdl/panda_constants.vhd`. "Generating the top level" means these files: the carrier's own top entity (`targets/pandabox/hdl/pandabox_top.vhd`, `HDL_TOP` in `targets/pandabox/target_incl.tcl`) instantiates `soft_blocks`, which the generator writes to fit the app.

### Block bases

Each block type gets a **block base** (a chip select, also called a block address): the index of its register page. The allocator (`RegisterCounter` in `configs.py`) starts at 2, because 0 and 1 are the system register spaces `*REG` and `*DRV`. It then hands out bases in the order the generator meets blocks:

1. the target's carrier blocks, in `<target>.target.ini` order
2. the soft blocks, in the order of the merged includes and app: every included section first (in include order), then the app's new sections in app order.

`number:` does not take extra bases: all instances of a block share its page. So raising `PGEN` from 2 to 3 moves nothing, while inserting a new block type before an existing one shifts every later base by one.

The register map has fixed geometry (`common/hdl/defines/top_defines.vhd`):

| constant | value | meaning |
|---|---|---|
| `PAGE_NUM` | 5 | 2^5 = 32 block pages (`MOD_COUNT`), so `MAX_BLOCKS = 32` including `*REG` and `*DRV` |
| `PAGE_AW` | 10 | 2^10 32-bit registers per page |
| `BLK_AW` | 6 | 2^6 = 64 registers per instance (`MAX_FIELDS = 64` in the generator) |
| `BLK_NUM` | `PAGE_AW - BLK_AW` = 4 | 2^4 = 16 instances per block at most |

For the PandABox target with the standard soft blocks, the carrier blocks take bases 2 to 9 (TTLIN, TTLOUT, LVDSIN, LVDSOUT, INENC, OUTENC, PCAP, SYSTEM) and the included soft blocks 10 to 21 (BITS, CALC, CLOCK, COUNTER, DIV, FILTER, LUT, PCOMP, PULSE, SEQ, PGEN, SRGATE). The first block an app adds is therefore at base 22. An app with `[LQR]`, `[SERVO_PID]` and `[NN]` in that order puts them at 22, 23 and 24, which is what software that addresses these blocks by base expects. Anything that talks to a block by its base (rather than by name through the server) breaks if a base moves: new blocks go after the existing ones.

### Bus limits

Blocks exchange signals over two system buses, selected at run time by each `bit_mux` and `pos_mux`:

| bus | entries (`RegisterCounter`) | taken by |
|---|---|---|
| bit bus | `MAX_BIT = 128` | every `bit_out`, once per instance |
| position bus | `MAX_POS = 32` | every `pos_out`, once per instance |
| extension bus | `MAX_EXT = 32` | every `ext_out` (two for a timestamp), PCAP only |

The position bus is the scarce one. Each controller output costs one entry per instance, and the standard blocks already use most of the 32: janus's app (the carrier blocks, the standard soft blocks with three PGENs and one each of DIV, FILTER, LUT, PCOMP, PULSE, SEQ and SRGATE, plus the LQR, `servo_pid` and the NN block) reports `Pos bus: 25/32`, `Bit bus: 69/128` and `Block addresses: 25/32` in `usage.txt`. The LQR (3), `servo_pid` (1) and NN (3) take 7 of those 25. The generator stops with `Overflowed pos bus entries` when an app needs more than 32. A block that only needs a value for capture can use `ext_out` instead, and an app can lower the `number:` of standard blocks it does not need.

### One library for every module

The framework adds every module's HDL to one Vivado project with one default library (`xil_defaultlib`, seen as `work` by the VHDL). The generated `constraints.tcl` does, for every block:

```tcl
add_files -quiet -norecurse $TOP_DIR/modules/<module>/hdl/
set_property -quiet FILE_TYPE "VHDL 2019" [get_files $TOP_DIR/modules/<module>/hdl/*.vhd]
```

Three consequences follow:

- **Package and entity names must be unique across all modules in the image**, including the framework's own HDL. Two modules that each carry a package called `fp_utils` either fail to compile or, worse, compile against whichever was analysed last. The reference PID is the example here: `src/pids/brett_pid/constants.vhd` and `src/pids/basic_pid/cascaded_consts.vhd` each declare packages `global_constants`, `global_subtypes`, `global_enums` and `fp_utils`, and `src/global/` declares `global_subtypes` and `fp_utils` too. These sources cannot go into one image with the LQR, PID or NN modules as they are. One way to do it, used by janus's copy of the reference PID, is to rename its packages (`pid_constants`, `pid_subtypes`, `pid_enums`, `pid_fp_utils`).
- **A shared package must be present exactly once.** The LQR, `servo_pid` and the NN block all use `panda_consts`, `num_utils`, `fp_utils`, `matrix_consts`, `mac_utils` and the matrix-engine entities. Put them in one module's `hdl/` (the one every image carries) and leave them out of the others.
- **Only the top of `hdl/` is read** (`-norecurse`). Data files the VHDL reads at elaboration, such as the NN weights (`.mem`), can sit in a subdirectory without being taken for sources.

The `FILE_TYPE "VHDL 2019"` setting applies to the module files too. The sources here are written in VHDL-2008, which Vivado accepts under the 2019 setting, and the generated LQR adapter needs 2019 for its mode view.

Board selection follows the same rule: `src/boards/panda1/` and `src/boards/panda2/` each declare a package `panda_consts` and an entity `panda_dsp`, so a build includes exactly one board directory (the PandABox is `panda1`: XC7Z030, DSP48E1, a 25 x 18 multiplier).

### Files the VHDL reads at elaboration

`bram_store` (`src/matrix_engine/bram_store.vhd`) initialises its memory with an impure function that reads hex words from `INIT_FILE` through `std.textio`. The NN block uses this for its weights, activation tables and biases (`src/nn/generated/*.mem`). The framework's wrapper instantiates `nn_block` without generics, so the location comes from the package constant `NN_MEM_DIR` in `src/nn/nn_paths.vhd`, the default of `nn_block`'s `MEM_DIR` generic. Vivado resolves textio paths from its own run directory, so for an image build `NN_MEM_DIR` must be the absolute path, ending in `/`, of the directory holding the module's copy of the `.mem` files. The committed value is the empty string (simulation passes `MEM_DIR` directly). If the path is wrong, the memories come up empty and the network outputs nothing useful, without a build error.

The network's constants (`src/nn/generated/nn_consts.vhd`) and the `.mem` files are produced by the `nn-motion-control` repository's `export-fpga` command, and `src/nn/generated/nn_manifest.json` records which checkpoint they came from. A different network of the same shape needs only these files replaced. See [nn.md](nn.md).

## The build flow

```
 this repository                    framework checkout                          build host
 ---------------                    ------------------                          ----------
 src/..., configs/*.block.ini  --> modules/<m>/{<m>.block.ini, hdl/}
 nn generated files            --> modules/nn/hdl/{nn_consts.vhd, mem/*.mem}
                                   apps/<app>.app.ini
                                        |
                                        | generate_app (seconds, no Vivado)
                                        v
                                   autogen/: config_d, wrappers, soft_blocks
                                        |
                                        | make carrier_fpga (Vivado, tens of minutes)
                                        v
                                   panda_top.bin + config_d  -----------> Yocto/kas: rootfs.squashfs
                                                                                    |
                                                                                    | copy, check md5, swap, reboot
                                                                                    v
                                                                          the PandA: *IDN?, *BLOCKS?
```

### 1. Copy the modules into the framework

For each block, create `modules/<module>/` in the framework checkout with:

- `<module>.block.ini`, from `configs/` (or `src/lqr/<slug>/lqr.block.ini`)
- `hdl/`, with the module's VHDL from `src/`, the shared packages and entities in exactly one module (see above), and exactly one board's `panda_consts.vhd` and `panda_dsp.vhd`.

The cocotb runner's lists in `tb/cocotb_common.py` (`GLOBAL`, `MATRIX_ENGINE`, `PID`, `NN`) are a good guide to which files each controller needs, in dependency order. For example, `servo_pid` needs `GLOBAL`, `MATRIX_ENGINE` (for `mac_utils` and the DSP wrapper), `src/global/seq_divider.vhd` and the files of `src/pids/pid/`, and the LQR adds `src/conditioning/`, `src/lqr/` and `src/lqr/state_export/`.

Then add the blocks to the app after the existing sections, set `target`, and copy or create `apps/<app>.app.ini`. Build-time choices that live in package constants (the PID's `PID_FEEDFORWARD` and `PID_INTEGRAL_GATE` in `src/pids/pid/pid_consts.vhd`, the LQR's output width `O_I` in `src/lqr/lqr_consts.vhd`) are set in the copies, not through the block.ini.

### 2. Check the configuration before Vivado

Two checks take seconds to a minute and catch most mistakes that would otherwise surface only after a long Vivado run:

1. **Run the generator** in the framework tree: `python -m common.python.generate_app /tmp/chk apps/<app>.app.ini` (the output directory must not exist). Read `/tmp/chk/usage.txt` for the bus budgets and `/tmp/chk/config_d/registers` for the block bases (`grep -E '^(LQR|SERVO_PID|NN) ' /tmp/chk/config_d/registers`). A field without a description, an unknown type, a bad block name, a missing ACP site or an overflowed bus stops the generator with an assertion.
2. **Compile every module's HDL together in one GHDL library**, as Vivado will, and elaborate each block's top entity. This finds package clashes and missing files. GHDL here has no VHDL-2019 libraries, so the LQR's generated adapter (`lqr_block.vhd`) is left out and the LQR is checked down to `lqr_top`. Use the simulation models in `tb/sim_models/unisim/` for the Xilinx primitives (analysed into library `unisim`), as the tests do.

### 3. Synthesis and implementation

The framework builds the bitstream with `make carrier_fpga` (with `APP_NAME=<app>` and, to stamp a version, `GIT_VERSION=<x.y.z>`), after a `CONFIG` file in the framework root sets `BUILD_DIR`, `APP_NAME`, `VIVADO_VER` (2023.2 by default) and `VIVADO` (the path of Vivado's `settings64.sh`). It needs a machine with Vivado. The Makefile builds the target's IP and processing-system block design first (once per target), then runs `common/scripts/build_top.tcl`:

| step | what happens |
|---|---|
| project | an in-memory project for `xc7z030sbg485-1` (the PandABox), with critical warnings raised to errors |
| sources | the generated HDL, the framework's `common/hdl`, the target's HDL and, through `constraints.tcl`, every module's `hdl/`, all as `VHDL 2019` |
| `synth_design -flatten_hierarchy rebuilt` | synthesis, then `post_synth` checkpoint and timing summary |
| `opt_design`, `place_design`, `phys_opt_design` | placement, then `post_place` checkpoint and timing summary |
| `route_design` | routing, then `post_route` checkpoint, `post_route_utilization_summary.rpt` and `post_route_timing_summary.rpt` |
| timing gate | the build stops with "Timing constraints weren't met." unless the timing summary says the constraints are met |
| `write_bitstream` | `panda_top.bit`, converted by `bootgen` into `panda_top.bin` |

The fabric runs at 125 MHz (`MASTER_CLK_HZ = 125_000_000` and `MASTER_CLK_PERIOD = 8 ns` in `src/boards/panda1/panda_consts.vhd`, an 8 ns period in the target's constraints). Timing is met when the worst negative slack (**WNS**, the worst margin of any path against its clock period) is zero or positive. Read it in `post_route_timing_summary.rpt` (the `WNS(ns)` column). The outputs land in `<BUILD_DIR>/apps/<app>/FPGA/panda_top.bin` and `<BUILD_DIR>/apps/<app>/autogen/config_d/`.

Timing closure is the usual difficulty. The PandABox's XC7Z030 is a mid-sized part, and an image with all three controllers and the standard blocks fills most of it. Ways to recover a failing build, roughly in order of cost:

- leave out a block the image does not need (each controller is a separate block, and the reference PID is large)
- lower the `number:` of standard blocks
- use stronger Vivado directives on `place_design`, `phys_opt_design` and `route_design` (for example `Explore`) and a post-route `phys_opt_design`, by editing `build_top.tcl` in the framework checkout
- add pipeline stages in the controller (see [dsp-and-bram.md](dsp-and-bram.md) for the latency each design budgets).

`constr/basic_pid.xdc` and `constr/mac_engine.xdc` in this repository are stand-alone constraints (an 8 ns clock on `clk_i` and pin assignments) for synthesising a single design out of the framework to look at its timing and resources. They are not used by the image build.

### 4. The root filesystem

The bitstream and `config_d` are not flashed on their own. They are packaged into the board's root filesystem image (`rootfs.squashfs`), together with the PandA server, by a Yocto build. The Yocto build is driven by **kas** (a tool that checks out the layers named in a `kas.yml` and runs BitBake, usually inside its own container, `kas-container`). The `panda-bridge` repository's `kas.yml` includes the PandABlocks `meta-panda` layer at a pinned commit and adds a local layer. In that layer, a recipe (`recipes-panda/panda-fpga-lqr`) installs `panda_top.bin`, `config_d`, `extensions` and `ipmi.ini` under `/opt/share/<package>/`, where the server loads them at start-up.

To build: copy `panda_top.bin` and the generated `config_d` into the recipe's `files/` directory, then run `kas-container build kas.yml` with `DL_DIR` and `SSTATE_DIR` pointing at persistent caches (the first build takes hours, later ones minutes). The image appears under `build/tmp/deploy/images/pandabox/rootfs.squashfs`.

Two practical points:

- **Ship `config_d` exactly as generated.** In `description`, the sub-fields of a table (the LQR's `K` column of `GAINS`) are indented by 8 spaces. Re-indented, the server takes them for unknown fields and clients that read table descriptions fail.
- **If the image does not pick up a new bitstream**, BitBake has reused a cached build of the package: clear it with `bitbake -c cleansstate <package>` (inside `kas-container shell kas.yml -c '...'`) and build again.

Only the root filesystem changes for an FPGA or server change. The boot files (`boot.bin`, the kernel, the device tree) stay as they are unless the kernel or device tree itself changes.

### 5. Flashing

Flashing replaces `/boot/rootfs.squashfs` on the board's SD card over SSH (as root) and reboots. The safe order:

1. copy the new image to a temporary name, `/boot/rootfs.squashfs.new`
2. check its md5 on the board against the build's
3. only then keep the running image (`cp /boot/rootfs.squashfs /boot/rootfs.squashfs.prev`), move the new one into place, `sync` and reboot.

Never delete the running image first: a failed copy then leaves a board that cannot boot, and recovery means taking out the SD card and restoring an image on its boot partition from another machine. Keeping the previous image as `.prev` gives a one-command rollback when the new image boots but misbehaves.

Two board-level details matter:

- The board's root is the squashfs image under an overlay whose writable layer persists across reboots. A file edited on the board (for example a hand-edited `config_d/description`) hides the same file in every later image. Clear stale files in the overlay's upper layer, not through the merged path (deleting there leaves a whiteout that hides the image's file too).
- Reloading the FPGA interrupts every signal the PandA produces. Anything downstream that acts on PandA outputs (for example a motion controller passing PandA commands to amplifiers) should be stopped before flashing.

### 6. Verification

About a minute after the reboot the server answers on its TCP control port (8888). Three queries confirm the image:

| query | what it proves |
|---|---|
| `*IDN?` | the reply includes the FPGA version. Bump `GIT_VERSION` for every bitstream so this proves the new image took |
| `*BLOCKS?` | the list of blocks with their instance counts: the new blocks are present |
| a field read such as `NN1.GEN?` or `LQR1.GEN?` | the block's registers answer. For the LQR, `GEN` counting up after a gain commit proves the gain path |

A stricter check compares every block and field the server reports with the `config_d` the build produced. Before connecting a controller's output to anything that drives hardware, check that the outputs are idle (a disabled controller outputs its `HELD` input, and `INIT` zeroes the NN block's outputs).

### Automation: janus

The janus repository (`janus-motus`) automates this flow as one way to do it. Its `fpga/sources.toml` lists, per module, which files of this repository go into `modules/<module>/hdl/` (the shared packages and the matrix engine live once, in the `lqr` module) and the package-constant overrides applied to the copies, and `fpga/build.toml` pins the framework commit, the app, the version and the block bases (LQR 22, SERVO_PID 23, NN 24). Its commands, run as `uv run janus-motus image <step>`, map onto the steps above:

| command | step |
|---|---|
| `image sync` | copy the module files from this repository, applying the overrides, and record the upstream commit (`--check` reports drift) |
| `image stage --nn <network>` | fetch the framework at its pin, reset it, lay the modules, the app and a network's `nn_consts.vhd` and `.mem` files over it |
| `image check` | run the generator, compare the block bases with the expected ones, and compile every module's HDL together in GHDL (`lqr_block.vhd` skipped, the LQR elaborated to `lqr_top`) |
| `image fpga` | write `CONFIG` and the absolute `NN_MEM_DIR`, run `make carrier_fpga`, refuse the bitstream unless the post-route summary says timing is met and WNS is not negative |
| `image rootfs` | the kas build with the bitstream and `config_d` in its own layer |
| `image flash` | the md5-checked swap described above, keeping `.prev` and clearing the app's directory from the overlay |
| `image verify` | `*IDN?` against the expected version, every block and field against the built `config_d`, and the command outputs idle |

`src/janus_motus/image.py` holds the implementation and `fpga/README.md` the procedure. Its `implementation_script` adds `Explore` directives to `build_top.tcl`, the measure that closed timing for an image with all three controllers.

## Adding a new controller module

The steps from new RTL (register-transfer level VHDL) to a block on a board:

1. **Write the entity** under `src/<area>/`, with `clk_i`, an `init_i` reset input and ports named by the framework's rule. Reuse `src/global/`, the board package and the matrix engine rather than copying them, and give every new package a name no other module uses. Keep the block's clock at 125 MHz in mind from the start: register DSP48E1 inputs and outputs and budget the latency (see [dsp-and-bram.md](dsp-and-bram.md)).
2. **Write the block.ini** in `configs/<name>.block.ini`: `entity`, `description`, and a field for every port. Use `bit_mux` for strobes and resets, `pos_mux` for 32-bit inputs from other blocks, `param` for host-set values (`param scalar` with a power-of-two `scale` for fixed-point gains), `read` for status, `pos_out`/`bit_out` for outputs. Count the `pos_out` entries against the position bus.
3. **Test it** (see [testing.md](testing.md)): a self-checking VHDL bench or a cocotb test against a Python model, and a `test_fields_and_ports_agree` like the ones in `tb/pids/test_pid_config.py` and `tb/nn/test_nn_block.py`, so the block.ini and the entity cannot drift.
4. **Create the module** in the framework checkout: `modules/<name>/<name>.block.ini` and `modules/<name>/hdl/` with the new sources only (the shared ones are already in another module).
5. **Add the block to the app**, after every existing block so no base moves:

   ```ini
   [MYCTRL]
   module: myctrl
   ```

6. **Run the generator** and read `usage.txt` and `config_d/registers`: the new block's base, its field registers and bus entries, the budgets.
7. **Compile all modules together** in one GHDL library and elaborate the new top, to catch name clashes and missing files.
8. **Build** the bitstream, check WNS, build the root filesystem with the new `panda_top.bin` and `config_d`, flash with the safe order, and verify with `*IDN?`, `*BLOCKS?` and a read of one of the new block's fields.

If the module's interface depends on generics that change between builds (as the LQR's does), write a generator for the block.ini and the adapter, as `scripts/gen_lqr_block.py` does, rather than editing them by hand.
