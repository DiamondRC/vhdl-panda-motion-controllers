# Glossary

Every term used across these pages, in alphabetical order. Where a term belongs to one subsystem, the page that explains it in full is named.

## A

**ACP (Accelerator Coherency Port)**
: An AXI3 slave port on the Zynq-7000 processing system through which the programmable logic can read and write memory coherently with the ARM cores' caches. Writes land in the L2 cache. The LQR exports its state record through it. See [lqr.md](lqr.md#state-export-over-the-acp).

**affine term**
: A constant offset added to a controller's output, implemented in the LQR as one gain column multiplied by a constant 1.0 in the state vector.

**anti-windup**
: Stopping a PID's integral from growing while the output is saturated, so that it does not overshoot when the output comes back into range. See [pid.md](pid.md).

**app (`.app.ini`)**
: The PandABlocks-FPGA file that lists which blocks an image contains and how many of each. The order of the blocks sets their register addresses. See [building-images.md](building-images.md).

**AREG, BREG, MREG, PREG**
: The pipeline registers of a DSP slice: on the A and B inputs, after the multiplier, and on the output P. See [dsp-and-bram.md](dsp-and-bram.md).

**AXI, AXI3**
: Arm's on-chip bus protocol. The Zynq-7000 PS ports use AXI3: bursts of at most 16 beats, with a write ID on the data channel.

## B

**bank**
: One lane's double-buffered weight store (`bram_buffer`): two block RAMs, one in use and one that can be written. See [matrix-engine.md](matrix-engine.md).

**beat, burst**
: One data transfer on an AXI channel, and the sequence of beats that follows one address.

**bit bus**
: The PandA's 128 single-bit signals shared by every block (`MAX_BIT = 128`). A `bit_out` field drives one entry and a `bit_mux` field selects one.

**bit_mux, pos_mux**
: block.ini field types for inputs: a register that selects one signal from the bit bus (1 bit) or the position bus (32 bits).

**bit_out, pos_out**
: block.ini field types for outputs: a block's signal placed on the bit bus or the position bus.

**block**
: A unit of PandA FPGA logic with named fields, described by a `.block.ini` file and instantiated one or more times in an image (SERVO_PID1, NN1, ...).

**block.ini**
: The file that describes a PandA block: its entity, description and fields with their types. The framework generates the register decoding and bus wiring from it. See [building-images.md](building-images.md).

**BRAM, RAMB18, RAMB36**
: Block RAM, the FPGA's dedicated memory. A RAMB36 (36 Kb) can be used as two independent RAMB18s (18 Kb each). Resource counts on these pages are in RAMB18s.

**BRESP**
: The AXI write response code: 00 OKAY, 10 SLVERR (slave error), 11 DECERR (decode error).

**bumpless take-over**
: Enabling a controller without a step in its output. While disabled, the controller outputs `HELD` and prepares its state (for example by preloading its integral) so that its first enabled output equals `HELD`.

## C

**cascade (PCIN, PCOUT)**
: A dedicated route from one DSP slice's output to the next slice's adder, which builds a long sum without using general routing. See [dsp-and-bram.md](dsp-and-bram.md#cascades-pcin-and-pcout).

**cocotb**
: A Python framework for writing test benches that drive a VHDL simulator. See [testing.md](testing.md).

**command residual**
: An NN input: the last command minus the hold feedforward for this tick. See [nn.md](nn.md).

**commit**
: The pulse that marks the inactive weight bank as completely written. The engine swaps banks at the start of the next pass.

**config_d**
: The directory of generated description files (`config`, `registers`, `description`) that the PandA server reads to learn an image's blocks and fields.

**count (encoder count)**
: One least significant bit of the interferometer encoders: 256 pm (0.256 nm).

**counts-to-nm conversion**
: Multiplying encoder counts by 0.256 to get nanometres. It is done in fixed point: 8389/2^15 (+46.7 ppm) in `nm_conversion`, and 4294967/2^24 (−0.07 ppm) in the rewritten PID. See [fixed-point.md](fixed-point.md#the-counts-to-nanometre-conversion).

## D

**DAC**
: Digital-to-analogue converter. On the stage, the controller output is a DAC command for the amplifier, in DAC counts.

**derivative kick**
: A spike in a PID's derivative term when the setpoint steps, which happens when the derivative is taken of the error rather than of the position.

**DMDc**
: Dynamic mode decomposition with control: a data-driven method of fitting a linear model, used on the processing-system side to compute the LQR's bring-up gains.

**DSP slice (DSP48E1, DSP48E2)**
: The FPGA's hard multiply-accumulate block. The DSP48E1 (Zynq-7000) has a 25 × 18-bit signed multiplier and a 48-bit accumulator. The DSP48E2 (Zynq UltraScale+) has a 27 × 18-bit multiplier. On these pages a "cell" is one slice inside a `mac_lane`.

## E

**error memory**
: The NN's per-axis leaky averages of the soft-clipped position error, and a clamped integral of it. See [nn.md](nn.md).

## F

**feedforward**
: A term computed from the setpoint alone (its velocity, acceleration or position) and added to a controller's output, so that the feedback only has to correct what the model does not predict. See [pid.md](pid.md#the-feedforward-socket).

**feedforward socket**
: The rewritten PID's interface for a feedforward term: built in (`pid_ff`), taken from another block (`FF` and `FF_VALID` inputs), or none.

**folded normalisation**
: An NN export option that absorbs the input normalisation into the first layer's weights and biases. See [nn.md](nn.md).

## G

**generation (GEN)**
: A 16-bit count of weight-bank swaps. Software reads it to confirm that new gains or weights are in use. Weights built into the image are generation 0.

**GHDL**
: An open-source VHDL simulator. See [testing.md](testing.md).

**group, job, pass**
: Matrix-engine scheduling terms. A job is one product `W·x`. A group is the set of rows computed together, one per lane. A pass is one complete use of the weights, during which the banks cannot swap. See [matrix-engine.md](matrix-engine.md).

## H

**HALF_AWAY, HALF_EVEN**
: The two rounding modes in `fp_utils`: round ties away from zero, or to the nearest even value. The controllers use HALF_AWAY.

**HELD**
: The input a disabled controller outputs, normally the command currently driving the axis, so that enabling the controller continues from it.

**hold feedforward**
: The NN's 3 × 3 static gain from reference position to the command that holds the stage there.

## I

**inference, instantiation**
: Two ways to get a hardware primitive. Inference lets synthesis map a `*` or an array onto a DSP slice or block RAM. Instantiation names the vendor primitive in the VHDL. See [dsp-and-bram.md](dsp-and-bram.md).

**INIT**
: A controller's reset input (a `bit_mux` field). While high, state is cleared and the output is forced to a safe value. It is not the PandA's global reset.

**integral gate**
: The rewritten PID's rule for which ticks the integral may change on: always (`GATE_ALWAYS`), only while the setpoint moves (`GATE_MOVING`), or only while it is still (`GATE_STILL`).

## L

**L2, PL310**
: The Zynq-7000's shared level-2 cache and its controller (the Arm L2C-310).

**lane**
: One `mac_lane` in the matrix engine: it computes one row's dot product at one term per cycle. Rows are dealt out to lanes in turn.

**LQR (linear-quadratic regulator)**
: A state-feedback controller `u = K·φ`. On these pages it names the block that evaluates any gain matrix K of that form, however K was computed. See [lqr.md](lqr.md).

## M

**MAC**
: Multiply-accumulate: `acc ← acc + a × b`, the operation DSP slices are built for.

**MLP (multilayer perceptron)**
: A neural network made of dense layers, each computing `y = act(W x + b)`.

**mux**
: Multiplexer. In PandA, an input field that selects one signal from a bus.

## N

**num_chunks**
: The number of DSP-sized pieces a wide operand is split into by `mac_lane`. The low pieces are unsigned and the top piece is signed. See [fixed-point.md](fixed-point.md).

## O

**OPMODE**
: The DSP slice's selection of adder inputs. Here the multiplier output plus either zero (load) or the previous sum (accumulate).

**oracle**
: A trusted reference that a design's output is compared against. The rewritten PID's oracle is the frozen reference PID in `tb/pids/reference`.

**output units**
: A controller's output scale. On the stage they are DAC counts, passed unchanged to the amplifier by the CK3M.

**overrun**
: A tick that arrives while the previous one is still being computed. It is dropped and flagged.

## P

**PandA, PandABox, PandABox 2**
: The FPGA-based acquisition and control box these controllers run in. The PandABox uses a Zynq-7000 (`xc7z030sbg485-1`), the PandABox 2 a Zynq UltraScale+ (`xczu6cg-ffvc900-1-e`). The code calls them `panda1` and `panda2`.

**PandABlocks-FPGA**
: The open-source framework that builds PandA FPGA images from blocks, block.ini files and an app. See [building-images.md](building-images.md).

**param**
: A block.ini field type: a 32-bit register written by software. `param scalar` has a scale (used for fixed-point gains), `param int` is raw, `param bit` uses bit 0.

**PL, PS**
: The Zynq's programmable logic (the FPGA fabric) and processing system (the ARM cores).

**position bus**
: The PandA's 32 signals of 32 bits shared by every block (`MAX_POS = 32`), carrying positions, setpoints and commands. It is the scarcest bus resource.

**primed**
: The rewritten PID has seen a tick since INIT, so it has previous samples to take differences against.

**PWL (piecewise-linear)**
: A function evaluated from tables of a start value and a slope per segment. The NN shapes signals with a PWL tanh over [0, 8) in 1024 segments, mirrored for negative inputs.

## Q

**Q format (QI.F, Q.F)**
: A signed fixed-point format: a two's-complement integer read as value × 2^−F. In QI.F, I counts the integer bits including the sign, so Q7.25 is 32 bits wide and Q32.10 is 42 bits. Q.F gives only the fraction bits, with the width stated separately. See [fixed-point.md](fixed-point.md#q-format-conventions).

## R

**requantise**
: Round away some fraction bits, then saturate to the output width (`fp_utils.requantise`).

## S

**saturate**
: Clamp a value to the range of a width. Two's-complement ranges are asymmetric: 4 bits holds −8 to 7.

**scale pipe**
: The NN's shared pipeline that computes `(a + b) × m`, rounds, adds `c` and saturates, used for normalisation and de-normalisation. See [nn.md](nn.md).

**seqlock**
: A single-writer protocol: the writer makes a sequence number odd while it writes and even when done, and a reader accepts a copy only if the number was even and unchanged across the read. The LQR state export uses it.

**servo tick**
: One controller sample period: one pulse on `TICK`. At the stage's 10 kHz, 12,500 cycles of the 125 MHz clock.

**soft clip**
: The NN's limiting of a large error: 50 µm × tanh(error / 50 µm).

**state vector (φ)**
: The vector the LQR gain matrix multiplies: positions plus augmentation blocks (velocities, previous outputs, setpoints, a constant).

**sum grid**
: The binary point all the rewritten PID's terms are rounded to before they are added (Q.25).

## T

**table (table short)**
: A PandA field written as a stream of words through start, data and length registers, without DMA (direct memory access). The LQR loads its gains through one.

**TICK**
: A controller's update input (a `bit_mux` field): one update per rising edge. It should be a one-cycle pulse. `SERVO_PID` and `NN` have one. The LQR has none: it divides the clock itself (`DIV`).

## U

**unisim**
: The Xilinx library of primitive models. The repository has its own GHDL stand-ins in `tb/sim_models/unisim`. See [testing.md](testing.md).

## X

**XDC**
: Xilinx Design Constraints, the constraint file format Vivado reads.
