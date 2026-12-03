--------------------------------------------------------------------------------
--  File:   nn_report.vhd
--  Desc:   Elaboration-time cost of neural-network blocks: cycles, DSPs and
--          block RAM.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;

use work.panda_consts.all;
use work.num_utils.all;
use work.mac_utils.all;
use work.fp_utils.all;
use work.cost_utils.all;

package nn_report is
    -- Cycles of one mac_core job of 'a_w' x 'b_w' operands, from start_i to
    -- done_o: per group of rows its feed, drain and capture.
    function mac_job_cycles(rows, cols, lanes, a_w, b_w : positive)
        return natural;

    -- Each block's cycles from the edge it sees its start to the edge it
    -- raises done. A sequencer that starts the next block on the edge it
    -- sees done adds STAGE_HANDSHAKE cycles per block.
    constant STAGE_HANDSHAKE : natural := 2;
    -- nn_pwl: input to output.
    constant PWL_LATENCY : natural := 4;
    function features_cycles(axes : positive) return natural;
    function error_memory_cycles(axes, taps : positive) return natural;
    function normalise_cycles(inputs : positive) return natural;
    function output_cycles(axes : positive) return natural;
    function denormalise_cycles(outputs : positive) return natural;
    -- nn_mlp: every layer's core job, its output stage's tail, and the
    -- hand-over to the next layer.
    function mlp_cycles(
        rows, cols : integer_vector; lanes, act_w, weight_w : positive
    ) return natural;

    -- nn_network: normalise/hold, layers and de-normalise/hold when built,
    -- each started as the one before finishes.
    function network_cycles(
        inputs : positive;
        rows, cols : integer_vector;
        lanes, act_w, weight_w : positive;
        denormalise : boolean
    ) return natural;

    -- Each block's DSP48E1 and RAMB18 cost from its own generics, shared by
    -- the block's report and a total over a design.
    function pwl_dsp(table_w, seg_shift : positive) return natural;
    function pwl_bram18(segments, table_w : positive) return natural;
    function features_dsp(
        pos_w : positive;
        hold_gain : integer_vector;
        clip_to_mult, clip_from_mult : integer;
        table_w : positive
    ) return natural;
    function error_memory_coef_w(
        decay, gain : integer_vector; integral_gain : integer
    ) return positive;
    function error_memory_dsp(
        in_w, state_w : positive;
        decay, gain : integer_vector;
        integral_gain : integer
    ) return natural;
    function normalise_dsp(in_w : positive; mult : integer_vector)
        return natural;
    function output_limit_w(safe_lo, safe_hi : integer_vector)
        return positive;
    function output_dsp(
        state_w : positive;
        integral_mult : integer_vector;
        table_w : positive;
        safe_lo, safe_hi : integer_vector
    ) return natural;
    function dense_dsp(acc_w : positive; mult : integer) return natural;
    function dense_bram18(rows, acc_w : positive) return natural;
    function denormalise_dsp(in_w : positive; mult : integer_vector)
        return natural;
    -- Every layer's dense stage.
    function dense_total_dsp(acc_w : positive; mult : integer_vector)
        return natural;
    function dense_total_bram18(rows : integer_vector; acc_w : positive)
        return natural;
    -- nn_mlp's core and buffers (its dense stages report their own).
    function mlp_dsp(lanes, act_w, weight_w : positive) return natural;
    function mlp_bram18(
        lanes, depth, weight_w, act_w, inputs : positive;
        rows : integer_vector
    ) return natural;

    -- nn_network: normalise when built, the core and every dense stage,
    -- de-normalise when built.
    function network_dsp(
        normalise : boolean;
        in_w : positive;
        in_mult : integer_vector;
        lanes, act_w, weight_w, acc_w : positive;
        layer_mult : integer_vector;
        denormalise : boolean;
        raw_w : positive;
        out_mult : integer_vector
    ) return natural;
    function network_bram18(
        lanes, depth, weight_w, act_w, acc_w, inputs : positive;
        rows : integer_vector
    ) return natural;

end package nn_report;


package body nn_report is

    function mac_job_cycles(rows, cols, lanes, a_w, b_w : positive)
        return natural is
        constant GROUPS : natural := (rows + lanes - 1) / lanes;
    begin
        -- IDLE -> FEED on start, the groups, then DONE.
        return 1 + GROUPS * (
            cols + mac_drain_cycles(a_w, b_w) + MAC_CAPTURE_CYCLES
        ) + 1;
    end function;

    function features_cycles(axes : positive) return natural is
    begin
        -- The sample, the hold's products, one issue per axis, then the
        -- shaping function and the last collect.
        return axes * axes + axes + 1 + PWL_LATENCY;
    end function;

    function error_memory_cycles(axes, taps : positive) return natural is
    begin
        return axes * taps;
    end function;

    function normalise_cycles(inputs : positive) return natural is
    begin
        return inputs;
    end function;

    function output_cycles(axes : positive) return natural is
    begin
        return axes + 1 + PWL_LATENCY;
    end function;

    function denormalise_cycles(outputs : positive) return natural is
    begin
        return outputs;
    end function;

    function mlp_cycles(
        rows, cols : integer_vector; lanes, act_w, weight_w : positive
    ) return natural is
        -- The core's start register, then after the last group's capture:
        -- its rows through the output stage (nn_dense's three-edge pipe),
        -- the stage going idle, the settle cycle and the next start.
        constant LAYER_OVERHEAD : natural := 6;
        variable groups, tail, n : natural := 0;
    begin
        for k in rows'range loop
            groups := (rows(k) + lanes - 1) / lanes;
            tail := rows(k) - (groups - 1) * lanes;
            n := n + groups * (cols(k) + mac_drain_cycles(act_w, weight_w)
                + MAC_CAPTURE_CYCLES) + tail + LAYER_OVERHEAD;
        end loop;

        -- The finish cycle.
        return n + 1;
    end function;

    function network_cycles(
        inputs : positive;
        rows, cols : integer_vector;
        lanes, act_w, weight_w : positive;
        denormalise : boolean
    ) return natural is
        variable n : natural := normalise_cycles(inputs) + STAGE_HANDSHAKE
            + mlp_cycles(rows, cols, lanes, act_w, weight_w);
    begin
        if denormalise then
            n := n + STAGE_HANDSHAKE + denormalise_cycles(rows(rows'high));
        end if;

        return n;
    end function;

    function denormalise_dsp(in_w : positive; mult : integer_vector)
        return natural is
    begin
        return dsp_count(in_w, max_bits(mult));
    end function;

    function pwl_dsp(table_w, seg_shift : positive) return natural is
    begin
        return dsp_count(table_w, seg_shift + 1);
    end function;

    function pwl_bram18(segments, table_w : positive) return natural is
    begin
        -- Values and slopes.
        return 2 * bram18_count(segments, table_w);
    end function;

    function features_dsp(
        pos_w : positive;
        hold_gain : integer_vector;
        clip_to_mult, clip_from_mult : integer;
        table_w : positive
    ) return natural is
    begin
        -- The hold's multiply-accumulate, the scalings in and out of the
        -- shaping function.
        return dsp_count(pos_w, max_bits(hold_gain))
            + dsp_count(pos_w, bits_for(clip_to_mult))
            + dsp_count(table_w, bits_for(clip_from_mult));
    end function;

    function error_memory_coef_w(
        decay, gain : integer_vector; integral_gain : integer
    ) return positive is
    begin
        return maximum(
            maximum(max_bits(decay), max_bits(gain)), bits_for(integral_gain)
        );
    end function;

    function error_memory_dsp(
        in_w, state_w : positive;
        decay, gain : integer_vector;
        integral_gain : integer
    ) return natural is
        constant COEF_W : positive :=
            error_memory_coef_w(decay, gain, integral_gain);
    begin
        -- The state's decay and the error's gain, one tap a cycle.
        return dsp_count(state_w, COEF_W) + dsp_count(in_w, COEF_W);
    end function;

    function normalise_dsp(in_w : positive; mult : integer_vector)
        return natural is
    begin
        -- The mean-removed input (one bit wider) by its multiplier.
        return dsp_count(in_w + 1, max_bits(mult));
    end function;

    function output_limit_w(safe_lo, safe_hi : integer_vector)
        return positive is
    begin
        -- Either side of the range, negated for the low side.
        return maximum(max_bits(safe_hi), max_bits(safe_lo) + 1);
    end function;

    function output_dsp(
        state_w : positive;
        integral_mult : integer_vector;
        table_w : positive;
        safe_lo, safe_hi : integer_vector
    ) return natural is
    begin
        -- The integral path, the command scaling.
        return dsp_count(state_w, max_bits(integral_mult))
            + dsp_count(table_w, output_limit_w(safe_lo, safe_hi));
    end function;

    function dense_dsp(acc_w : positive; mult : integer) return natural is
    begin
        -- The sum plus bias (one bit wider) by the rescale multiplier.
        return dsp_count(acc_w + 1, bits_for(mult));
    end function;

    function dense_bram18(rows, acc_w : positive) return natural is
    begin
        return bram18_count(rows, acc_w);
    end function;

    function dense_total_dsp(acc_w : positive; mult : integer_vector)
        return natural is
        variable n : natural := 0;
    begin
        for k in mult'range loop
            n := n + dense_dsp(acc_w, mult(k));
        end loop;

        return n;
    end function;

    function dense_total_bram18(rows : integer_vector; acc_w : positive)
        return natural is
        variable n : natural := 0;
    begin
        for k in rows'range loop
            n := n + dense_bram18(rows(k), acc_w);
        end loop;

        return n;
    end function;

    function mlp_dsp(lanes, act_w, weight_w : positive) return natural is
    begin
        return lanes * dsp_count(act_w, weight_w);
    end function;

    function mlp_bram18(
        lanes, depth, weight_w, act_w, inputs : positive;
        rows : integer_vector
    ) return natural is
        -- Double-buffered weight banks, then each layer's input buffer.
        variable n : natural := lanes * 2 * bram18_count(depth, weight_w)
            + bram18_count(inputs, act_w);
    begin
        for k in rows'low to rows'high - 1 loop
            n := n + bram18_count(rows(k), act_w);
        end loop;

        return n;
    end function;

    function network_dsp(
        normalise : boolean;
        in_w : positive;
        in_mult : integer_vector;
        lanes, act_w, weight_w, acc_w : positive;
        layer_mult : integer_vector;
        denormalise : boolean;
        raw_w : positive;
        out_mult : integer_vector
    ) return natural is
        variable n : natural := mlp_dsp(lanes, act_w, weight_w)
            + dense_total_dsp(acc_w, layer_mult);
    begin
        if normalise then
            n := n + normalise_dsp(in_w, in_mult);
        end if;
        if denormalise then
            n := n + denormalise_dsp(raw_w, out_mult);
        end if;

        return n;
    end function;

    function network_bram18(
        lanes, depth, weight_w, act_w, acc_w, inputs : positive;
        rows : integer_vector
    ) return natural is
    begin
        return mlp_bram18(lanes, depth, weight_w, act_w, inputs, rows)
            + dense_total_bram18(rows, acc_w);
    end function;

end package body nn_report;
