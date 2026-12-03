--------------------------------------------------------------------------------
--  File:   nn_error_memory.vhd
--  Desc:   An error memory (filter bank) for the neural-network blocks.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- Error memory
--
-- Per axis, N_TAPS - 1 leaky averages of the error and a clamped running
-- integral of it (the last tap), state in Q.STATE_FRAC:
--   average(k) <- DECAY(k) * average(k) + GAIN(k) * error
--   integral   <- clamp(integral + INTEGRAL_GAIN * error, +-INTEGRAL_LIMIT)
--
-- Each product is aligned to the finer binary point,
-- summed and rounded once by ROUNDING and the state saturated to STATE_W.
-- update_i samples the errors and advances one tap per cycle on
-- one pair of multipliers (done_o pulses with the last),
-- clear_i empties the state.
--
-- taps_o is axis-major: tap k of axis a at a * N_TAPS + k.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.fp_utils.all;
use work.matrix_consts.all;
use work.cost_utils.all;
use work.nn_report.all;

entity nn_error_memory is
    generic (
        N_AXES : positive := 3;
        N_TAPS : positive := 4; -- the averages, then the integral
        IN_W : positive := 42;
        IN_FRAC : natural := 10;
        STATE_W : positive := 26;
        STATE_FRAC : natural := 12;
        COEF_FRAC : natural := 20;
        DECAY : integer_vector := (0 => 0);
        GAIN : integer_vector := (0 => 0);
        INTEGRAL_GAIN : integer := 0;
        INTEGRAL_LIMIT : integer := 0;
        ROUNDING : round_mode := HALF_AWAY
    );
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset

        clear_i : in std_logic;
        update_i : in std_logic;
        error_i : in acc_array(0 to N_AXES - 1)(IN_W - 1 downto 0);

        taps_o : out acc_array(0 to N_AXES * N_TAPS - 1)
            (STATE_W - 1 downto 0);
        done_o : out std_logic := '0'
    );
end entity nn_error_memory;

architecture rtl of nn_error_memory is
    -- Constants
    constant STATE_UP : natural := maximum(IN_FRAC - STATE_FRAC, 0);
    constant ERROR_UP : natural := maximum(STATE_FRAC - IN_FRAC, 0);
    constant COMMON : natural := maximum(IN_FRAC, STATE_FRAC) + COEF_FRAC;
    constant DROP : natural := COMMON - STATE_FRAC;
    constant COEF_W : positive := error_memory_coef_w(
        DECAY, GAIN, INTEGRAL_GAIN
    );
    constant SUM_W : natural := maximum(
        STATE_W + STATE_UP, IN_W + ERROR_UP
    ) + COEF_W + 2;
    constant N_STATE : positive := N_AXES * N_TAPS;
    constant CYCLES : natural := error_memory_cycles(N_AXES, N_TAPS);

    -- Signals
    signal taps : acc_array(0 to N_STATE - 1)(STATE_W - 1 downto 0)
        := (others => (others => '0'));
    signal errors : acc_array(0 to N_AXES - 1)(IN_W - 1 downto 0);
    signal busy : std_logic := '0';
    signal ax : natural range 0 to N_AXES - 1 := 0;
    signal tap : natural range 0 to N_TAPS - 1 := 0;

begin
    assert DECAY'length = N_TAPS - 1 and GAIN'length = N_TAPS - 1
        report "nn_error_memory: DECAY and GAIN need N_TAPS - 1 entries"
        severity failure;
    assert false
        report cost_line(
            "nn_error_memory", CYCLES,
            error_memory_dsp(IN_W, STATE_W, DECAY, GAIN, INTEGRAL_GAIN), 0
        )
        severity note;

    taps_o <= taps;

    process(clk_i)
        variable from_state : signed(SUM_W - 1 downto 0);
        variable from_error : signed(SUM_W - 1 downto 0);
        variable next_tap : signed(SUM_W - 1 downto 0);
        variable limit : signed(SUM_W - 1 downto 0);
        variable idx : natural range 0 to N_STATE - 1;
        variable coef : integer;
    begin
        if rising_edge(clk_i) then
            done_o <= '0';

            if init_i = '1' or clear_i = '1' then
                taps <= (others => (others => '0'));
                busy <= '0';
            elsif busy = '0' then
                if update_i = '1' then
                    errors <= error_i;
                    ax <= 0;
                    tap <= 0;
                    busy <= '1';
                end if;
            else
                idx := ax * N_TAPS + tap;
                if tap < N_TAPS - 1 then
                    coef := GAIN(GAIN'low + tap);
                else
                    coef := INTEGRAL_GAIN;
                end if;

                from_error := shift_left(
                    resize(errors(ax) * to_signed(coef, COEF_W), SUM_W),
                    ERROR_UP
                );

                if tap < N_TAPS - 1 then
                    -- A leaky average.
                    from_state := shift_left(
                        resize(
                            taps(idx)
                                * to_signed(DECAY(DECAY'low + tap), COEF_W),
                            SUM_W
                        ),
                        STATE_UP
                    );
                    next_tap := rescale(
                        from_state + from_error, DROP, SUM_W, ROUNDING
                    );
                else
                    -- The integral, clamped against windup.
                    limit := to_signed(INTEGRAL_LIMIT, SUM_W);
                    next_tap := resize(taps(idx), SUM_W)
                        + rescale(from_error, DROP, SUM_W, ROUNDING);
                    if next_tap > limit then
                        next_tap := limit;
                    elsif next_tap < -limit then
                        next_tap := -limit;
                    end if;
                end if;
                taps(idx) <= saturate(next_tap, STATE_W);

                if tap < N_TAPS - 1 then
                    tap <= tap + 1;
                elsif ax < N_AXES - 1 then
                    tap <= 0;
                    ax <= ax + 1;
                else
                    busy <= '0';
                    done_o <= '1';
                end if;
            end if;
        end if;
    end process;

end architecture rtl;
