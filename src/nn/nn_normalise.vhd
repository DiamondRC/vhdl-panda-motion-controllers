--------------------------------------------------------------------------------
--  File:   nn_normalise.vhd
--  Desc:   Input normalisation for the neural-network blocks.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- Normalisation
--
-- Writes N_INPUTS network inputs per cycle. Input k is:
--              (x(k) - MEAN(k)) * MULT(k) / 2^SHIFT(k),
-- rounded by ROUNDING and saturated to OUT_BITS (stored in OUT_W).
--
-- One multiplier serves every input. done_o pulses with the last write.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.fp_utils.all;
use work.matrix_consts.all;
use work.cost_utils.all;
use work.nn_report.all;

entity nn_normalise is
    generic (
        N_INPUTS : positive := 24;
        IN_W : positive := 48;
        OUT_BITS : positive := 19;
        OUT_W : positive := 24;
        MEAN : integer_vector := (0 => 0);
        MULT : integer_vector := (0 => 1);
        SHIFT : integer_vector := (0 => 0);
        ROUNDING : round_mode := HALF_AWAY
    );
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset

        start_i : in std_logic;
        x_i : in acc_array(0 to N_INPUTS - 1)(IN_W - 1 downto 0);

        wr_addr_o : out natural range 0 to N_INPUTS - 1 := 0;
        wr_data_o : out signed(OUT_W - 1 downto 0);
        wr_en_o : out std_logic := '0';
        done_o : out std_logic := '0'
    );
end entity nn_normalise;

architecture rtl of nn_normalise is
    -- Constants
    constant MULT_W : positive := max_bits(MULT);
    constant DIFF_W : positive := IN_W + 1;
    constant WIDE_W : positive := DIFF_W + MULT_W;
    constant CYCLES : natural := normalise_cycles(N_INPUTS);

    -- Signals
    signal busy : std_logic := '0';
    signal slot : natural range 0 to N_INPUTS - 1 := 0;
    signal vals : acc_array(0 to N_INPUTS - 1)(IN_W - 1 downto 0);

begin
    assert MEAN'length = N_INPUTS and MULT'length = N_INPUTS
        and SHIFT'length = N_INPUTS
        report "nn_normalise: MEAN, MULT and SHIFT need N_INPUTS entries"
        severity failure;
    assert OUT_BITS <= OUT_W
        report "nn_normalise: OUT_BITS must fit OUT_W" severity failure;
    assert max_bits(MEAN) <= IN_W
        report "nn_normalise: every MEAN must fit IN_W" severity failure;
    assert false
        report cost_line("nn_normalise", CYCLES, normalise_dsp(IN_W, MULT), 0)
        severity note;

    process(clk_i)
        variable diff : signed(DIFF_W - 1 downto 0);
    begin
        if rising_edge(clk_i) then
            wr_en_o <= '0';
            done_o <= '0';

            if init_i = '1' then
                busy <= '0';
            elsif busy = '0' then
                if start_i = '1' then
                    vals <= x_i;
                    slot <= 0;
                    busy <= '1';
                end if;
            else
                diff := resize(vals(slot), DIFF_W)
                    - to_signed(MEAN(MEAN'low + slot), DIFF_W);
                wr_addr_o <= slot;
                wr_data_o <= resize(
                    saturate(
                        scale_w(
                            diff, MULT(MULT'low + slot), MULT_W,
                            SHIFT(SHIFT'low + slot), WIDE_W, ROUNDING
                        ),
                        OUT_BITS
                    ),
                    OUT_W
                );
                wr_en_o <= '1';
                if slot = N_INPUTS - 1 then
                    busy <= '0';
                    done_o <= '1';
                else
                    slot <= slot + 1;
                end if;
            end if;
        end if;
    end process;

end architecture rtl;
