--------------------------------------------------------------------------------
--  File:   nn_denormalise.vhd
--  Desc:   Output de-normalisation for the neural-network blocks.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- De-normalisation
--
-- Maps N_OUTPUTS, sampled on start_i, back to their original values,
-- one per cycle:
--               output k is x(k) * MULT(k) / 2^SHIFT(k),
-- rounded by ROUNDING, plus OFFSET(k) (in output units), saturated to OUT_BITS.
-- One multiplier serves every output.
--
-- done_o pulses with the last, when y_o holds them all.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.fp_utils.all;
use work.matrix_consts.all;
use work.cost_utils.all;
use work.nn_report.all;

entity nn_denormalise is
    generic (
        N_OUTPUTS : positive := 3;
        IN_W : positive := 37;
        OUT_BITS : positive := 32;
        OUT_W : positive := 32;
        MULT : integer_vector := (0 => 1);
        SHIFT : integer_vector := (0 => 0);
        OFFSET : integer_vector := (0 => 0);
        ROUNDING : round_mode := HALF_AWAY
    );
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset

        start_i : in std_logic;
        x_i : in acc_array(0 to N_OUTPUTS - 1)(IN_W - 1 downto 0);

        y_o : out acc_array(0 to N_OUTPUTS - 1)(OUT_W - 1 downto 0);
        done_o : out std_logic := '0'
    );
end entity nn_denormalise;

architecture rtl of nn_denormalise is
    -- Constants
    constant MULT_W : positive := max_bits(MULT);
    constant WIDE_W : positive := IN_W + MULT_W + 1;
    constant CYCLES : natural := denormalise_cycles(N_OUTPUTS);

    -- Signals
    signal busy : std_logic := '0';
    signal slot : natural range 0 to N_OUTPUTS - 1 := 0;
    signal vals : acc_array(0 to N_OUTPUTS - 1)(IN_W - 1 downto 0);

begin
    assert MULT'length = N_OUTPUTS and SHIFT'length = N_OUTPUTS
        and OFFSET'length = N_OUTPUTS
        report "nn_denormalise: MULT, SHIFT and OFFSET need N_OUTPUTS entries"
        severity failure;
    assert OUT_BITS <= OUT_W
        report "nn_denormalise: OUT_BITS must fit OUT_W" severity failure;
    assert max_bits(OFFSET) <= OUT_BITS
        report "nn_denormalise: every OFFSET must fit OUT_BITS"
        severity failure;
    assert OUT_BITS < WIDE_W
        report "nn_denormalise: OUT_BITS must be below the product's width"
        severity failure;
    assert false
        report cost_line(
            "nn_denormalise", CYCLES, denormalise_dsp(IN_W, MULT), 0
        )
        severity note;

    process(clk_i)
        variable scaled : signed(WIDE_W - 1 downto 0);
    begin
        if rising_edge(clk_i) then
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
                scaled := scale_w(
                    vals(slot), MULT(MULT'low + slot), MULT_W,
                    SHIFT(SHIFT'low + slot), WIDE_W, ROUNDING
                ) + to_signed(OFFSET(OFFSET'low + slot), WIDE_W);

                y_o(slot) <= resize(saturate(scaled, OUT_BITS), OUT_W);

                if slot = N_OUTPUTS - 1 then
                    busy <= '0';
                    done_o <= '1';
                else
                    slot <= slot + 1;
                end if;
            end if;
        end if;
    end process;

end architecture rtl;
