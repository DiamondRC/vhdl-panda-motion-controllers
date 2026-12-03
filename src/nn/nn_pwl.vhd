--------------------------------------------------------------------------------
--  File:   nn_pwl.vhd
--  Desc:   A piecewise-linear function from tables, for activations and
--          smooth nonlinearities of the neural-network blocks.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- Piecewise-linear function
--
-- Used to create the y = tanh(x) activation functions,
-- can be extended to other piecewise-linear approximations.
--
-- With G_ODD, f is odd.
-- The magnitude's bits above SEG_SHIFT pick one of SEGMENTS segments,
-- the bits below interpolate from the segment's start
-- value by its slope (both tables in BRAM, one word per segment),
-- the product is then rounded by ROUNDING and the sign is restored.
--
-- Past the last segment the result is END_VALUE.
-- 
-- Fully pipelined: one input per cycle,
-- each result LATENCY cycles later with y_valid_o.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.fp_utils.all;
use work.num_utils.all;
use work.cost_utils.all;
use work.nn_report.all;

entity nn_pwl is
    generic (
        SEGMENTS : positive := 1024; -- a power of two
        IN_W : positive := 29;
        IN_FRAC : natural := 24;
        SEG_SHIFT : natural := 17; -- bits of x within a segment
        TABLE_W : positive := 26;
        END_VALUE : integer := 16777212; -- f past the last segment
        G_ODD : boolean := true;
        ROUNDING : round_mode := HALF_AWAY;
        VALUES_FILE : string := "";
        SLOPES_FILE : string := ""
    );
    port (
        clk_i : in std_logic; -- PandA master clock

        x_i : in signed(IN_W - 1 downto 0);
        x_valid_i : in std_logic;

        y_o : out signed(TABLE_W - 1 downto 0);
        y_valid_o : out std_logic
    );
end entity nn_pwl;

architecture rtl of nn_pwl is
    -- Constants
    constant SEG_W : natural := ceil_log2(SEGMENTS);
    constant MAG_W : natural := IN_W;
    -- Cycles from x_i to y_o: index, table read (2), interpolate.
    constant LATENCY : natural := PWL_LATENCY;

    -- Signals
    signal index : unsigned(SEG_W - 1 downto 0) := (others => '0');
    signal value : signed(TABLE_W - 1 downto 0);
    signal slope : signed(TABLE_W - 1 downto 0);

    -- Pipeline registers, stage k holding the sample k cycles old.
    type within_pipe is array (1 to LATENCY - 1) of
        unsigned(SEG_SHIFT - 1 downto 0);
    signal within : within_pipe := (others => (others => '0'));
    signal neg : std_logic_vector(1 to LATENCY - 1) := (others => '0');
    signal beyond : std_logic_vector(1 to LATENCY - 1) := (others => '0');
    signal valid : std_logic_vector(1 to LATENCY) := (others => '0');

begin
    assert G_ODD
        report "nn_pwl: only odd functions (G_ODD) are implemented"
        severity failure;
    assert 2 ** SEG_W = SEGMENTS
        report "nn_pwl: SEGMENTS must be a power of two" severity failure;
    assert SEG_SHIFT < IN_W
        report "nn_pwl: SEG_SHIFT must leave a segment index"
        severity failure;
    -- A segment spans at most one unit, so its step stays within a slope.
    assert SEG_SHIFT <= IN_FRAC
        report "nn_pwl: SEG_SHIFT must not exceed IN_FRAC" severity failure;
    assert bits_for(END_VALUE) <= TABLE_W
        report "nn_pwl: END_VALUE must fit TABLE_W" severity failure;
    assert false
        report cost_line(
            "nn_pwl", LATENCY, pwl_dsp(TABLE_W, SEG_SHIFT),
            pwl_bram18(SEGMENTS, TABLE_W)
        )
        severity note;

    u_values : entity work.bram_store
        generic map (
            DEPTH => SEGMENTS,
            DATA_W => TABLE_W,
            INIT_FILE => VALUES_FILE
        )
        port map (
            clk_i => clk_i,
            wr_addr_i => (others => '0'),
            wr_data_i => (others => '0'),
            wr_en_i => '0',
            rd_addr_i => index,
            rd_data_o => value
        );

    u_slopes : entity work.bram_store
        generic map (
            DEPTH => SEGMENTS,
            DATA_W => TABLE_W,
            INIT_FILE => SLOPES_FILE
        )
        port map (
            clk_i => clk_i,
            wr_addr_i => (others => '0'),
            wr_data_i => (others => '0'),
            wr_en_i => '0',
            rd_addr_i => index,
            rd_data_o => slope
        );

    process(clk_i)
        variable abs_x : signed(MAG_W downto 0);
        variable mag : unsigned(MAG_W - 1 downto 0);
        variable seg : unsigned(MAG_W - SEG_SHIFT - 1 downto 0);
        variable step : signed(TABLE_W + SEG_SHIFT + 1 downto 0);
        variable y : signed(TABLE_W downto 0);
    begin
        if rising_edge(clk_i) then
            -- Stage 1: split the magnitude into segment and offset.
            abs_x := abs(resize(x_i, MAG_W + 1));
            mag := unsigned(abs_x(MAG_W - 1 downto 0));
            seg := mag(MAG_W - 1 downto SEG_SHIFT);

            if seg >= SEGMENTS then
                index <= (others => '1');
                beyond(1) <= '1';
            else
                index <= resize(seg, SEG_W);
                beyond(1) <= '0';
            end if;

            within(1) <= mag(SEG_SHIFT - 1 downto 0);
            neg(1) <= x_i(x_i'high);
            valid(1) <= x_valid_i;

            -- Stages 2-3: wait for the tables.
            for k in 2 to LATENCY - 1 loop
                within(k) <= within(k - 1);
                neg(k) <= neg(k - 1);
                beyond(k) <= beyond(k - 1);
            end loop;

            for k in 2 to LATENCY loop
                valid(k) <= valid(k - 1);
            end loop;

            -- Stage 4: interpolate, hold past the range, restore sign.
            step := resize(
                slope * signed('0' & within(LATENCY - 1)), step'length
            );
            y := resize(value, y'length)
                 + rescale(step, IN_FRAC, y'length, ROUNDING);

            if beyond(LATENCY - 1) = '1' then
                y := to_signed(END_VALUE, y'length);
            end if;
            if neg(LATENCY - 1) = '1' then
                y := -y;
            end if;

            y_o <= saturate(y, TABLE_W);
        end if;
    end process;

    y_valid_o <= valid(LATENCY);

end architecture rtl;
