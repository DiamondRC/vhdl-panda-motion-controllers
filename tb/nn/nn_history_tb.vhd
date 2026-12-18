--------------------------------------------------------------------------------
--  File:   nn_history_tb.vhd
--  Desc:   Self-checking equivalence of the nn_history architectures.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- Drives 'rtl' and 'shift_line' with the same random fills, pushes, resets and
-- inputs (wide enough to saturate the outputs) and requires identical
-- outputs every cycle, for the deployed shape (8 taps, stride 5) and a
-- small one that wraps its counter often.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

use work.matrix_consts.all;

entity nn_history_td is
end entity nn_history_td;

architecture sim of nn_history_td is
    constant CLK_PERIOD : time := 8 ns;
    constant N_CYCLES : positive := 20000;
    constant N_AXES : positive := 3;
    constant POS_W : positive := 42;
    constant CMD_W : positive := 24;
    -- Narrower than a difference of two inputs, so saturation is exercised.
    constant OUT_W : positive := 32;
    -- Most samples are small so the differences land unsaturated and a
    -- wrong slot shows, a few are full width to exercise saturation.
    constant SMALL_W : positive := 20;
    constant P_WIDE : real := 0.05;
    -- Chances per cycle of each control event.
    constant P_FILL : real := 0.01;
    constant P_PUSH : real := 0.3;
    constant P_INIT : real := 0.002;

    type shape is record
        taps : positive;
        stride : positive;
    end record;
    type shapes is array (natural range <>) of shape;
    constant SHAPES_UNDER_TEST : shapes := ((8, 5), (2, 3));

    signal clk : std_logic := '0';
    signal init, fill, push : std_logic := '0';
    signal pos : acc_array(0 to N_AXES - 1)(POS_W - 1 downto 0)
        := (others => (others => '0'));
    signal cmd : acc_array(0 to N_AXES - 1)(CMD_W - 1 downto 0)
        := (others => (others => '0'));
    signal done : boolean := false;

begin
    clk <= not clk after CLK_PERIOD / 2 when not done;

    gen_shapes : for s in SHAPES_UNDER_TEST'range generate
        constant TAPS : positive := SHAPES_UNDER_TEST(s).taps;
        constant N : positive := N_AXES * TAPS;
        signal reads_a, cmds_a, reads_b, cmds_b : acc_array(0 to N - 1)(
            OUT_W - 1 downto 0
        );
    begin
        u_rtl : entity work.nn_history(rtl)
            generic map (
                N_AXES => N_AXES, TAPS => TAPS,
                STRIDE => SHAPES_UNDER_TEST(s).stride,
                POS_W => POS_W, CMD_W => CMD_W, OUT_W => OUT_W
            )
            port map (
                clk_i => clk, init_i => init, fill_i => fill, push_i => push,
                pos_i => pos, cmd_i => cmd,
                reads_o => reads_a, cmds_o => cmds_a
            );

        u_shift : entity work.nn_history(shift_line)
            generic map (
                N_AXES => N_AXES, TAPS => TAPS,
                STRIDE => SHAPES_UNDER_TEST(s).stride,
                POS_W => POS_W, CMD_W => CMD_W, OUT_W => OUT_W
            )
            port map (
                clk_i => clk, init_i => init, fill_i => fill, push_i => push,
                pos_i => pos, cmd_i => cmd,
                reads_o => reads_b, cmds_o => cmds_b
            );

        check : process(clk)
        begin
            if falling_edge(clk) then
                assert reads_a = reads_b and cmds_a = cmds_b
                    report "Architectures differ, shape " & integer'image(s)
                    severity failure;
            end if;
        end process;
    end generate;

    stimulus : process
        variable seed1, seed2 : positive := 7;
        variable r : real;

        impure function random_signed(width : positive) return signed is
            variable v : signed(width - 1 downto 0);
            variable bits : positive := SMALL_W;
        begin
            uniform(seed1, seed2, r);
            if r < P_WIDE then
                bits := width;
            end if;

            for b in v'range loop
                uniform(seed1, seed2, r);
                v(b) := '1' when r < 0.5 else '0';
            end loop;

            return resize(v(bits - 1 downto 0), width);
        end function;

    begin
        init <= '1';
        wait until rising_edge(clk);
        init <= '0';

        for c in 1 to N_CYCLES loop
            uniform(seed1, seed2, r);
            init <= '1' when r < P_INIT else '0';
            uniform(seed1, seed2, r);
            fill <= '1' when r < P_FILL else '0';
            uniform(seed1, seed2, r);
            push <= '1' when r < P_PUSH else '0';

            for a in 0 to N_AXES - 1 loop
                pos(a) <= random_signed(POS_W);
                cmd(a) <= random_signed(CMD_W);
            end loop;
            wait until rising_edge(clk);
        end loop;

        report "nn_history_td PASSED (" & integer'image(N_CYCLES)
            & " cycles, rtl and shift_line identical)";
        done <= true;
        wait;
    end process;

end architecture sim;
