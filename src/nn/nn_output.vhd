--------------------------------------------------------------------------------
--  File:   nn_output.vhd
--  Desc:   The command stage of the neural-network controller.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- Output
--
-- Per axis, from the network's raw output and the integral tap.
-- The output is saturated and clamped into the safe DAC output range
-- the network was trained with.
--
-- One axis enters the shaping function per cycle and one multiplier scales
-- each result.
-- start_i samples the inputs. done_o pulses when every axis is out.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.fp_utils.all;
use work.matrix_consts.all;
use work.cost_utils.all;
use work.nn_report.all;

entity nn_output is
    generic (
        N_AXES : positive := 3;
        NET_W : positive := 37;
        STATE_W : positive := 26;
        INTEGRAL_MULT : integer_vector := (0 => 0);
        INTEGRAL_SHIFT : integer_vector := (0 => 0);
        OUTPUT_FRAC : natural := 16;
        CMD_W : positive := 24;
        CMD_FRAC : natural := 8;
        SAFE_LO : integer_vector := (0 => 0);
        SAFE_HI : integer_vector := (0 => 0);

        -- The shaping function (nn_pwl)
        PWL_IN_W : positive := 29;
        PWL_IN_FRAC : natural := 24;
        PWL_SEGMENTS : positive := 1024;
        PWL_SEG_SHIFT : natural := 17;
        PWL_TABLE_W : positive := 26;
        PWL_END : integer := 0;
        PWL_VALUES_FILE : string := "";
        PWL_SLOPES_FILE : string := "";
        ROUNDING : round_mode := HALF_AWAY
    );
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset

        start_i : in std_logic;
        net_i : in acc_array(0 to N_AXES - 1)(NET_W - 1 downto 0);
        integral_i : in acc_array(0 to N_AXES - 1)(STATE_W - 1 downto 0);
        hold_i : in acc_array(0 to N_AXES - 1)(CMD_W - 1 downto 0);

        command_o : out acc_array(0 to N_AXES - 1)(CMD_W - 1 downto 0);
        done_o : out std_logic := '0'
    );
end entity nn_output;

architecture rtl of nn_output is
    -- Constants
    constant INT_MULT_W : positive := max_bits(INTEGRAL_MULT);
    constant LIMIT_W : positive := output_limit_w(SAFE_LO, SAFE_HI);
    constant WIDE_W : positive := NET_W + STATE_W + INT_MULT_W + 2;
    constant CYCLES : natural := output_cycles(N_AXES);

    -- FSM
    type state_t is (IDLE, ISSUE, COLLECT);
    signal state : state_t := IDLE;
    signal ax : natural range 0 to N_AXES - 1 := 0;
    signal collect_ax : natural range 0 to N_AXES - 1 := 0;

    -- Signals
    signal net : acc_array(0 to N_AXES - 1)(NET_W - 1 downto 0);
    signal integral : acc_array(0 to N_AXES - 1)(STATE_W - 1 downto 0);
    signal hold : acc_array(0 to N_AXES - 1)(CMD_W - 1 downto 0);
    signal pwl_x : signed(PWL_IN_W - 1 downto 0) := (others => '0');
    signal pwl_x_valid : std_logic := '0';
    signal pwl_y : signed(PWL_TABLE_W - 1 downto 0);
    signal pwl_y_valid : std_logic;

begin
    assert INTEGRAL_MULT'length = N_AXES and INTEGRAL_SHIFT'length = N_AXES
        and SAFE_LO'length = N_AXES and SAFE_HI'length = N_AXES
        report "nn_output: per-axis generics need N_AXES entries"
        severity failure;
    assert false
        report cost_line(
            "nn_output", CYCLES,
            output_dsp(
                STATE_W, INTEGRAL_MULT, PWL_TABLE_W, SAFE_LO, SAFE_HI
            ),
            0
        )
        severity note;

    u_pwl : entity work.nn_pwl
        generic map (
            SEGMENTS => PWL_SEGMENTS,
            IN_W => PWL_IN_W,
            IN_FRAC => PWL_IN_FRAC,
            SEG_SHIFT => PWL_SEG_SHIFT,
            TABLE_W => PWL_TABLE_W,
            END_VALUE => PWL_END,
            G_ODD => true,
            ROUNDING => ROUNDING,
            VALUES_FILE => PWL_VALUES_FILE,
            SLOPES_FILE => PWL_SLOPES_FILE
        )
        port map (
            clk_i => clk_i,
            x_i => pwl_x,
            x_valid_i => pwl_x_valid,
            y_o => pwl_y,
            y_valid_o => pwl_y_valid
        );

    process(clk_i)
        variable total : signed(WIDE_W - 1 downto 0);
        variable t : signed(PWL_TABLE_W - 1 downto 0);
        variable limit : integer;
        variable cmd : signed(WIDE_W - 1 downto 0);
        variable lo, hi : signed(WIDE_W - 1 downto 0);
    begin
        if rising_edge(clk_i) then
            done_o <= '0';
            pwl_x_valid <= '0';

            if init_i = '1' then
                state <= IDLE;
            else
                case state is
                    when IDLE =>
                        if start_i = '1' then
                            net <= net_i;
                            integral <= integral_i;
                            hold <= hold_i;
                            ax <= 0;
                            collect_ax <= 0;
                            state <= ISSUE;
                        end if;

                    -- One axis' raw output into the shaping function per
                    -- cycle.
                    when ISSUE =>
                        total := resize(net(ax), WIDE_W) + scale_w(
                            integral(ax),
                            INTEGRAL_MULT(INTEGRAL_MULT'low + ax),
                            INT_MULT_W,
                            INTEGRAL_SHIFT(INTEGRAL_SHIFT'low + ax),
                            WIDE_W,
                            ROUNDING
                        );
                        pwl_x <= saturate(total, PWL_IN_W);
                        pwl_x_valid <= '1';
                        if ax = N_AXES - 1 then
                            state <= COLLECT;
                        else
                            ax <= ax + 1;
                        end if;

                    when COLLECT =>
                        if pwl_y_valid = '1' then
                            t := rescale(
                                pwl_y, PWL_IN_FRAC - OUTPUT_FRAC,
                                PWL_TABLE_W, ROUNDING
                            );

                            if t(t'high) = '0' then
                                limit := SAFE_HI(SAFE_HI'low + collect_ax);
                            else
                                limit := -SAFE_LO(SAFE_LO'low + collect_ax);
                            end if;

                            cmd := scale_w(
                                t, limit, LIMIT_W, OUTPUT_FRAC - CMD_FRAC,
                                WIDE_W, ROUNDING
                            ) + resize(hold(collect_ax), WIDE_W);
                            lo := shift_left(
                                to_signed(
                                    SAFE_LO(SAFE_LO'low + collect_ax), WIDE_W
                                ),
                                CMD_FRAC
                            );
                            hi := shift_left(
                                to_signed(
                                    SAFE_HI(SAFE_HI'low + collect_ax), WIDE_W
                                ),
                                CMD_FRAC
                            );

                            if cmd < lo then
                                cmd := lo;
                            elsif cmd > hi then
                                cmd := hi;
                            end if;

                            command_o(collect_ax) <= resize(cmd, CMD_W);
                            if collect_ax = N_AXES - 1 then
                                done_o <= '1';
                                state <= IDLE;
                            else
                                collect_ax <= collect_ax + 1;
                            end if;
                        end if;
                end case;
            end if;
        end if;
    end process;

end architecture rtl;
