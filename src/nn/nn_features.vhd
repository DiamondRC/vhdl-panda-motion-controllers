--------------------------------------------------------------------------------
--  File:   nn_features.vhd
--  Desc:   Per-tick features of the neural-network controller.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- Handles the input features to the network.
--
-- From this tick's position and rest frame reference as well as last tick's,
-- calculate per axis:
--   Velocity and reference velocity, as first finite differences,
--   The error, soft-clipped as clip * tanh(error / clip),
--   The hold feedforward, the reference through HOLD_GAIN (row-major,
--   Q.CMD_FRAC counts after HOLD_SHIFT), clamped to SAFE_LO..SAFE_HI counts.
--
-- One multiply-accumulate per cycle forms the hold.
-- start_i samples the inputs, done_o pulses when every output is valid.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.fp_utils.all;
use work.matrix_consts.all;
use work.cost_utils.all;
use work.nn_report.all;

entity nn_features is
    generic (
        N_AXES : positive := 3;
        POS_W : positive := 42;
        CMD_W : positive := 24;
        CMD_FRAC : natural := 8;
        HOLD_GAIN : integer_vector := (0 => 0);
        HOLD_SHIFT : natural := 0;
        SAFE_LO : integer_vector := (0 => 0);
        SAFE_HI : integer_vector := (0 => 0);
        CLIP_TO_MULT : integer := 1;
        CLIP_TO_SHIFT : natural := 0;
        CLIP_FROM_MULT : integer := 1;
        CLIP_FROM_SHIFT : natural := 0;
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
        pos_i : in acc_array(0 to N_AXES - 1)(POS_W - 1 downto 0);
        ref_i : in acc_array(0 to N_AXES - 1)(POS_W - 1 downto 0);
        pos_prev_i : in acc_array(0 to N_AXES - 1)(POS_W - 1 downto 0);
        ref_prev_i : in acc_array(0 to N_AXES - 1)(POS_W - 1 downto 0);

        clipped_o : out acc_array(0 to N_AXES - 1)(POS_W - 1 downto 0);
        vel_o : out acc_array(0 to N_AXES - 1)(POS_W - 1 downto 0);
        ref_vel_o : out acc_array(0 to N_AXES - 1)(POS_W - 1 downto 0);
        hold_o : out acc_array(0 to N_AXES - 1)(CMD_W - 1 downto 0);
        done_o : out std_logic := '0'
    );
end entity nn_features;

architecture rtl of nn_features is
    -- Constants
    constant GAIN_W : positive := max_bits(HOLD_GAIN);
    constant SUM_W : positive := POS_W + GAIN_W + N_AXES;
    constant CLIP_W : positive := POS_W + bits_for(CLIP_TO_MULT);
    constant CYCLES : natural := features_cycles(N_AXES);

    -- FSM
    type state_t is (IDLE, ACCUMULATE, ISSUE, COLLECT);
    signal state : state_t := IDLE;
    signal ax : natural range 0 to N_AXES - 1 := 0;
    signal col : natural range 0 to N_AXES - 1 := 0;
    signal collect_ax : natural range 0 to N_AXES - 1 := 0;

    -- Signals
    signal ref : acc_array(0 to N_AXES - 1)(POS_W - 1 downto 0);
    signal error : acc_array(0 to N_AXES - 1)(POS_W - 1 downto 0);
    signal hold_sum : signed(SUM_W - 1 downto 0) := (others => '0');
    signal pwl_x : signed(PWL_IN_W - 1 downto 0) := (others => '0');
    signal pwl_x_valid : std_logic := '0';
    signal pwl_y : signed(PWL_TABLE_W - 1 downto 0);
    signal pwl_y_valid : std_logic;

begin
    assert HOLD_GAIN'length = N_AXES * N_AXES
        report "nn_features: HOLD_GAIN needs N_AXES * N_AXES entries"
        severity failure;
    assert SAFE_LO'length = N_AXES and SAFE_HI'length = N_AXES
        report "nn_features: SAFE_LO and SAFE_HI need N_AXES entries"
        severity failure;
    assert false
        report cost_line(
            "nn_features", CYCLES,
            features_dsp(
                POS_W, HOLD_GAIN, CLIP_TO_MULT, CLIP_FROM_MULT, PWL_TABLE_W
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
        variable sum : signed(SUM_W - 1 downto 0);
        variable hold : signed(SUM_W - 1 downto 0);
        variable lo, hi : signed(SUM_W - 1 downto 0);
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
                            for a in 0 to N_AXES - 1 loop
                                error(a) <= ref_i(a) - pos_i(a);
                                vel_o(a) <= pos_i(a) - pos_prev_i(a);
                                ref_vel_o(a) <= ref_i(a) - ref_prev_i(a);
                            end loop;
                            ref <= ref_i;
                            ax <= 0;
                            col <= 0;
                            collect_ax <= 0;
                            hold_sum <= (others => '0');
                            state <= ACCUMULATE;
                        end if;

                    -- One product of the hold feedforward per cycle.
                    -- Each axis' sum is rounded and clamped after its last.
                    when ACCUMULATE =>
                        sum := hold_sum + ref(col) * to_signed(
                            HOLD_GAIN(HOLD_GAIN'low + ax * N_AXES + col),
                            GAIN_W
                        );
                        if col = N_AXES - 1 then
                            hold := rescale(sum, HOLD_SHIFT, SUM_W, ROUNDING);
                            lo := shift_left(
                                to_signed(SAFE_LO(SAFE_LO'low + ax), SUM_W),
                                CMD_FRAC
                            );
                            hi := shift_left(
                                to_signed(SAFE_HI(SAFE_HI'low + ax), SUM_W),
                                CMD_FRAC
                            );

                            if hold < lo then
                                hold := lo;
                            elsif hold > hi then
                                hold := hi;
                            end if;

                            hold_o(ax) <= resize(hold, CMD_W);
                            hold_sum <= (others => '0');
                            col <= 0;

                            if ax = N_AXES - 1 then
                                ax <= 0;
                                state <= ISSUE;
                            else
                                ax <= ax + 1;
                            end if;
                        else
                            hold_sum <= sum;
                            col <= col + 1;
                        end if;

                    -- One axis into the shaping function per cycle
                    when ISSUE =>
                        pwl_x <= saturate(
                            scale(
                                error(ax), CLIP_TO_MULT, CLIP_TO_SHIFT,
                                CLIP_W, ROUNDING
                            ),
                            PWL_IN_W
                        );
                        pwl_x_valid <= '1';

                        if ax = N_AXES - 1 then
                            state <= COLLECT;
                        else
                            ax <= ax + 1;
                        end if;

                    when COLLECT =>
                        if pwl_y_valid = '1' then
                            clipped_o(collect_ax) <= scale(
                                pwl_y, CLIP_FROM_MULT, CLIP_FROM_SHIFT,
                                POS_W, ROUNDING
                            );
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
