--------------------------------------------------------------------------------
--  File:   servo_ff.vhd
--  Desc:   The PandA feedforward block: the deltabot feedforward on its own,
--          for a servo_pid built with FF_EXTERNAL.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- Servo feedforward
--
-- The PandA block (configs/servo_ff.block.ini) around one axis of
-- pid_ff(deltabot), with its own pid_timing so it sees what servo_pid does:
-- the same tick, setpoint and timing parameters give the same dt_inv.
--
-- Each accepted tick, once its timing is known, FF carries the term on the
-- position bus, in output units at PID_FF_BUS_FRAC fraction bits, rounded
-- and saturated, and FF_VALID pulses; it is ready before a servo_pid on the
-- same tick reaches its sum.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.panda_consts.all;
use work.global_subtypes.all;
use work.fp_utils.all;
use work.matrix_consts.all;
use work.pid_types.all;
use work.pid_ff_types.all;
use work.pid_consts.all;

entity servo_ff is
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset
        tick_i : in std_logic; -- Servo tick

        setpoint_i : in panda_port; -- nm

        kvff_i : in panda_port;
        kaff_i : in panda_port;
        kpff0_i : in panda_port;
        kpff1_i : in panda_port;
        dt_i : in panda_port;
        dt_inv_i : in panda_port;
        dt_source_i : in panda_port;

        ff_o : out panda_port := (others => '0');
        ff_valid_o : out std_logic := '0'
    );
end entity servo_ff;

architecture rtl of servo_ff is
    signal timing_idle : std_logic := '1';
    signal accept, timing_valid : std_logic;
    signal dt, dt_inv : pid_word;
    signal set_s : pid_words(0 to 0) := (others => (others => '0'));
    signal gains : pid_words(0 to DELTABOT_GAINS - 1);
    signal ff : acc_array(0 to 0)(PID_DELTABOT_W - 1 downto 0);
    signal ff_valid : std_logic_vector(0 to 0);

begin
    gains(GAIN_KVFF) <= signed(kvff_i);
    gains(GAIN_KAFF) <= signed(kaff_i);
    gains(GAIN_KPFF0) <= signed(kpff0_i);
    gains(GAIN_KPFF1) <= signed(kpff1_i);

    -- A tick is taken when the last one's timing is done, as servo_pid's.
    accept <= tick_i and timing_idle and not init_i;

    u_timing : entity work.pid_timing
        generic map (DT_FRAC => PID_DT_FRAC, DT_INV_FRAC => PID_DT_INV_FRAC)
        port map (
            clk_i => clk_i,
            init_i => init_i,
            start_i => accept,
            measure_i => dt_source_i(0),
            dt_i => signed(dt_i),
            dt_inv_i => signed(dt_inv_i),
            dt_o => dt,
            dt_inv_o => dt_inv,
            valid_o => timing_valid
        );

    u_ff : entity work.pid_ff(deltabot)
        generic map (
            N_AXES => 1,
            GAINS => DELTABOT_GAINS,
            GAIN_FRAC => PID_DELTABOT_FRACS,
            SET_W => PID_SET_W,
            DES_FRAC => PID_DES_FRAC,
            DT_INV_FRAC => PID_DT_INV_FRAC,
            SUM_FRAC => PID_SUM_FRAC,
            FF_W => PID_DELTABOT_W,
            ROUNDING => PID_ROUNDING
        )
        port map (
            clk_i => clk_i,
            init_i => init_i,
            start_i => timing_valid,
            set_i => set_s,
            dt_inv_i => dt_inv,
            gains_i => gains,
            ff_o => ff,
            valid_o => ff_valid
        );

    process(clk_i)
    begin
        if rising_edge(clk_i) then
            ff_valid_o <= '0';

            if init_i = '1' then
                timing_idle <= '1';
            elsif accept = '1' then
                set_s(0) <= signed(setpoint_i);
                timing_idle <= '0';
            elsif timing_valid = '1' then
                timing_idle <= '1';
            end if;

            -- The term onto the bus's grid.
            if ff_valid(0) = '1' then
                ff_o <= std_logic_vector(saturate(
                    rescale(
                        ff(0), PID_FF_BUS_SHIFT, PID_DELTABOT_W, PID_ROUNDING
                    ),
                    PANDA_PORT_SIZE
                ));
                ff_valid_o <= '1';
            end if;
        end if;
    end process;

end architecture rtl;
