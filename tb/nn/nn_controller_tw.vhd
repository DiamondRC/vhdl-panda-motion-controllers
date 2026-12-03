--------------------------------------------------------------------------------
--  File:   nn_controller_tw.vhd
--  Desc:   A cocotb test wrapper for nn_controller with flat vector ports.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.mac_utils.all;
use work.nn_consts.all;
use work.nn_types.all;

entity nn_controller_tw is
    generic (
        MEM_DIR : string := ""
    );
    port (
        clk_i : in std_logic;
        init_i : in std_logic;
        tick_i : in std_logic;
        enable_i : in std_logic;
        pos_i : in std_logic_vector(NN_AXES * NN_POS_W - 1 downto 0);
        ref_i : in std_logic_vector(NN_AXES * NN_POS_W - 1 downto 0);
        rest_i : in std_logic_vector(NN_AXES * NN_POS_W - 1 downto 0);
        held_i : in std_logic_vector(NN_AXES * NN_CMD_W - 1 downto 0);

        command_o : out std_logic_vector(NN_AXES * NN_CMD_W - 1 downto 0);
        dac_o : out std_logic_vector(NN_AXES * NN_DAC_W - 1 downto 0);
        valid_o : out std_logic;
        busy_o : out std_logic;
        status_o : out std_logic_vector(31 downto 0);
        -- The controller's reported cycles per tick (nn_types)
        tick_cycles_o : out std_logic_vector(31 downto 0)
    );
end entity nn_controller_tw;

architecture rtl of nn_controller_tw is
    signal pos, ref, rest : nn_pos_vec;
    signal held, command : nn_cmd_vec;
    signal dac : nn_dac_vec;
    signal gen : unsigned(GEN_W - 1 downto 0);
begin
    tick_cycles_o <= std_logic_vector(to_unsigned(NN_TICK_CYCLES, 32));

    gen_axes : for a in 0 to NN_AXES - 1 generate
        pos(a) <= signed(pos_i((a + 1) * NN_POS_W - 1 downto a * NN_POS_W));
        ref(a) <= signed(ref_i((a + 1) * NN_POS_W - 1 downto a * NN_POS_W));
        rest(a) <= signed(rest_i((a + 1) * NN_POS_W - 1 downto a * NN_POS_W));
        held(a) <= signed(held_i((a + 1) * NN_CMD_W - 1 downto a * NN_CMD_W));
        command_o((a + 1) * NN_CMD_W - 1 downto a * NN_CMD_W) <=
            std_logic_vector(command(a));
        dac_o((a + 1) * NN_DAC_W - 1 downto a * NN_DAC_W) <=
            std_logic_vector(dac(a));
    end generate;

    uut : entity work.nn_controller
        generic map (MEM_DIR => MEM_DIR)
        port map (
            clk_i => clk_i,
            init_i => init_i,
            tick_i => tick_i,
            enable_i => enable_i,
            pos_i => pos,
            ref_i => ref,
            rest_i => rest,
            held_i => held,
            w_start_i => '0',
            w_word_i => (others => '0'),
            w_valid_i => '0',
            w_commit_i => '0',
            gen_o => gen,
            command_o => command,
            dac_o => dac,
            valid_o => valid_o,
            busy_o => busy_o,
            status_o => status_o
        );

end architecture rtl;
