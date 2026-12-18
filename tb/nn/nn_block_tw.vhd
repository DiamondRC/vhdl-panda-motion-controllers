--------------------------------------------------------------------------------
--  File:   nn_block_tw.vhd
--  Desc:   cocotb top: the PandA NN block beside a reference controller.
--------------------------------------------------------------------------------

-- nn_block takes counts on 32-bit bus words; ref_* is a bare nn_controller
-- the test feeds the same samples already in Q.10 nm (converted in Python by
-- the rule nn_block claims), ticked the conversion latency later. Equal DAC
-- words tick for tick prove the block's conversion, timing and plumbing.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.mac_utils.all;
use work.nn_consts.all;
use work.nn_types.all;

entity nn_block_tw is
    generic (
        MEM_DIR : string := ""
    );
    port (
        clk_i : in std_logic;
        init_i : in std_logic;
        tick_i : in std_logic;
        enable_i : in std_logic;

        -- The block's bus side: three 32-bit words each.
        pos_i : in std_logic_vector(3 * 32 - 1 downto 0);
        ref_i : in std_logic_vector(3 * 32 - 1 downto 0);
        held_i : in std_logic_vector(3 * 32 - 1 downto 0);
        rest_i : in std_logic_vector(3 * 32 - 1 downto 0);
        out_o : out std_logic_vector(3 * 32 - 1 downto 0);
        valid_o : out std_logic;
        gen_o : out std_logic_vector(31 downto 0);
        status_o : out std_logic_vector(31 downto 0);

        -- The reference controller, fed in its own formats.
        ref_tick_i : in std_logic;
        ref_pos_i : in std_logic_vector(NN_AXES * NN_POS_W - 1 downto 0);
        ref_ref_i : in std_logic_vector(NN_AXES * NN_POS_W - 1 downto 0);
        ref_rest_i : in std_logic_vector(NN_AXES * NN_POS_W - 1 downto 0);
        ref_held_i : in std_logic_vector(NN_AXES * NN_CMD_W - 1 downto 0);
        ref_dac_o : out std_logic_vector(NN_AXES * NN_DAC_W - 1 downto 0);
        ref_valid_o : out std_logic
    );
end entity nn_block_tw;

architecture rtl of nn_block_tw is
    signal r_pos, r_ref, r_rest : nn_pos_vec;
    signal r_held, r_command : nn_cmd_vec;
    signal r_dac : nn_dac_vec;
    signal r_gen : unsigned(GEN_W - 1 downto 0);
    signal r_busy : std_logic;
    signal r_status : std_logic_vector(31 downto 0);

    function word(v : std_logic_vector; a : natural) return std_logic_vector is
    begin
        return v((a + 1) * 32 - 1 downto a * 32);
    end function;
begin
    uut : entity work.nn_block
        generic map (MEM_DIR => MEM_DIR)
        port map (
            clk_i => clk_i,
            init_i => init_i,
            tick_i => tick_i,
            enable_i => enable_i,
            pos0_i => word(pos_i, 0),
            pos1_i => word(pos_i, 1),
            pos2_i => word(pos_i, 2),
            ref0_i => word(ref_i, 0),
            ref1_i => word(ref_i, 1),
            ref2_i => word(ref_i, 2),
            held0_i => word(held_i, 0),
            held1_i => word(held_i, 1),
            held2_i => word(held_i, 2),
            rest0 => word(rest_i, 0),
            rest1 => word(rest_i, 1),
            rest2 => word(rest_i, 2),
            gen => gen_o,
            status => status_o,
            out0_o => out_o(31 downto 0),
            out1_o => out_o(63 downto 32),
            out2_o => out_o(95 downto 64),
            valid_o => valid_o
        );

    gen_axes : for a in 0 to NN_AXES - 1 generate
        r_pos(a) <= signed(ref_pos_i((a + 1) * NN_POS_W - 1 downto a * NN_POS_W));
        r_ref(a) <= signed(ref_ref_i((a + 1) * NN_POS_W - 1 downto a * NN_POS_W));
        r_rest(a) <= signed(ref_rest_i((a + 1) * NN_POS_W - 1 downto a * NN_POS_W));
        r_held(a) <= signed(ref_held_i((a + 1) * NN_CMD_W - 1 downto a * NN_CMD_W));
        ref_dac_o((a + 1) * NN_DAC_W - 1 downto a * NN_DAC_W) <=
            std_logic_vector(r_dac(a));
    end generate;

    reference : entity work.nn_controller
        generic map (MEM_DIR => MEM_DIR)
        port map (
            clk_i => clk_i,
            init_i => init_i,
            tick_i => ref_tick_i,
            enable_i => enable_i,
            pos_i => r_pos,
            ref_i => r_ref,
            rest_i => r_rest,
            held_i => r_held,
            w_start_i => '0',
            w_word_i => (others => '0'),
            w_valid_i => '0',
            w_commit_i => '0',
            gen_o => r_gen,
            command_o => r_command,
            dac_o => r_dac,
            valid_o => ref_valid_o,
            busy_o => r_busy,
            status_o => r_status
        );
end architecture rtl;
