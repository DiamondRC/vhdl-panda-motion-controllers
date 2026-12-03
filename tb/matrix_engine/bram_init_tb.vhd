--------------------------------------------------------------------------------
--  File:   bram_init_tb.vhd
--  Desc:   A testbench for BRAM contents baked in from file.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.panda_consts.all;
use work.num_utils.all;
use work.mac_utils.all;


entity bram_init_td is
end entity bram_init_td;

architecture rtl of bram_init_td is
    -- System
    constant p_clk_period : time := MASTER_CLK_PERIOD;
    signal sim_done : boolean := false;
    signal fail : std_logic := '0';

    -- Shared
    signal clk_i : std_logic := '0';

    -- Buffer constants: a width that is not a whole number of hex digits.
    constant G_NUM_BUFFERS : natural := 2;
    constant DEPTH : natural := 8;
    constant DATA_W : natural := 26;
    constant INIT_FILE : string := "tb/matrix_engine/examples/bram_init.mem";
    -- Words in the fixture, the rest of the depth reading zero.
    constant FIXTURE_WORDS : natural := 7;
    -- Read latency of the buffer (bram_store's two registers).
    constant READ_LATENCY : positive := 2;

    type word_array is array (natural range <>) of integer;
    constant EXPECTED : word_array(0 to DEPTH - 1) := (
        0, 1, -1, 2 ** 25 - 1, -(2 ** 25), 16#1234567#, -12345, 0
    );

    -- BRAM ports
    signal wr_addr_i : unsigned(ceil_log2(DEPTH) - 1 downto 0)
        := (others => '0');
    signal wr_data_i : signed(DATA_W - 1 downto 0) := (others => '0');
    signal wr_en_i : std_logic := '0';
    signal commit_i : std_logic := '0';
    signal rd_addr_i : unsigned(ceil_log2(DEPTH) - 1 downto 0)
        := (others => '0');
    signal rd_data_o : signed(DATA_W - 1 downto 0);
    signal pass_start_i : std_logic := '0';
    signal gen_o : unsigned(GEN_W - 1 downto 0);

begin

    clkgen : process
    begin
        while not sim_done loop
            clk_i <= not clk_i;
            wait for p_clk_period / 2;
        end loop;
        wait;
    end process;

    uut : entity work.bram_buffer
        generic map (
            G_NUM_BUFFERS => G_NUM_BUFFERS,
            DEPTH => DEPTH,
            DATA_W => DATA_W,
            INIT_FILE => INIT_FILE
        )
        port map (
            clk_i => clk_i,
            wr_addr_i => wr_addr_i,
            wr_data_i => wr_data_i,
            wr_en_i => wr_en_i,
            commit_i => commit_i,
            rd_addr_i => rd_addr_i,
            rd_data_o => rd_data_o,
            pass_start_i => pass_start_i,
            gen_o => gen_o
        );

    stim : process
        procedure expect (
            constant name : in string;
            constant k : in natural;
            constant want : in integer
        ) is
        begin
            rd_addr_i <= to_unsigned(k, rd_addr_i'length);

            for i in 1 to READ_LATENCY + 1 loop
                wait until rising_edge(clk_i);
            end loop;

            wait until falling_edge(clk_i);
            if to_integer(rd_data_o) /= want then
                fail <= '1';
                report name & ": word " & integer'image(k) & " got " &
                    integer'image(to_integer(rd_data_o)) & ", expected " &
                    integer'image(want)
                    severity error;
            end if;
        end procedure;
    begin
        -- Baked contents are live with no write or commit.
        for k in 0 to DEPTH - 1 loop
            expect("baked", k, EXPECTED(k));
        end loop;

        -- The other bank still fills and swaps in on commit.
        for k in 0 to DEPTH - 1 loop
            wr_addr_i <= to_unsigned(k, wr_addr_i'length);
            wr_data_i <= to_signed(100 + k, DATA_W);
            wr_en_i <= '1';
            wait until rising_edge(clk_i);
        end loop;
        wr_en_i <= '0';
        commit_i <= '1';
        wait until rising_edge(clk_i);
        commit_i <= '0';
        pass_start_i <= '1';
        wait until rising_edge(clk_i);
        pass_start_i <= '0';

        for k in 0 to DEPTH - 1 loop
            expect("written", k, 100 + k);
        end loop;
        if gen_o /= 1 then
            fail <= '1';
            report "gen did not advance on the swap" severity error;
        end if;

        wait until rising_edge(clk_i);
        if fail = '0' then
            report "BRAM INIT TESTS PASS" severity note;
        else
            report "BRAM INIT TESTS FAILED" severity failure;
        end if;
        sim_done <= true;
        wait;
    end process;

end architecture rtl;
