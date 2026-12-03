--------------------------------------------------------------------------------
--  File:   mac_core_tw.vhd
--  Desc:   A cocotb test wrapper for mac_core: plain vector ports, the input
--          vector held in a small RAM read live or through a BRAM's latency.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.num_utils.all;
use work.matrix_consts.all;
use work.mac_utils.all;

entity mac_core_tw is
    generic (
        G_LANES : positive := 16;
        A_W : positive := 24;
        B_W : positive := 16;
        ACC_W : positive := 48;
        DEPTH : positive := 512;
        MAX_ROWS : positive := 128;
        MAX_COLS : positive := 128;
        G_X_LAT : natural := 2
    );
    port (
        clk_i : in std_logic;
        init_i : in std_logic;

        wr_lane_i : in std_logic_vector(7 downto 0);
        wr_addr_i : in std_logic_vector(ceil_log2(DEPTH) - 1 downto 0);
        wr_data_i : in std_logic_vector(B_W - 1 downto 0);
        wr_en_i : in std_logic;
        commit_i : in std_logic;
        gen_o : out std_logic_vector(GEN_W - 1 downto 0);

        x_wr_addr_i : in std_logic_vector(7 downto 0);
        x_wr_data_i : in std_logic_vector(A_W - 1 downto 0);
        x_wr_en_i : in std_logic;

        start_i : in std_logic;
        rows_i : in std_logic_vector(7 downto 0);
        cols_i : in std_logic_vector(7 downto 0);
        w_base_i : in std_logic_vector(ceil_log2(DEPTH) - 1 downto 0);

        res_valid_o : out std_logic;
        res_row_o : out std_logic_vector(7 downto 0);
        res_o : out std_logic_vector(G_LANES * ACC_W - 1 downto 0);
        busy_o : out std_logic;
        done_o : out std_logic
    );
end entity mac_core_tw;

architecture rtl of mac_core_tw is
    type x_ram_t is array (0 to MAX_COLS - 1) of signed(A_W - 1 downto 0);
    signal x_ram : x_ram_t := (others => (others => '0'));
    signal x_addr : natural range 0 to MAX_COLS - 1;
    signal x_m : signed(A_W - 1 downto 0) := (others => '0');
    signal x_r : signed(A_W - 1 downto 0) := (others => '0');
    signal x_out : signed(A_W - 1 downto 0);
    signal res_row : natural range 0 to MAX_ROWS - 1;
    signal res : acc_array(0 to G_LANES - 1)(ACC_W - 1 downto 0);
    signal gen : unsigned(GEN_W - 1 downto 0);

    -- Undriven or out-of-range inputs clamp into the core's port ranges.
    function in_range(v : std_logic_vector; lo, hi : natural)
        return natural is
        variable n : natural;
    begin
        if is_x(v) then
            return lo;
        end if;
        n := to_integer(unsigned(v));
        if n < lo then
            return lo;
        elsif n > hi then
            return hi;
        end if;

        return n;
    end function;
begin
    -- The input vector RAM, read live or through two registers like a BRAM.
    process(clk_i)
    begin
        if rising_edge(clk_i) then
            if x_wr_en_i = '1' then
                x_ram(to_integer(unsigned(x_wr_addr_i))) <=
                    signed(x_wr_data_i);
            end if;
            x_m <= x_ram(x_addr);
            x_r <= x_m;
        end if;
    end process;

    x_out <= x_ram(x_addr) when G_X_LAT = 0 else x_r;

    uut : entity work.mac_core
        generic map (
            G_LANES => G_LANES,
            A_W => A_W,
            B_W => B_W,
            ACC_W => ACC_W,
            DEPTH => DEPTH,
            MAX_ROWS => MAX_ROWS,
            MAX_COLS => MAX_COLS,
            G_X_LAT => G_X_LAT
        )
        port map (
            clk_i => clk_i,
            init_i => init_i,
            wr_lane_i => in_range(wr_lane_i, 0, G_LANES - 1),
            wr_addr_i => unsigned(wr_addr_i),
            wr_data_i => signed(wr_data_i),
            wr_en_i => wr_en_i,
            commit_i => commit_i,
            gen_o => gen,
            start_i => start_i,
            rows_i => in_range(rows_i, 1, MAX_ROWS),
            cols_i => in_range(cols_i, 1, MAX_COLS),
            w_base_i => unsigned(w_base_i),
            x_addr_o => x_addr,
            x_i => x_out,
            res_valid_o => res_valid_o,
            res_row_o => res_row,
            res_o => res,
            busy_o => busy_o,
            done_o => done_o
        );

    gen_o <= std_logic_vector(gen);
    res_row_o <= std_logic_vector(to_unsigned(res_row, 8));

    gen_flat : for l in 0 to G_LANES - 1 generate
        res_o((l + 1) * ACC_W - 1 downto l * ACC_W) <=
            std_logic_vector(res(l));
    end generate;

end architecture rtl;
