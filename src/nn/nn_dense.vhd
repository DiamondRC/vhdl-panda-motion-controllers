--------------------------------------------------------------------------------
--  File:   nn_dense.vhd
--  Desc:   One dense layer's output stage for the neural-network blocks.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- 'Dense' layer (PyTorch's Linear)
--
-- Ultimately performs Wx + B using the MAC Engine acceleration/structuring
-- proved by mac_core.
-- Whilst enable_i is high each group is captured and it emits its rows per
-- cycle.
--
-- Takes the sum plus that row's bias and rescales the result to the next
-- layer's grid by MULT / 2^SHIFT. The result is rounded according to the
-- rounding mode passed and is then saturated to OUT_W.
--
-- A group drains in G_LANES cycles.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.fp_utils.all;
use work.num_utils.all;
use work.matrix_consts.all;
use work.cost_utils.all;
use work.nn_report.all;

entity nn_dense is
    generic (
        ROWS : positive := 128;
        G_LANES : positive := 16;
        ACC_W : positive := 48; -- Sums and biases
        MULT : integer := 1; -- Rescale to the next grid: MULT / 2^SHIFT
        SHIFT : natural := 0;
        OUT_W : positive := 24;
        ROUNDING : round_mode := HALF_AWAY;
        BIAS_FILE : string := ""
    );
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset
        enable_i : in std_logic; -- This layer owns the core's results

        res_valid_i : in std_logic;
        res_row_i : in natural;
        res_i : in acc_array(0 to G_LANES - 1)(ACC_W - 1 downto 0);

        out_valid_o : out std_logic := '0';
        out_row_o : out natural := 0;
        out_o : out signed(OUT_W - 1 downto 0);
        busy_o : out std_logic
    );
end entity nn_dense;

architecture rtl of nn_dense is
    -- Constants
    constant ADDR_W : natural := ceil_log2(ROWS + 1);
    constant SUM_W : natural := ACC_W + 1;
    constant WIDE_W : natural := SUM_W + bits_for(MULT);
    -- Edges from issuing a row to its bias arriving: the registered
    -- address, then bram_store's two read registers.
    constant PIPE : natural := 3;

    -- Signals
    signal sums : acc_array(0 to G_LANES - 1)(ACC_W - 1 downto 0);
    signal first : natural := 0;
    signal count : natural range 0 to G_LANES := 0; -- rows left to issue
    signal lane : natural range 0 to G_LANES - 1 := 0;
    signal bias_addr : unsigned(ADDR_W - 1 downto 0) := (others => '0');
    signal bias : signed(ACC_W - 1 downto 0);

    -- Issue pipeline: valid, row and sum, waiting for the bias.
    type acc_pipe is array (1 to PIPE) of signed(ACC_W - 1 downto 0);
    type row_pipe is array (1 to PIPE) of natural;
    signal p_valid : std_logic_vector(1 to PIPE) := (others => '0');
    signal p_row : row_pipe := (others => 0);
    signal p_acc : acc_pipe := (others => (others => '0'));

begin
    assert SHIFT < WIDE_W
        report "nn_dense: SHIFT must be below the product's width"
        severity failure;
    assert false
        report cost_line(
            "nn_dense", PIPE, dense_dsp(ACC_W, MULT),
            dense_bram18(ROWS, ACC_W)
        )
        severity note;

    u_bias : entity work.bram_store
        generic map (
            DEPTH => ROWS,
            DATA_W => ACC_W,
            INIT_FILE => BIAS_FILE
        )
        port map (
            clk_i => clk_i,
            wr_addr_i => (others => '0'),
            wr_data_i => (others => '0'),
            wr_en_i => '0',
            rd_addr_i => bias_addr(ceil_log2(ROWS) - 1 downto 0),
            rd_data_o => bias
        );

    busy_o <= '1' when count /= 0 or p_valid /= (p_valid'range => '0')
        else '0';

    process(clk_i)
        variable sum : signed(SUM_W - 1 downto 0);
        variable scaled : signed(WIDE_W - 1 downto 0);
    begin
        if rising_edge(clk_i) then
            out_valid_o <= '0';

            if init_i = '1' then
                count <= 0;
                p_valid <= (others => '0');
            else
                -- Capture a group of sums.
                if enable_i = '1' and res_valid_i = '1' then
                    sums <= res_i;
                    first <= res_row_i;
                    lane <= 0;
                    count <= minimum(G_LANES, ROWS - res_row_i);
                end if;

                -- Issue one row a cycle: address its bias.
                p_valid(1) <= '0';
                if count /= 0 and not (enable_i = '1' and res_valid_i = '1')
                then
                    bias_addr <= to_unsigned(first + lane, ADDR_W);
                    p_valid(1) <= '1';
                    p_row(1) <= first + lane;
                    p_acc(1) <= sums(lane);
                    count <= count - 1;
                    if lane < G_LANES - 1 then
                        lane <= lane + 1;
                    end if;
                end if;

                for k in 2 to PIPE loop
                    p_valid(k) <= p_valid(k - 1);
                    p_row(k) <= p_row(k - 1);
                    p_acc(k) <= p_acc(k - 1);
                end loop;

                -- The bias has arrived: add, rescale, saturate.
                if p_valid(PIPE) = '1' then
                    sum := resize(p_acc(PIPE), SUM_W) + resize(bias, SUM_W);
                    scaled := scale(sum, MULT, SHIFT, WIDE_W, ROUNDING);
                    out_o <= saturate(scaled, OUT_W);
                    out_row_o <= p_row(PIPE);
                    out_valid_o <= '1';
                end if;
            end if;
        end if;
    end process;

end architecture rtl;
