--------------------------------------------------------------------------------
--  File:   panda_dsp.vhd
--  Desc:   A single DSP48E2 unit on the PandA 2.
--          After the Xilinx HDL Language Template,
--          DSP48E2: 48-bit Multi-Functional Arithmetic Block, UltraScale+
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- One DSP48E2 unit
--
-- The interface and timing of the PandA's panda_dsp: P = A * B on load_i,
-- P += A * B otherwise, A and B registered, then M, then P, which en_i
-- (delayed to meet the product) enables. The multiplier is 27 x 18, and the
-- W multiplexer of the DSP48E2's ALU is held at zero.
--------------------------------------------------------------------------------

library unisim;
use unisim.vcomponents.all;

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.panda_consts.all;

entity panda_dsp is
    port (
        clk_i, rst_i, load_i, en_i : in std_logic;
        a_i : in signed(DSP_COEFF_W - 1 downto 0);
        b_i : in signed(DSP_DATA_W - 1 downto 0);
        pcin_i : in signed(DSP_ACC_W - 1 downto 0);
        acc_o : out signed(DSP_ACC_W - 1 downto 0);
        pcout_o : out signed(DSP_ACC_W - 1 downto 0)
    );
end entity panda_dsp;

architecture trl of panda_dsp is
    -- The A port's width; the multiplier takes its low DSP_COEFF_W bits.
    constant A_PORT_W : positive := 30;

    signal p_slv : std_logic_vector(DSP_ACC_W - 1 downto 0);
    signal pcout_slv : std_logic_vector(DSP_ACC_W - 1 downto 0);
    signal a_ext : std_logic_vector(A_PORT_W - 1 downto 0);

    -- OPMODE is W(8:7) & Z(6:4) & Y(3:2) & X(1:0): X = Y = M multiplies, W
    -- is zero and Z chooses between loading (0) and accumulating (P). It is
    -- registered in the DSP, so it follows load_i by a cycle to meet M.
    signal opmode : std_logic_vector(8 downto 0);
    signal load_d1, en_d1, en_d2 : std_logic;

begin
    opmode <= "000000101" when load_d1 = '1' else "000100101";

    process(clk_i)
    begin
        if rising_edge(clk_i) then
            if rst_i = '1' then
                load_d1 <= '0';
                en_d1 <= '0';
                en_d2 <= '0';
            else
                load_d1 <= load_i;
                en_d1 <= en_i;
                en_d2 <= en_d1;
            end if;
        end if;
    end process;

    acc_o <= signed(p_slv);
    pcout_o <= signed(pcout_slv);
    a_ext <= std_logic_vector(resize(a_i, A_PORT_W));

    dsp_inst : DSP48E2
        generic map (
            -- Data path: A * B, no pre-adder, no SIMD or wide XOR
            AMULTSEL => "A",
            A_INPUT => "DIRECT",
            BMULTSEL => "B",
            B_INPUT => "DIRECT",
            PREADDINSEL => "A",
            USE_MULT => "MULTIPLY",
            USE_SIMD => "ONE48",
            USE_WIDEXOR => "FALSE",
            AUTORESET_PATDET => "NO_RESET",
            USE_PATTERN_DETECT => "NO_PATDET",
            -- Registers: one stage each, as the DSP48E1's
            ACASCREG => 1,
            ADREG => 1,
            ALUMODEREG => 1,
            AREG => 1,
            BCASCREG => 1,
            BREG => 1,
            CARRYINREG => 1,
            CARRYINSELREG => 1,
            CREG => 1,
            DREG => 1,
            INMODEREG => 1,
            MREG => 1,
            OPMODEREG => 1,
            PREG => 1
        )
        port map (
            -- Cascade outputs
            ACOUT => open,
            BCOUT => open,
            CARRYCASCOUT => open,
            MULTSIGNOUT => open,
            PCOUT => pcout_slv,
            -- Status
            OVERFLOW => open,
            PATTERNBDETECT => open,
            PATTERNDETECT => open,
            UNDERFLOW => open,
            -- Data outputs
            CARRYOUT => open,
            P => p_slv,
            XOROUT => open,
            -- Cascade inputs
            ACIN => (others => '0'),
            BCIN => (others => '0'),
            CARRYCASCIN => '0',
            MULTSIGNIN => '0',
            PCIN => std_logic_vector(pcin_i),
            -- Control: Z + W + X + Y, multiplying A2 by B2
            ALUMODE => "0000",
            CARRYINSEL => "000",
            CLK => clk_i,
            INMODE => "00000",
            OPMODE => opmode,
            -- Data inputs
            A => a_ext,
            B => std_logic_vector(b_i),
            C => (others => '0'),
            CARRYIN => '0',
            D => (others => '0'),
            -- Clock enables: P follows en_i
            CEA1 => '1',
            CEA2 => '1',
            CEAD => '1',
            CEALUMODE => '1',
            CEB1 => '1',
            CEB2 => '1',
            CEC => '1',
            CECARRYIN => '1',
            CECTRL => '1',
            CED => '1',
            CEINMODE => '1',
            CEM => '1',
            CEP => en_d2,
            -- Resets
            RSTA => rst_i,
            RSTALLCARRYIN => rst_i,
            RSTALUMODE => rst_i,
            RSTB => rst_i,
            RSTC => rst_i,
            RSTCTRL => rst_i,
            RSTD => rst_i,
            RSTINMODE => rst_i,
            RSTM => rst_i,
            RSTP => rst_i
        );

end architecture trl;
