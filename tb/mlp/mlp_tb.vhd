library ieee;
use ieee.std_logic_1164.all;
use work.mlp_tools.all;
use work.mlp_config.all;
use work.mlp_data_types.all;

entity mlp_tb is
end;

architecture rtl of mlp_tb is

constant packet: natural := 625;

signal clk: std_logic := '0';
signal mlp_reset: std_logic := '0';
signal mlp_din: t_data := nulll;
signal mlp_dout: t_data := nulll;
component mlp_top
port (
  clk: in std_logic;
  mlp_reset: in std_logic;
  mlp_din: in t_data;
  mlp_dout: out t_data
);
end component;

function init_numConst return natural is
  variable num: natural := 0;
begin
  for k in 0 to numLayers - 1 loop
    num := num + numNodes( k + 1 ) * ( numNodes( k ) + 1 );
  end loop;
  return num;
end function;
constant numConst: natural := init_numConst;
signal counterCtrl: natural := 0;
signal counterData: integer := -numConst;

begin

clk <= not clk after 4ns;

process ( clk ) is
begin
if rising_edge( clk ) then

  counterCtrl <= counterCtrl + 1;
  counterData <= counterData + 1;

  mlp_reset <= '0';
  mlp_din <= nulll;
  if counterCtrl = 0 then
    mlp_reset <= '1';
  elsif counterCtrl <= numConst then
    mlp_din.valid <= '1';
    mlp_din.value <= stdu( counterCtrl, width );
  elsif counterCtrl = numConst + 1 then
    counterCtrl <= numConst + 1;
  end if;

  if counterData > 0 then
    if counterData <= numNodes( 0 ) then
      mlp_din.valid <= '1';
      mlp_din.value <= stdu( counterData, width );
    elsif counterData = packet then
      counterData <= 0;
    end if;
  end if;

end if;
end process;

c: mlp_top port map ( clk, mlp_reset, mlp_din, mlp_dout );

end;
