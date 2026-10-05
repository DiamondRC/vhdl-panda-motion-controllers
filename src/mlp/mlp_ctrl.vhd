library ieee;
use ieee.std_logic_1164.all;
use work.mlp_config.all;
use work.mlp_data_types.all;

entity mlp_ctrl is
port (
  clk: in std_logic;
  ctrl_reset: in std_logic;
  ctrl_din: in t_data;
  ctrl_dout: out t_data;
  ctrl_cout: out t_data
);
end;

architecture rtl of mlp_ctrl is

signal config: std_logic := '0';
signal dout: t_data := nulll;
signal cout: t_data := nulll;

begin

ctrl_dout <= dout;
ctrl_cout <= cout;

process ( clk ) is
begin
if rising_edge( clk ) then

  if ctrl_reset = '1' then
    config <= '1';
  end if;

  if config = '1' then
    cout <= ctrl_din;
    if ctrl_din.valid = '0' then
      config <= '0';
    end if;
  end if;

  if config = '0' and ctrl_din.valid = '1' then
    dout <= ctrl_din;
  elsif ctrl_din.valid = '0' then
    dout <= nulll;
  end if;

end if;
end process;

end;