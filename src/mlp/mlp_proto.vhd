library ieee;
use ieee.std_logic_1164.all;
use work.mlp_config.all;
use work.mlp_data_types.all;

entity mlp_proto is
port (
  clk: in std_logic;
  proto_din: in t_data;
  proto_cin: in t_data;
  proto_cout: out t_data;
  proto_dout: out t_data
);
end;

architecture rtl of mlp_proto is

signal vctrl_din: std_logic := '0';
signal vctrl_dout: std_logic := '0';
component mlp_input_vctrl
port (
  clk: in std_logic;
  vctrl_din: in std_logic;
  vctrl_dout: out std_logic
);
end component;

signal vlut_din: t_data := nulll;
signal vlut_ctrl: std_logic := '0';
signal vlut_vmac: t_datas( 0 to numNodes( 0 ) ) := ( others => nulll );
signal vlut_dout: t_data := nulll;
component mlp_vlut
port (
  clk: in std_logic;
  vlut_din: in t_data;
  vlut_ctrl: in std_logic;
  vlut_vmac: out t_datas( 0 to numNodes( 0 ) );
  vlut_dout: out t_data
);
end component;

signal vmac_din: t_data := nulll;
signal vmac_vlut: t_datas( 0 to numNodes( 0 ) ) := ( others => nulll );
signal vmac_dout: t_data := nulll;
component mlp_vmac
port (
  clk: in std_logic;
  vmac_din: in t_data;
  vmac_vlut: in t_datas( 0 to numNodes( 0 ) );
  vmac_dout: out t_data
);
end component;

signal act_din: t_data := nulll;
signal act_dout: t_data := nulll;
component mlp_act
generic (
  func: t_activation
);
port (
  clk: in std_logic;
  act_din: in t_data;
  act_dout: out t_data
);
end component;

begin

vctrl_din <= proto_din.valid;

vlut_din <= proto_cin;
vlut_ctrl <= vctrl_dout;

vmac_din <= proto_din;
vmac_vlut <= vlut_vmac;

act_din <= vmac_dout;

proto_dout <= act_dout;
proto_cout <= vlut_dout;

cVctrl: mlp_input_vctrl port map ( clk, vctrl_din, vctrl_dout );

cVlut: mlp_vlut port map ( clk, vlut_din, vlut_ctrl, vlut_vmac, vlut_dout );

cVmac: mlp_vmac port map ( clk, vmac_din, vmac_vlut, vmac_dout );

cAct: mlp_act generic map ( activations( 0 ) ) port map ( clk, act_din, act_dout );

end;


library ieee;
use ieee.std_logic_1164.all;
use work.mlp_config.all;
use work.mlp_data_types.all;

entity mlp_input_vctrl is
port (
  clk: in std_logic;
  vctrl_din: in std_logic;
  vctrl_dout: out std_logic
);
end;

architecture rtl of mlp_input_vctrl is

constant latency: natural := numNodes( 0 ) - 4;

signal valid: std_logic := '0';
signal sr: std_logic_vector( 1 to latency ) := ( others => '0' );

begin

vctrl_dout <= sr( sr'high );

process ( clk ) is
begin
if rising_edge( clk ) then

  sr <= '0' & sr( sr'low to sr'high - 1 );

  valid <= vctrl_din;
  if valid = '0' and vctrl_din = '1' then
    sr( sr'low ) <= '1';
  end if;

end if;
end process;

end;
