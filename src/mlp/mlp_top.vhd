library ieee;
use ieee.std_logic_1164.all;
use work.mlp_config.all;
use work.mlp_data_types.all;

entity mlp_top is
port (
  clk: in std_logic;
  mlp_reset: in std_logic;
  mlp_din: in t_data;
  mlp_dout: out t_data
);
end;

architecture rtl of mlp_top is

signal ctrl_reset: std_logic := '0';
signal ctrl_din: t_data := nulll;
signal ctrl_dout: t_data := nulll;
signal ctrl_cout: t_data := nulll;
component mlp_ctrl
port (
  clk: in std_logic;
  ctrl_reset: in std_logic;
  ctrl_din: in t_data;
  ctrl_dout: out t_data;
  ctrl_cout: out t_data
);
end component;

signal proto_din: t_data := nulll;
signal proto_cin: t_data := nulll;
signal proto_cout: t_data := nulll;
signal proto_dout: t_data := nulll;
component mlp_proto
port (
  clk: in std_logic;
  proto_din: in t_data;
  proto_cin: in t_data;
  proto_cout: out t_data;
  proto_dout: out t_data
);
end component;

signal data: t_datas( 1 to numLayers ) := ( others => nulll );
signal ctrl: t_datas( 1 to numLayers ) := ( others => nulll );
component mlp_layer
generic (
  index: natural
);
port (
  clk: in std_logic;
  layer_din: in t_data;
  layer_cin: in t_data;
  layer_cout: out t_data;
  layer_dout: out t_data
);
end component;

begin

ctrl_reset <= mlp_reset;
ctrl_din <= mlp_din;

proto_din <= ctrl_dout;
proto_cin <= ctrl_cout;

data( 1 ) <= proto_dout;
ctrl( 1 ) <= proto_cout;

mlp_dout <= data( numLayers );

cCtrl: mlp_ctrl port map ( clk, ctrl_reset, ctrl_din, ctrl_dout, ctrl_cout );

cProto: mlp_proto port map ( clk, proto_din, proto_cin, proto_cout, proto_dout );

g: for k in 1 to numLayers - 1 generate

signal layer_din: t_data := nulll;
signal layer_cin: t_data := nulll;
signal layer_cout: t_data := nulll;
signal layer_dout: t_data := nulll;

begin

layer_din <= data( k );
layer_cin <= ctrl( k );

data( k + 1 ) <= layer_dout;
ctrl( k + 1 ) <= layer_cout;

c: mlp_layer generic map ( k ) port map ( clk, layer_din, layer_cin, layer_cout, layer_dout );

end generate;

end;
