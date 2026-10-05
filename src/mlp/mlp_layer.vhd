library ieee;
use ieee.std_logic_1164.all;
use work.mlp_config.all;
use work.mlp_data_types.all;

entity mlp_layer is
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
end;

architecture rtl of mlp_layer is

signal nodes_din: t_data := nulll;
signal nodes_cin: t_data := nulll;
signal nodes_cout: t_data := nulll;
signal nodes_dout: t_data := nulll;
component mlp_layer_nodes
generic (
  layer: natural
);
port (
  clk: in std_logic;
  nodes_din: in t_data;
  nodes_cin: in t_data;
  nodes_cout: out t_data;
  nodes_dout: out t_data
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

nodes_din <= layer_din;
nodes_cin <= layer_cin;

act_din <= nodes_dout;

layer_cout <= nodes_cout;
layer_dout <= act_dout;

cNodes: mlp_layer_nodes generic map ( index ) port map ( clk, nodes_din, nodes_cin, nodes_cout, nodes_dout );

cAct: mlp_act generic map ( activations( index ) ) port map ( clk, act_din, act_dout );

end;


library ieee;
use ieee.std_logic_1164.all;
use work.mlp_config.all;
use work.mlp_data_types.all;

entity mlp_layer_nodes is
generic (
  layer: natural
);
port (
  clk: in std_logic;
  nodes_din: in t_data;
  nodes_cin: in t_data;
  nodes_cout: out t_data;
  nodes_dout: out t_data
);
end;

architecture rtl of mlp_layer_nodes is

constant numNodes: natural := numNodes( layer + 1 );

signal ctrl: t_datas( 0 to numNodes ) := ( others => nulll );
signal input: t_datas( 0 to numNodes ) := ( others => nulll );
signal output: t_datas( 0 to numNodes ) := ( others => nulll );
component mlp_node
generic (
  layer: natural
);
port (
  clk: in std_logic;
  node_din: in t_data;
  node_cin: in t_data;
  node_fin: in t_data;
  node_fout: out t_data;
  node_cout: out t_data;
  node_dout: out t_data
);
end component;

begin

input( 0 ) <= nodes_din;
ctrl( 0 ) <= nodes_cin;

nodes_cout <= ctrl( numNodes );
nodes_dout <= output( numNodes );

g: for k in 0 to numNodes - 1 generate

signal node_din: t_data := nulll;
signal node_cin: t_data := nulll;
signal node_fin: t_data := nulll;
signal node_fout: t_data := nulll;
signal node_cout: t_data := nulll;
signal node_dout: t_data := nulll;

begin

node_din <= input( k );
node_cin <= ctrl( k );
node_fin <= output( k );

output( k + 1 ) <= node_fout;
ctrl( k + 1 ) <= node_cout;
input( k + 1 ) <= node_dout;

c: mlp_node generic map ( layer ) port map ( clk, node_din, node_cin, node_fin, node_fout, node_cout, node_dout );

end generate;

end;
