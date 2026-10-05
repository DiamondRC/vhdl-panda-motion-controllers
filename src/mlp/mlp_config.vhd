library ieee;
use ieee.std_logic_1164.all;
use work.mlp_tools.all;


package mlp_config is

type t_activation is ( ReLU, Sigmoid, Tanh, BoundedReLU );
type t_activations is array ( natural range <> ) of t_activation;

constant width    : natural := 16;
constant widthAddr: natural :=  9;
constant baseShift: natural := 12;

constant numLayers: natural := 3;
constant numNodes: naturals( 0 to numLayers ) := ( 12, 128, 128, 6 );
constant activations: t_activations( 0 to numLayers - 1 ) := ( ReLU, ReLU, Tanh );

end;
