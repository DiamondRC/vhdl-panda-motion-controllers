library ieee;
use ieee.std_logic_1164.all;
use work.mlp_config.all;


package mlp_data_types is

type t_data is
record
  valid: std_logic;
  value: std_logic_vector( width - 1 downto 0 );
end record;
type t_datas is array ( natural range <> ) of t_data;
function nulll return t_data;

type t_pair is
record
  valid: std_logic;
  lhs  : std_logic_vector( width - 1 downto 0 );
  rhs  : std_logic_vector( width - 1 downto 0 );
end record;
type t_pairs is array ( natural range <> ) of t_pair;
function nulll return t_pair;

end;


package body mlp_data_types is

function nulll return t_data is begin return ( '0', ( others => '0' )                    ); end function;
function nulll return t_pair is begin return ( '0', ( others => '0' ), ( others => '0' ) ); end function;

end;
