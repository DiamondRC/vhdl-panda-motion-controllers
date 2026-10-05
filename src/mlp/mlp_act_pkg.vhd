library ieee;
use ieee.std_logic_1164.all;
use ieee.math_real.all;
use work.mlp_tools.all;
use work.mlp_config.all;


package mlp_act_pkg is

type t_ram is array ( 0 to 2 ** widthAddr - 1 ) of std_logic_vector( width - 1 downto 0 );

function init_sig  return t_ram;
function init_tanh return t_ram;

constant base     : real := 2.0 ** ( -baseShift );
constant baseRough: real := 2.0 ** ( width - widthAddr - baseShift );
constant max      : real := base * 2.0 ** ( width - 1 );

end;


package body mlp_act_pkg is

function init_sig return t_ram is
  variable ram: t_ram := ( others => ( others => '0' ) );
  variable std: std_logic_vector( widthAddr - 1 downto 0 );
  variable x, y: real;
begin
  for k in 0 to 2 ** widthAddr - 1 loop
    std := stdu( k, widthAddr );
    x := ( sreal( std ) + 0.5 ) * baseRough;
    y := 1.0 / ( 1.0 + exp( -x ) );
    if abs( y ) < max then
      ram( k ) := stds( y, base, width );
    end if;
  end loop;
  return ram;
end function;

function init_tanh return t_ram is
  variable ram: t_ram := ( others => ( others => '0' ) );
  variable std: std_logic_vector( widthAddr - 1 downto 0 );
  variable x, y: real;
begin
  for k in 0 to 2 ** widthAddr - 1 loop
    std := stdu( k, widthAddr );
    x := ( sreal( std ) + 0.5 ) * baseRough;
    y := tanh( x );
    if abs( y ) < max then
      ram( k ) := stds( y, base, width );
    end if;
  end loop;
  return ram;
end function;

end;
