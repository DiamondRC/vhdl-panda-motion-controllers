library ieee;
use ieee.std_logic_1164.all;
use work.mlp_tools.all;
use work.mlp_config.all;
use work.mlp_data_types.all;

entity mlp_vmac is
port (
  clk: in std_logic;
  vmac_din: in t_data;
  vmac_vlut: in t_datas( 0 to numNodes( 0 ) );
  vmac_dout: out t_data
);
end;

architecture rtl of mlp_vmac is

constant numNodes: natural := numNodes( 0 );
constant widthA: natural := width;
constant widthB: natural := width;
constant widthC: natural := width + baseShift;
constant widthP: natural := max( widthA + widthB, widthC );
constant widthT: natural := widthP - baseShift;
constant widthR: natural := widthT + 1;
constant widthO: natural := widthR - width + 1;
type t_A is array ( 0 to numNodes - 1 ) of std_logic_vector( widthA - 1 downto 0 );
type t_B is array ( 0 to numNodes - 1 ) of std_logic_vector( widthB - 1 downto 0 );
type t_P is array ( 0 to numNodes - 1 ) of std_logic_vector( widthP - 1 downto 0 );
signal A: t_A := ( others => ( others => '0' ) );
signal B: t_B := ( others => ( others => '0' ) );
signal P: t_P := ( others => ( others => '0' ) );

signal valid: std_logic_vector( 0 to numNodes - 1 ) := ( others => '0' );
signal data: t_datas( 1 to numNodes - 1 ) := ( others => nulll );

signal bias, dout: t_data := nulll;
signal valids: std_logic_vector( 2 to numNodes + 2 ) := ( others => '0' );
signal C: std_logic_vector( widthC - 1 downto 0 ) := ( others => '0' );
signal pout: std_logic_vector( widthP - 1 downto 0 ) := ( others => '0' );
signal truncated: std_logic_vector( widthT - 1 downto 0 ) := ( others => '0' );
signal rounded: std_logic_vector( widthR - 1 downto 0 ) := ( others => '0' );
signal bounded: std_logic_vector( width - 1 downto 0 ) := ( others => '0' );
signal over: std_logic_vector( widthO - 1 downto 0 ) := ( others => '0' );

begin

vmac_dout <= dout;
pout <= P( numNodes - 1 );
truncated <= pout( widthP - 1 downto baseShift );
rounded <= resize( truncated, widthR ) + 1 when pout( baseShift - 1 ) = '1' else resize( truncated, widthR );
bounded <= rounded( width - 1 downto 0 ) when uint( over ) = 0 or sint( over ) = -1 else ( width - 1 => '1', others => '0' ) when pout( widthP - 1 ) = '1' else ( width - 1 => '0', others => '1' );
over <= rounded( widthR - 1 downto width - 1 );

process ( clk ) is
begin
if rising_edge( clk ) then

  -- step 1

  bias <= vmac_vlut( 0 );

  -- step 2

  C( widthC - 1 downto baseShift ) <= bias.value;
  valids <= bias.valid & valids( valids'low to valids'high - 1 );

  valid( 0 ) <= vmac_din.valid;
  if valid( 0 ) = '1' then
    data( 0 + 1 ) <= vmac_din;
  elsif vmac_din.valid = '1' then
    A( 0 ) <= vmac_din.value;
  end if;
  for k in 1 to numNodes - 2 loop
    valid( k ) <= data( k ).valid;
    if valid( k ) = '1' then
      data( k + 1 ) <= data( k );
    elsif data( k ).valid = '1' then
      A( k ) <= data( k ).value;
    end if;
  end loop;
  valid( numNodes - 1 ) <= data( numNodes - 1 ).valid;
  if valid( numNodes - 1 ) = '0' and data( numNodes - 1 ).valid = '1' then
    A( numNodes - 1 ) <= data( numNodes - 1 ).value;
  end if;

  for k in 0 to numNodes - 1 loop
    if vmac_vlut( k + 1 ).valid = '1' then
      B( k ) <= vmac_vlut( k + 1 ).value;
    elsif valids( k + 2 ) = '1' then
      A( k ) <= ( others => '0' );
      B( k ) <= ( others => '0' );
    end if;
  end loop;

  -- step 3

  if valids( 0 + 2 ) = '1' then
    P( 0 ) <= A( 0 ) * B( 0 ) + C;
  elsif valids( 0 + 3 ) = '1' then
    P( 0 ) <= ( others => '0' );
  end if;
  for k in 1 to numNodes - 1 loop
    if valids( k + 2 ) = '1' then
      P( k ) <= A( k ) * B( k ) + P( k - 1 );
    elsif valids( k + 3 ) = '1' then
      P( k ) <= ( others => '0' );
    end if;
  end loop;

  -- step numNodes + 3

  dout.valid <= valids( numNodes + 2 );
  if valids( numNodes + 2 ) = '1' then
    dout.value <= bounded;
  elsif dout.valid = '1' then
    dout.value <= ( others => '0' );
  end if;

end if;
end process;

end;
