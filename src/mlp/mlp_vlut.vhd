library ieee;
use ieee.std_logic_1164.all;
use work.mlp_config.all;
use work.mlp_data_types.all;

entity mlp_vlut is
port (
  clk: in std_logic;
  vlut_din: in t_data;
  vlut_ctrl: in std_logic;
  vlut_vmac: out t_datas( 0 to numNodes( 0 ) );
  vlut_dout: out t_data
);
end;

architecture rtl of mlp_vlut is

constant numNodes: natural := numNodes( 0 ) + 1;

signal ctrl: std_logic_vector( 0 to numNodes ) := ( others => '0' );
signal data: t_datas( 0 to numNodes ) := ( others => nulll );
component mlp_vlut_node
port (
  clk: in std_logic;
  node_din: in t_data;
  node_cin: in std_logic;
  node_mac: out t_data;
  node_cout: out std_logic;
  node_dout: out t_data
);
end component;

begin

data( 0 ) <= vlut_din;
ctrl( 0 ) <= vlut_ctrl;

vlut_dout <= data( numNodes );

g: for k in 0 to numNodes - 1 generate

signal node_din: t_data := nulll;
signal node_cin: std_logic := '0';
signal node_mac: t_data := nulll;
signal node_cout: std_logic := '0';
signal node_dout: t_data := nulll;

begin

node_din <= data( k );
node_cin <= ctrl( k );

vlut_vmac( k ) <= node_mac;

ctrl( k + 1 ) <= node_cout;
data( k + 1 ) <= node_dout;

c: mlp_vlut_node port map ( clk, node_din, node_cin, node_mac, node_cout, node_dout );

end generate;

end;


library ieee;
use ieee.std_logic_1164.all;
use work.mlp_tools.all;
use work.mlp_config.all;
use work.mlp_data_types.all;

entity mlp_vlut_node is
port (
  clk: in std_logic;
  node_din: in t_data;
  node_cin: in std_logic;
  node_mac: out t_data;
  node_cout: out std_logic;
  node_dout: out t_data
);
end;

architecture rtl of mlp_vlut_node is

constant limit: natural := numNodes( 1 );

attribute ram_style: string;
constant widthRam: natural := width;
constant widthAddr: natural := ilog2( limit );
type t_ram is array ( 0 to 2 ** widthAddr - 1 ) of std_logic_vector( widthRam - 1 downto 0 );

signal mac: t_data := nulll;
signal dout: t_data := nulll;
signal ren, nwen, cout: std_logic := '0';
signal waddr, raddr: std_logic_vector( widthAddr - 1 downto 0 ) := ( others => '0' );
signal ram: t_ram := ( others => ( others => '0' ) );
attribute ram_style of ram: signal is "block";

begin

node_mac <= mac;
node_cout <= cout;
node_dout <= dout;

process ( clk ) is
begin
if rising_edge( clk ) then

  -- config

  if node_din.valid = '1' and nwen = '0' then
    nwen <= '0';
    ram( uint( waddr ) ) <= node_din.value;
    waddr <= waddr + 1;
    if uint( waddr ) = limit - 1 then
      nwen <= '1';
      waddr <= ( others => '0' );
    end if;
  end if;
  
  if nwen = '1' then
    dout <= node_din;
    if node_din.valid = '0' then
      nwen <= '0';
    end if;
  end if;

  -- ctrl

  cout <= node_cin;
  if node_cin = '1' then
    ren <= '1';
    raddr <= ( others => '0' );
  end if;

  -- data

  if ren = '1' then
    mac.valid <= '1';
    mac.value <= ram( uint( raddr ) );
    raddr <= raddr + 1;
    if uint( raddr ) = limit - 1 then
      ren <= '0';
    end if;
  elsif mac.valid = '1' then
    mac.valid <= '0';
    mac.value <= ( others => '0' );
  end if;

end if;
end process;

end;
