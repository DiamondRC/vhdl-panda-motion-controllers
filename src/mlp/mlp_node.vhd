library ieee;
use ieee.std_logic_1164.all;
use work.mlp_config.all;
use work.mlp_data_types.all;

entity mlp_node is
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
end;

architecture rtl of mlp_node is

signal in_din: t_data := nulll;
signal in_dout: t_data := nulll;
component mlp_node_in
port (
  clk: in std_logic;
  in_din: in t_data;
  in_dout: out t_data
);
end component;

signal lut_vin: std_logic := '0';
signal lut_din: t_data := nulll;
signal lut_cin: t_data := nulll;
signal lut_cout: t_data := nulll;
signal lut_dout: t_pair := nulll;
component mlp_node_lut
generic (
  layer: natural
);
port (
  clk: in std_logic;
  lut_vin: in std_logic;
  lut_din: in t_data;
  lut_cin: in t_data;
  lut_cout: out t_data;
  lut_dout: out t_pair
);
end component;

signal mac_din: t_pair := nulll;
signal mac_dout: t_data := nulll;
component mlp_node_mac
port (
  clk: in std_logic;
  mac_din: in t_pair;
  mac_dout: out t_data
);
end component;

signal out_din: t_data := nulll;
signal out_mac: t_data := nulll;
signal out_dout: t_data := nulll;
component mlp_node_out
port (
  clk: in std_logic;
  out_din: in t_data;
  out_mac: in t_data;
  out_dout: out t_data
);
end component;

begin

in_din <= node_din;

lut_vin <= node_din.valid;
lut_din <= in_dout;
lut_cin <= node_cin;

mac_din <= lut_dout;

out_din <= node_fin;
out_mac <= mac_dout;

node_fout <= out_dout;
node_cout <= lut_cout;
node_dout <= in_dout;

cIn: mlp_node_in port map ( clk, in_din, in_dout );

cLUT: mlp_node_lut generic map ( layer ) port map ( clk, lut_vin, lut_din, lut_cin, lut_cout, lut_dout );

cMAC: mlp_node_mac port map ( clk, mac_din, mac_dout );

cOut: mlp_node_out port map ( clk, out_din, out_mac, out_dout );

end;


library ieee;
use ieee.std_logic_1164.all;
use work.mlp_config.all;
use work.mlp_data_types.all;

entity mlp_node_in is
port (
  clk: in std_logic;
  in_din: in t_data;
  in_dout: out t_data
);
end;

architecture rtl of mlp_node_in is

signal dout: t_data := nulll;

begin

in_dout <= dout;

process ( clk ) is
begin
if rising_edge( clk ) then

  dout.valid <= in_din.valid;
  if in_din.valid = '1' then
    dout.value <= in_din.value;
  elsif dout.valid = '1' then
    dout.value <= ( others => '0' );
  end if;

end if;
end process;

end;


library ieee;
use ieee.std_logic_1164.all;
use work.mlp_tools.all;
use work.mlp_config.all;
use work.mlp_data_types.all;

entity mlp_node_lut is
generic (
  layer: natural
);
port (
  clk: in std_logic;
  lut_vin: in std_logic;
  lut_din: in t_data;
  lut_cin: in t_data;
  lut_cout: out t_data;
  lut_dout: out t_pair
);
end;

architecture rtl of mlp_node_lut is

constant limit: natural := numNodes( layer ) + 1;

attribute ram_style: string;
constant widthRam: natural := width;
constant widthAddr: natural := ilog2( limit );
type t_ram is array ( 0 to 2 ** widthAddr - 1 ) of std_logic_vector( widthRam - 1 downto 0 );

signal cout: t_data := nulll;
signal dout: t_pair := nulll;
signal wen, ren, nwen: std_logic := '0';
signal waddr, raddr: std_logic_vector( widthAddr - 1 downto 0 ) := ( others => '0' );
signal ram: t_ram := ( others => ( others => '0' ) );
attribute ram_style of ram: signal is "block";

begin

lut_cout <= cout;
lut_dout <= dout;

wen <= '1' when lut_cin.valid = '1' and nwen = '0' else '0';
ren <= lut_din.valid or lut_vin;

process ( clk ) is
begin
if rising_edge( clk ) then

  -- CTRL

  if wen = '1' then
    ram( uint( waddr ) ) <= lut_cin.value;
    waddr <= waddr + 1;
    if uint( waddr ) = limit - 1 then
      nwen <= '1';
      waddr <= ( others => '0' );
    end if;
  end if;

  if nwen = '1' then
    cout.valid <= lut_cin.valid;
    cout.value <= lut_cin.value;
    if lut_cin.valid = '0' then
      nwen <= '0';
    end if;
  end if;

  -- DATA

  dout.valid <= '0';
  if ren = '1' then
    raddr <= raddr + 1;
    dout.valid <= '1';
    dout.lhs <= lut_din.value;
    dout.rhs <= ram( uint( raddr ) );
  elsif dout.valid = '1' then
    dout.valid <= '0';
    dout.lhs <= ( others => '0' );
    dout.rhs <= ( others => '0' );
    raddr <= ( others => '0' );
  end if;

  if lut_vin = '1' and lut_din.valid = '0' then
    dout.lhs <= ( baseShift => '1', others => '0' );
  end if;

end if;
end process;

end;


library ieee;
use ieee.std_logic_1164.all;
use work.mlp_tools.all;
use work.mlp_config.all;
use work.mlp_data_types.all;

entity mlp_node_mac is
port (
  clk: in std_logic;
  mac_din: in t_pair;
  mac_dout: out t_data
);
end;

architecture rtl of mlp_node_mac is

constant widthA: natural := width;
constant widthB: natural := width;
constant widthP: natural := widthA + widthB;
constant widthT: natural := widthP - baseShift;
constant widthR: natural := widthT + 1;
constant widthO: natural := widthR - width + 1;

signal valid: std_logic_vector( 1 to 3 ) := ( others => '0' );

-- step 1

signal A: std_logic_vector( widthA - 1 downto 0 ) := ( others => '0' );
signal B: std_logic_vector( widthB - 1 downto 0 ) := ( others => '0' );

-- step 2

signal P: std_logic_vector( widthP - 1 downto 0 ) := ( others => '0' );
signal truncated: std_logic_vector( widthT - 1 downto 0 ) := ( others => '0' );
signal rounded: std_logic_vector( widthR - 1 downto 0 ) := ( others => '0' );
signal bounded: std_logic_vector( width - 1 downto 0 ) := ( others => '0' );
signal over: std_logic_vector( widthO - 1 downto 0 ) := ( others => '0' );

-- step 3

signal dout: t_data := nulll;

begin

-- step 2
truncated <= P( widthP - 1 downto baseShift );
rounded <= resize( truncated, widthR ) + 1 when P( baseShift - 1 ) = '1' else resize( truncated, widthR );
bounded <= rounded( width - 1 downto 0 ) when uint( over ) = 0 or sint( over ) = -1 else ( width - 1 => '1', others => '0' ) when P( widthP - 1 ) = '1' else ( width - 1 => '0', others => '1' );
over <= rounded( widthR - 1 downto width - 1 );

-- step 3
mac_dout <= dout;

process ( clk ) is
begin
if rising_edge( clk ) then

  valid <= mac_din.valid & valid( valid'low to valid'high - 1 );

  -- step 1

  if mac_din.valid = '1' then
    A <= mac_din.lhs;
    B <= mac_din.rhs;
  elsif valid( 1 ) = '1' then
    A <= ( others => '0' );
    B <= ( others => '0' );
  end if;

  -- step 2

  if valid( 1 ) = '1' then
    P <= P + A * B;
  elsif valid( 2 ) = '1' then
    p <= ( others => '0' );
  end if;

  -- step 3

  dout.valid <= valid( 2 );
  if valid( 2 ) = '1' then
    dout.value <= bounded;
  elsif dout.valid = '1' then
    dout.value <= ( others => '0' );
  end if;

end if;
end process;

end;


library ieee;
use ieee.std_logic_1164.all;
use work.mlp_config.all;
use work.mlp_data_types.all;

entity mlp_node_out is
port (
  clk: in std_logic;
  out_din: in t_data;
  out_mac: in t_data;
  out_dout: out t_data
);
end;

architecture rtl of mlp_node_out is

signal dout, mac: t_data := nulll;

begin

out_dout <= dout;

process ( clk ) is
begin
if rising_edge( clk ) then

  if out_mac.valid = '1' then
    mac <= out_mac;
  end if;

  if out_din.valid = '1' then
    dout <= out_din;
  elsif mac.valid = '1' and out_mac.valid = '0' then
    dout <= mac;
    mac <= nulll;
  elsif dout.valid = '1' then
    dout <= nulll;
  end if;

end if;
end process;

end;
