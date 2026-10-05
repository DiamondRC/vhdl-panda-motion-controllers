library ieee;
use ieee.std_logic_1164.all;
use work.mlp_config.all;
use work.mlp_data_types.all;

entity mlp_act is
generic (
  func: t_activation
);
port (
  clk: in std_logic;
  act_din: in t_data;
  act_dout: out t_data
);
end;

architecture rtl of mlp_act is

component mlp_act_relu
port (
  clk: in std_logic;
  relu_din: in t_data;
  relu_dout: out t_data
);
end component;

component mlp_act_sig
port (
  clk: in std_logic;
  sig_din: in t_data;
  sig_dout: out t_data
);
end component;

component mlp_act_tanh
port (
  clk: in std_logic;
  tanh_din: in t_data;
  tanh_dout: out t_data
);
end component;

component mlp_act_bound
port (
  clk: in std_logic;
  bound_din: in t_data;
  bound_dout: out t_data
);
end component;

begin

gReLU: if func = ReLU generate
c: mlp_act_relu port map ( clk, act_din, act_dout );
end generate;

gSigmoid: if func = Sigmoid generate
c: mlp_act_sig port map ( clk, act_din, act_dout );
end generate;

gTanh: if func = Tanh generate
c: mlp_act_tanh port map ( clk, act_din, act_dout );
end generate;

gBoundedReLU: if func = BoundedReLU generate
c: mlp_act_bound port map ( clk, act_din, act_dout );
end generate;

end;


library ieee;
use ieee.std_logic_1164.all;
use work.mlp_config.all;
use work.mlp_data_types.all;

entity mlp_act_relu is
port (
  clk: in std_logic;
  relu_din: in t_data;
  relu_dout: out t_data
);
end;

architecture rtl of mlp_act_relu is

signal dout: t_data := nulll;

begin

relu_dout <= dout;

process ( clk ) is
begin
if rising_edge( clk ) then

  dout.valid <= relu_din.valid;
  if relu_din.valid = '1' and relu_din.value( width - 1 ) = '0' then
    dout.value <= relu_din.value;
  elsif dout.valid = '1' or relu_din.value( width - 1 ) = '1' then
    dout.value <= ( others => '0' );
  end if;

end if;
end process;

end;


library ieee;
use ieee.std_logic_1164.all;
use work.mlp_tools.all;
use work.mlp_config.all;
use work.mlp_act_pkg.all;
use work.mlp_data_types.all;

entity mlp_act_sig is
port (
  clk: in std_logic;
  sig_din: in t_data;
  sig_dout: out t_data
);
end;

architecture rtl of mlp_act_sig is

attribute ram_style: string;

-- step 0

signal addr: std_logic_vector( widthAddr - 1 downto 0 ) := ( others => '0' );

-- step 1

signal dout: t_data := nulll;
signal ram: t_ram := init_sig;
attribute ram_style of ram: signal is "block";


begin

-- step 0
addr <= sig_din.value( width - 1 downto width - widthAddr );

-- step 1
sig_dout <= dout;

process ( clk ) is
begin
if rising_edge( clk ) then

  dout.valid <= sig_din.valid;
  if sig_din.valid = '1' then
    dout.value <= ram( uint( addr ) );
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
use work.mlp_act_pkg.all;
use work.mlp_data_types.all;

entity mlp_act_tanh is
port (
  clk: in std_logic;
  tanh_din: in t_data;
  tanh_dout: out t_data
);
end;

architecture rtl of mlp_act_tanh is

attribute ram_style: string;

-- step 0

signal addr: std_logic_vector( widthAddr - 1 downto 0 ) := ( others => '0' );

-- step 1

signal dout: t_data := nulll;
signal ram: t_ram := init_tanh;
attribute ram_style of ram: signal is "block";


begin

-- step 0
addr <= tanh_din.value( width - 1 downto width - widthAddr );

-- step 1
tanh_dout <= dout;

process ( clk ) is
begin
if rising_edge( clk ) then

  dout.valid <= tanh_din.valid;
  if tanh_din.valid = '1' then
    dout.value <= ram( uint( addr ) );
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

entity mlp_act_bound is
port (
  clk: in std_logic;
  bound_din: in t_data;
  bound_dout: out t_data
);
end;

architecture rtl of mlp_act_bound is

signal dout: t_data := nulll;

begin

bound_dout <= dout;

process ( clk ) is
begin
if rising_edge( clk ) then

  dout.valid <= bound_din.valid;
  if bound_din.valid = '1' and bound_din.value( width - 1 ) = '0' then
    dout.value <= bound_din.value;
    if uint( bound_din.value( width - 1 downto baseShift ) ) > 0 then
      dout.value <= ( baseShift => '1', others => '0' );
    end if;
  elsif dout.valid = '1' or bound_din.value( width - 1 ) = '1' then
    dout.value <= ( others => '0' );
  end if;

end if;
end process;

end;
