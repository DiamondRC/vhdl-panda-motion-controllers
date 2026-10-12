library ieee;
use ieee.std_logic_1164.all;
use ieee.math_real.all;
use ieee.numeric_std.all;


package mlp_tools is

type naturals is array ( natural range <> ) of natural;

function ilog2( i: integer ) return integer;

function max( lhs, rhs: integer ) return integer;

function uint( std: std_logic_vector ) return natural;
function sint( std: std_logic_vector ) return natural;
function sreal( std: std_logic_vector ) return real;

function stdu( val, width: natural ) return std_logic_vector;
function stds( val, base: real; width: natural ) return std_logic_vector;

function resize( std: std_logic_vector; n: natural ) return std_logic_vector;

function "+"( lhs: std_logic_vector; rhs: integer ) return std_logic_vector;

function "*"( lhs, rhs: std_logic_vector ) return std_logic_vector;
function "+"( lhs, rhs: std_logic_vector ) return std_logic_vector;

end;


package body mlp_tools is

function ilog2( i: integer ) return integer is begin return integer( ceil( log2( real( i ) ) ) ); end function;

function max( lhs, rhs: integer ) return integer is begin if lhs > rhs then return lhs; end if; return rhs; end function;

function uint( std: std_logic_vector ) return natural is begin return to_integer( unsigned( std ) ); end function;
function sint( std: std_logic_vector ) return natural is begin return to_integer( signed( std ) ); end function;
function sreal( std: std_logic_vector ) return real is begin return real( to_integer( signed( std ) ) ); end function;

function stdu( val, width: natural ) return std_logic_vector is begin return std_logic_vector( to_unsigned( val, width ) ); end function;
function stds( val, base: real; width: natural ) return std_logic_vector is begin return std_logic_vector( to_signed( integer( floor( val / base ) ), width ) ); end function;

function resize( std: std_logic_vector; n: natural ) return std_logic_vector is begin return std_logic_vector( resize( signed( std ), n ) ); end function;

function "+"( lhs: std_logic_vector; rhs: integer ) return std_logic_vector is variable std: std_logic_vector( lhs'range ) := std_logic_vector( unsigned( lhs ) + rhs ); begin return std; end function;

function "*"( lhs, rhs: std_logic_vector ) return std_logic_vector is begin return std_logic_vector( signed( lhs ) * signed ( rhs ) ); end function;
function "+"( lhs, rhs: std_logic_vector ) return std_logic_vector is begin return std_logic_vector( signed( lhs ) + signed ( rhs ) ); end function;

end;
