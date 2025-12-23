`timescale 1ns/1ns

module system_fpga (
    input CLK, ck_rst,
    output LED [0:3],
    output UART_TXD,
    input uart_txd_in,
    input jb_0, jb_1, jb_2, jb_3, jb_6,
    output jb_4, jb_5, jb_7,
    input ck_io_10, ck_io_11, ck_io_13,
    output ck_io_12
);

  // Clock and reset
  (* keep = "true", dont_touch = "true", mark_debug = "true" *) reg clk;

//   assign clk = CLK;
  initial begin
    clk = 1'b0;
  end

  always_ff @(posedge CLK) begin
    clk <= ~clk;
  end

  logic [1:0] inp_i;
  logic [1:0] inp_q;

  assign {jb_5, jb_4, jb_7} = 3'b100;

  assign inp_i = {jb_3, jb_2};
  assign inp_q = {jb_1, jb_0};

  logic nrst;
  assign nrst = ck_rst;

  // UART
  logic rxd;
  logic txd;

  assign UART_TXD = txd;
  assign rxd = uart_txd_in;
  assign LED[0] = ~txd;
  assign LED[1] = ~rxd;
  assign LED[2] = clk & nrst;

  // System
  system system_inst (
    .clk(jb_6),
    .nrst(nrst),
    .signal_i(inp_i[1]),
    .uart_tx(txd),
    .spi_sck(ck_io_13),
    .spi_cs(ck_io_10),
    .spi_din(ck_io_11),
    .spi_dout(ck_io_12)
  );

endmodule