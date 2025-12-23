`timescale 1ns/1ns

`include "common_types.vh"
import common_types_pkg::*;

module system_tb;
  parameter CLOCK_PERIOD = 20ns;
  parameter GNSS_CLOCK_PERIOD = 52.08333333ns;

  // Clock and reset
  logic clk;
  logic gnssclk;
  logic nrst;

  initial begin
    clk = 0;
    forever #(CLOCK_PERIOD/2) clk = ~clk;
  end

  initial begin
    gnssclk = 0;
    forever #(GNSS_CLOCK_PERIOD/2) gnssclk = ~gnssclk;
  end

  initial begin
    nrst = 0;
    #200;
    nrst = 1;
  end

  // UART
  logic rxd;
  logic txd;

  logic signal_in;

  always_ff @(posedge gnssclk) begin
    if (~nrst) begin
        signal_in <= 0;
    end else begin
        signal_in <= $urandom_range(0, 1);
    end
  end

  // System
  system system_inst (
    .clk(gnssclk),
    .nrst(nrst),
    .signal_i(signal_in),
    .uart_tx(txd)
  );

  // Run
  integer num_cycles = 0;
  initial begin
    @(posedge nrst);
    @(posedge gnssclk);
    @(posedge gnssclk);

    wait(system_inst.state == system_inst.SYSTEM_DONE);

    $finish;
  end

endmodule