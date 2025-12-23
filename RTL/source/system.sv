/*******************************/
/*   Top-level System module   */
/*******************************/
`timescale 1ns/1ns
module system (
    input logic clk, nrst,
    input logic signal_i,
    output logic uart_tx,
    input logic spi_sck, spi_cs, spi_din,
    output logic spi_dout
);

// logic uart_start;
// logic [7:0] uart_data;
// logic uart_busy;
// logic uart_done;

// uart_tx dbg_uart_tx_inst (
//     .clk(clk),
//     .nrst(nrst),
//     .bit_period(16'd167),
//     .data(uart_data),
//     .start(uart_start),
//     .serial_out(uart_tx),
//     .tx_busy(uart_busy),
//     .tx_done(uart_done)
// );
assign uart_tx = 1'b1;

logic search_start;
sv_t search_sv;
word_t search_acc;
logic [9:0] search_code_index;
logic [4:0] search_start_index;
logic [5:0] search_dop_index;
logic [5:0] search_channel_out;
sv_t search_sv_out;
logic search_start_out;
logic search_stop_out;
logic search_busy;

logic l1ca_start, l1ca_stop, l1ca_pause;
sv_t l1ca_sv;
logic [31:0] l1ca_code_rate, l1ca_lo_rate;
logic l1ca_epoch;
gps_chip_t l1ca_chip;
acc_t l1ca_ie, l1ca_qe;
acc_t l1ca_ip, l1ca_qp;
acc_t l1ca_il, l1ca_ql;
logic [31:0] l1ca_code_phase, l1ca_lo_phase;

ac_pca_search search_inst (
    .clk(clk),
    .nrst(nrst),
    .signal_in(signal_i),
    .start(search_start),
    .sv(search_sv),
    .channel_in(6'd0),
    .acc_out(search_acc),
    .code_index(search_code_index),
    .start_index(search_start_index),
    .dop_index(search_dop_index),
    .channel_out(search_channel_out),
    .sv_out(search_sv_out),
    .start_out(search_start_out),
    .stop_out(search_stop_out),
    .busy(search_busy)
);

spi_device spi_inst (
    .clk(clk),
    .nrst(nrst),
    .sck(spi_sck),
    .cs(spi_cs),
    .din(spi_din),
    .dout(spi_dout),
    .search_start(search_start),
    .search_sv(search_sv),
    .search_busy(search_busy),
    .search_accumulator(search_acc),
    .search_code_index(search_code_index),
    .search_start_index(search_start_index),
    .search_dop_index(search_dop_index),

    .l1ca_start(l1ca_start),
    .l1ca_stop(l1ca_stop),
    .l1ca_pause(l1ca_pause),
    .l1ca_sv(l1ca_sv),
    .l1ca_code_rate(l1ca_code_rate),
    .l1ca_lo_rate(l1ca_lo_rate),
    .l1ca_epoch(l1ca_epoch),
    .l1ca_chip(l1ca_chip),
    .l1ca_ie(l1ca_ie),
    .l1ca_qe(l1ca_qe),
    .l1ca_ip(l1ca_ip),
    .l1ca_qp(l1ca_qp),
    .l1ca_il(l1ca_il),
    .l1ca_ql(l1ca_ql),
    .l1ca_code_phase(l1ca_code_phase),
    .l1ca_lo_phase(l1ca_lo_phase)
);

l1ca_channel l1ca_ch0 (
    .clk(clk),
    .nrst(nrst),
    .start(search_start_out),
    .stop(search_stop_out),
    .pause(l1ca_pause),
    .sv(search_sv_out),
    .code_rate(l1ca_code_rate),
    .lo_rate(l1ca_lo_rate),
    .epoch(l1ca_epoch),
    .chip(l1ca_chip),
    .ie(l1ca_ie),
    .qe(l1ca_qe),
    .ip(l1ca_ip),
    .qp(l1ca_qp),
    .il(l1ca_il),
    .ql(l1ca_ql),
    .code_phase(l1ca_code_phase),
    .lo_phase(l1ca_lo_phase)
);

endmodule