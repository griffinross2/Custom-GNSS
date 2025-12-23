`timescale 1ns/1ns

`include "common_types.vh"
import common_types_pkg::*;

/************************************/
/*        SPI Device Module         */
/* Provides communication interface */
/*     with the microcontroller     */
/************************************/

// SCK must be much less than CLK

module spi_device (
    // Global and SPI signals
    input logic clk, nrst,
    input logic sck,
    input logic cs,
    input logic din,
    output logic dout,

    // AC-PCA Search Signals
    output logic search_start,
    output sv_t search_sv,
    input logic search_busy,
    input word_t search_accumulator,
    input logic [9:0] search_code_index,
    input logic [4:0] search_start_index,
    input logic [5:0] search_dop_index,

    // L1 C/A Channel Signals
    output logic l1ca_start, l1ca_stop, l1ca_pause,
    output sv_t l1ca_sv,
    output logic [31:0] l1ca_code_rate, l1ca_lo_rate,
    input logic l1ca_epoch,
    input gps_chip_t l1ca_chip,
    input acc_t l1ca_ie, l1ca_qe,
    input acc_t l1ca_ip, l1ca_qp,
    input acc_t l1ca_il, l1ca_ql,
    input logic [31:0] l1ca_code_phase, l1ca_lo_phase
);

// Register Map
// -----------------------------------------------------
// 0x00 - Search Status and Control - SRCHSC
// 0x01 - Search Magnitude 0 - SRCHM0
// 0x02 - Search Magnitude 1 - SRCHM1
// 0x03 - Search Magnitude 2 - SRCHM2
// 0x04 - Search Magnitude 3 - SRCHM3
// 0x05 - Search Code 0 - SRCHCD0
// 0x06 - Search Code 1 - SRCHCD1
// 0x07 - Search Subcode - SRCHSCD
// 0x08 - Search Doppler - SRCHDP
// -----------------------------------------------------
// 0x10 - L1 C/A Channel 0 Status - CH0STAT
// 0x11 - L1 C/A Channel 0 Control - CH0CTRL
// 0x12 - L1 C/A Channel 0 SV - CH0SV
// 0x13 - L1 C/A Channel 0 Delay 0 - CH0DLY0
// 0x14 - L1 C/A Channel 0 Delay 1 - CH0DLY1
// 0x15 - L1 C/A Channel 0 Chip 0 - CH0CHP0
// 0x16 - L1 C/A Channel 0 Chip 1 - CH0CHP1
// 0x17 - L1 C/A Channel 0 In-Phase Early 0 - CH0IE0
// 0x18 - L1 C/A Channel 0 In-Phase Early 1 - CH0IE1
// 0x19 - L1 C/A Channel 0 Quadrature Early 0 - CH0QE0
// 0x1A - L1 C/A Channel 0 Quadrature Early 1 - CH0QE1
// 0x1B - L1 C/A Channel 0 In-Phase Prompt 0 - CH0IP0
// 0x1C - L1 C/A Channel 0 In-Phase Prompt 1 - CH0IP1
// 0x1D - L1 C/A Channel 0 Quadrature Prompt 0 - CH0QP0
// 0x1E - L1 C/A Channel 0 Quadrature Prompt 1 - CH0QP1
// 0x1F - L1 C/A Channel 0 In-Phase Late 0 - CH0IL0
// 0x20 - L1 C/A Channel 0 In-Phase Late 1 - CH0IL1
// 0x21 - L1 C/A Channel 0 Quadrature Late 0 - CH0QL0
// 0x22 - L1 C/A Channel 0 Quadrature Late 1 - CH0QL1
// 0x23 - L1 C/A Channel 0 Code Phase 0 - CH0CDPH0
// 0x24 - L1 C/A Channel 0 Code Phase 1 - CH0CDPH1
// 0x25 - L1 C/A Channel 0 Code Phase 2 - CH0CDPH2
// 0x26 - L1 C/A Channel 0 Code Phase 3 - CH0CDPH3
// 0x27 - L1 C/A Channel 0 LO Phase 0 - CH0LOPH0
// 0x28 - L1 C/A Channel 0 LO Phase 1 - CH0LOPH1
// 0x29 - L1 C/A Channel 0 LO Phase 2 - CH0LOPH2
// 0x2A - L1 C/A Channel 0 LO Phase 3 - CH0LOPH3
// 0x2B - L1 C/A Channel 0 Code Rate 0 - CH0CDRT0
// 0x2C - L1 C/A Channel 0 Code Rate 1 - CH0CDRT1
// 0x2D - L1 C/A Channel 0 Code Rate 2 - CH0CDRT2
// 0x2E - L1 C/A Channel 0 Code Rate 3 - CH0CDRT3
// 0x2F - L1 C/A Channel 0 LO Rate 0 - CH0LORT0
// 0x30 - L1 C/A Channel 0 LO Rate 1 - CH0LORT1
// 0x31 - L1 C/A Channel 0 LO Rate 2 - CH0LORT2
// 0x32 - L1 C/A Channel 0 LO Rate 3 - CH0LORT3

// sck domain stuff
logic [2:0] next_bit_ctr, bit_ctr;
logic next_data_phase, data_phase;
logic next_rw, rw;
logic [6:0] next_selected_addr, selected_addr;
logic next_dout;
logic [7:0] next_in_buf, in_buf;

// clk domain stuff
logic next_search_busy_reg, search_busy_reg;
logic [31:0] next_search_mag_reg, search_mag_reg;
logic [9:0] next_search_code_index_reg, search_code_index_reg;
logic [4:0] next_search_subcode_index_reg, search_subcode_index_reg;
logic [5:0] next_search_dop_index_reg, search_dop_index_reg;
logic next_search_start_reg, search_start_reg;
logic [5:0] next_search_sv_reg, search_sv_reg;
logic [7:0] srchsc;
logic [7:0] srchm0;
logic [7:0] srchm1;
logic [7:0] srchm2;
logic [7:0] srchm3;
logic [7:0] srchcd0;
logic [7:0] srchcd1;
logic [7:0] srchscd;
logic [7:0] srchdp;

logic next_l1ca0_active_reg, l1ca0_active_reg;
logic next_l1ca0_epoch_reg, l1ca0_epoch_reg;
sv_t next_l1ca0_sv_reg, l1ca0_sv_reg;
logic [15:0] next_l1ca0_delay_reg, l1ca0_delay_reg;
logic next_l1ca0_delay_valid, l1ca0_delay_valid;
gps_chip_t next_l1ca0_chip_reg, l1ca0_chip_reg;
logic [15:0] next_l1ca0_ie_reg, l1ca0_ie_reg;
logic [15:0] next_l1ca0_qe_reg, l1ca0_qe_reg;
logic [15:0] next_l1ca0_ip_reg, l1ca0_ip_reg;
logic [15:0] next_l1ca0_qp_reg, l1ca0_qp_reg;
logic [15:0] next_l1ca0_il_reg, l1ca0_il_reg;
logic [15:0] next_l1ca0_ql_reg, l1ca0_ql_reg;
logic [31:0] next_l1ca0_code_phase_reg, l1ca0_code_phase_reg;
logic [31:0] next_l1ca0_lo_phase_reg, l1ca0_lo_phase_reg;
logic [31:0] next_l1ca0_code_rate_reg, l1ca0_code_rate_reg;
logic [31:0] next_l1ca0_lo_rate_reg, l1ca0_lo_rate_reg;
logic next_l1ca0_code_rate_commit, l1ca0_code_rate_commit;
logic next_l1ca0_lo_rate_commit, l1ca0_lo_rate_commit;
logic [7:0] ch0stat;
logic [7:0] ch0ctrl;
logic [7:0] ch0sv;
logic [7:0] ch0dly0;
logic [7:0] ch0dly1;
logic [7:0] ch0chp0;
logic [7:0] ch0chp1;
logic [7:0] ch0ie0;
logic [7:0] ch0ie1;
logic [7:0] ch0qe0;
logic [7:0] ch0qe1;
logic [7:0] ch0ip0;
logic [7:0] ch0ip1;
logic [7:0] ch0qp0;
logic [7:0] ch0qp1;
logic [7:0] ch0il0;
logic [7:0] ch0il1;
logic [7:0] ch0ql0;
logic [7:0] ch0ql1;
logic [7:0] ch0cdph0;
logic [7:0] ch0cdph1;
logic [7:0] ch0cdph2;
logic [7:0] ch0cdph3;
logic [7:0] ch0loph0;
logic [7:0] ch0loph1;
logic [7:0] ch0loph2;
logic [7:0] ch0loph3;
logic [7:0] ch0cdrt0;
logic [7:0] ch0cdrt1;
logic [7:0] ch0cdrt2;
logic [7:0] ch0cdrt3;
logic [7:0] ch0lort0;
logic [7:0] ch0lort1;
logic [7:0] ch0lort2;
logic [7:0] ch0lort3;


logic [1:0] cs_sync;

assign search_start = search_start_reg;
assign search_sv = search_sv_reg;

assign l1ca_start = l1ca0_active_reg;
assign l1ca_stop = ~l1ca0_active_reg;
assign l1ca_pause = (l1ca0_delay_reg != '0) && l1ca0_delay_valid;
assign l1ca_sv = l1ca0_sv_reg;

// clk domain logic
always_ff @(posedge clk) begin
    if (~nrst) begin
        cs_sync <= '0;
        search_busy_reg <= '0;
        search_mag_reg <= '0;
        search_code_index_reg <= '0;
        search_subcode_index_reg <= '0;
        search_dop_index_reg <= '0;
        search_start_reg <= '0;
        search_sv_reg <= '0;

        l1ca_code_rate <= 32'd228841226;
        l1ca_lo_rate <= 32'd899258778; 
        l1ca0_active_reg <= '0;
        l1ca0_epoch_reg <= '0;
        l1ca0_sv_reg <= '0;
        l1ca0_delay_reg <= '0;
        l1ca0_chip_reg <= '0;
        l1ca0_ie_reg <= '0;
        l1ca0_qe_reg <= '0;
        l1ca0_ip_reg <= '0;
        l1ca0_qp_reg <= '0;
        l1ca0_il_reg <= '0;
        l1ca0_ql_reg <= '0;
        l1ca0_code_phase_reg <= '0;
        l1ca0_lo_phase_reg <= '0;
        l1ca0_code_rate_reg <= 32'd228841226;
        l1ca0_lo_rate_reg <= 32'd899258778;
        l1ca0_code_rate_commit <= '0;
        l1ca0_lo_rate_commit <= '0;
    end else begin
        cs_sync <= {cs, cs_sync[1]};
        search_busy_reg <= next_search_busy_reg;
        search_mag_reg <= next_search_mag_reg;
        search_code_index_reg <= next_search_code_index_reg;
        search_subcode_index_reg <= next_search_subcode_index_reg;
        search_dop_index_reg <= next_search_dop_index_reg;
        search_start_reg <= next_search_start_reg;
        search_sv_reg <= next_search_sv_reg;

        l1ca_code_rate <= l1ca0_code_rate_commit ? l1ca0_code_rate_reg : l1ca_code_rate;
        l1ca_lo_rate <= l1ca0_lo_rate_commit ? l1ca0_lo_rate_reg : l1ca_lo_rate;
        l1ca0_active_reg <= next_l1ca0_active_reg;
        l1ca0_epoch_reg <= next_l1ca0_epoch_reg;
        l1ca0_sv_reg <= next_l1ca0_sv_reg;
        l1ca0_delay_reg <= next_l1ca0_delay_reg;
        l1ca0_chip_reg <= next_l1ca0_chip_reg;
        l1ca0_ie_reg <= next_l1ca0_ie_reg;
        l1ca0_qe_reg <= next_l1ca0_qe_reg;
        l1ca0_ip_reg <= next_l1ca0_ip_reg;
        l1ca0_qp_reg <= next_l1ca0_qp_reg;
        l1ca0_il_reg <= next_l1ca0_il_reg;
        l1ca0_ql_reg <= next_l1ca0_ql_reg;
        l1ca0_code_phase_reg <= next_l1ca0_code_phase_reg;
        l1ca0_lo_phase_reg <= next_l1ca0_lo_phase_reg;
        l1ca0_code_rate_reg <= next_l1ca0_code_rate_reg;
        l1ca0_lo_rate_reg <= next_l1ca0_lo_rate_reg;
        l1ca0_code_rate_commit <= next_l1ca0_code_rate_commit;
        l1ca0_lo_rate_commit <= next_l1ca0_lo_rate_commit;
    end
end

always_comb begin
    next_search_busy_reg = search_busy_reg;
    next_search_mag_reg = search_mag_reg;
    next_search_code_index_reg = search_code_index_reg;
    next_search_subcode_index_reg = search_subcode_index_reg;
    next_search_dop_index_reg = search_dop_index_reg;

    next_l1ca0_chip_reg = l1ca0_chip_reg;
    next_l1ca0_ie_reg = l1ca0_ie_reg;
    next_l1ca0_qe_reg = l1ca0_qe_reg;
    next_l1ca0_ip_reg = l1ca0_ip_reg;
    next_l1ca0_qp_reg = l1ca0_qp_reg;
    next_l1ca0_il_reg = l1ca0_il_reg;
    next_l1ca0_ql_reg = l1ca0_ql_reg;
    next_l1ca0_code_phase_reg = l1ca0_code_phase_reg;
    next_l1ca0_lo_phase_reg = l1ca0_lo_phase_reg;

    // If chip select is low, refresh the output buffers
    // With the most current data
    if (cs_sync[0]) begin
        next_search_busy_reg = search_busy;
        next_search_mag_reg = search_accumulator;
        next_search_code_index_reg = search_code_index;
        next_search_subcode_index_reg = search_start_index;
        next_search_dop_index_reg = search_dop_index;

        next_l1ca0_chip_reg = l1ca_chip;
        next_l1ca0_ie_reg = l1ca_ie;
        next_l1ca0_qe_reg = l1ca_qe;
        next_l1ca0_ip_reg = l1ca_ip;
        next_l1ca0_qp_reg = l1ca_qp;
        next_l1ca0_il_reg = l1ca_il;
        next_l1ca0_ql_reg = l1ca_ql;
        next_l1ca0_code_phase_reg = l1ca_code_phase;
        next_l1ca0_lo_phase_reg = l1ca_lo_phase;
    end
end

// sck domain logic
always_ff @(posedge sck or posedge cs) begin
    if (cs) begin
        // CS is high, reset stuff
        bit_ctr <= 3'd7;
        data_phase <= '0;
        rw <= '0;
        selected_addr <= '0;
        in_buf <= '0;
        l1ca0_delay_valid <= '1;
    end else begin
        // SCK rising edge
        bit_ctr <= next_bit_ctr;
        data_phase <= next_data_phase;
        rw <= next_rw;
        selected_addr <= next_selected_addr;
        in_buf <= next_in_buf;
        l1ca0_delay_valid <= next_l1ca0_delay_valid;
    end
end

always_ff @(negedge sck) begin
    dout <= next_dout;
end

always_comb begin
    next_bit_ctr = bit_ctr - 3'd1;
    next_data_phase = data_phase;
    next_rw = rw;
    next_selected_addr = selected_addr;
    next_dout = '0;
    next_in_buf = in_buf;

    next_search_start_reg = search_start_reg;
    next_search_sv_reg = search_sv_reg;

    next_l1ca0_active_reg = l1ca0_active_reg;
    next_l1ca0_epoch_reg = l1ca0_epoch_reg;
    next_l1ca0_sv_reg = l1ca0_sv_reg;
    next_l1ca0_delay_reg = (l1ca0_delay_reg != 16'd0 && l1ca0_delay_valid) ? l1ca0_delay_reg - 16'd1 : l1ca0_delay_reg;
    next_l1ca0_delay_valid = '0;
    next_l1ca0_code_rate_reg = l1ca0_code_rate_reg;
    next_l1ca0_lo_rate_reg = l1ca0_lo_rate_reg;
    next_l1ca0_code_rate_commit = '0;
    next_l1ca0_lo_rate_commit = '0;

    srchsc = {search_sv_reg, search_start_reg, search_busy_reg};
    srchm0 = search_mag_reg[7:0];
    srchm1 = search_mag_reg[15:8];
    srchm2 = search_mag_reg[23:16];
    srchm3 = search_mag_reg[31:24];
    srchcd0 = search_code_index_reg[7:0];
    srchcd1 = {6'd0, search_code_index_reg[9:8]};
    srchscd = {3'd0, search_subcode_index_reg[4:0]};
    srchdp = {2'd0, search_dop_index_reg[5:0]};

    ch0stat = {6'd0, l1ca0_epoch_reg, l1ca0_active_reg};
    ch0ctrl = {8'd0};
    ch0sv = {2'd0, l1ca0_sv_reg};
    ch0dly0 = l1ca0_delay_reg[7:0];
    ch0dly1 = l1ca0_delay_reg[15:8];
    ch0chp0 = l1ca0_chip_reg[7:0];
    ch0chp1 = {6'd0, l1ca0_chip_reg[9:8]};
    ch0ie0 = l1ca0_ie_reg[7:0];
    ch0ie1 = l1ca0_ie_reg[15:8];
    ch0qe0 = l1ca0_qe_reg[7:0];
    ch0qe1 = l1ca0_qe_reg[15:8];
    ch0ip0 = l1ca0_ip_reg[7:0];
    ch0ip1 = l1ca0_ip_reg[15:8];
    ch0qp0 = l1ca0_qp_reg[7:0];
    ch0qp1 = l1ca0_qp_reg[15:8];
    ch0il0 = l1ca0_il_reg[7:0];
    ch0il1 = l1ca0_il_reg[15:8];
    ch0ql0 = l1ca0_ql_reg[7:0];
    ch0ql1 = l1ca0_ql_reg[15:8];
    ch0cdph0 = l1ca0_code_phase_reg[7:0];
    ch0cdph1 = l1ca0_code_phase_reg[15:8];
    ch0cdph2 = l1ca0_code_phase_reg[23:16];
    ch0cdph3 = l1ca0_code_phase_reg[31:24];
    ch0loph0 = l1ca0_lo_phase_reg[7:0];
    ch0loph1 = l1ca0_lo_phase_reg[15:8];
    ch0loph2 = l1ca0_lo_phase_reg[23:16];
    ch0loph3 = l1ca0_lo_phase_reg[31:24];
    ch0cdrt0 = l1ca0_code_rate_reg[7:0];
    ch0cdrt1 = l1ca0_code_rate_reg[15:8];
    ch0cdrt2 = l1ca0_code_rate_reg[23:16];
    ch0cdrt3 = l1ca0_code_rate_reg[31:24];
    ch0lort0 = l1ca0_lo_rate_reg[7:0];
    ch0lort1 = l1ca0_lo_rate_reg[15:8];
    ch0lort2 = l1ca0_lo_rate_reg[23:16];
    ch0lort3 = l1ca0_lo_rate_reg[31:24];

    // Search start signal shutoff
    if (search_busy) begin
        next_search_start_reg = '0;
    end

    if (~data_phase) begin
        // Address phase inputs - RW bit, then addr
        if (bit_ctr == 3'd7) begin
            next_rw = din;
        end else begin
            next_selected_addr = {selected_addr[5:0], din};
        end

        if (bit_ctr == 3'd0) begin
            next_data_phase = 1'b1;
        end
    end else begin
        // Auto-increment
        if (bit_ctr == 3'd0) begin
            next_selected_addr = selected_addr + 8'd1;
        end
    
        if (rw) begin
            // Output data
            case (selected_addr)
                8'h00: begin
                    next_dout = srchsc[bit_ctr];
                end
                8'h01: begin
                    next_dout = srchm0[bit_ctr];
                end
                8'h02: begin
                    next_dout = srchm1[bit_ctr];
                end
                8'h03: begin
                    next_dout = srchm2[bit_ctr];
                end
                8'h04: begin
                    next_dout = srchm3[bit_ctr];
                end
                8'h05: begin
                    next_dout = srchcd0[bit_ctr];
                end
                8'h06: begin
                    next_dout = srchcd1[bit_ctr];
                end
                8'h07: begin
                    next_dout = srchscd[bit_ctr];
                end
                8'h08: begin
                    next_dout = srchdp[bit_ctr];
                end

                8'h10: begin
                    next_dout = ch0stat[bit_ctr];
                end
                8'h11: begin
                    next_dout = ch0ctrl[bit_ctr];
                end
                8'h12: begin
                    next_dout = ch0sv[bit_ctr];
                end
                8'h13: begin
                    next_dout = ch0dly0[bit_ctr];
                end
                8'h14: begin
                    next_dout = ch0dly1[bit_ctr];
                end
                8'h15: begin
                    next_dout = ch0chp0[bit_ctr];
                end
                8'h16: begin
                    next_dout = ch0chp1[bit_ctr];
                end
                8'h17: begin
                    next_dout = ch0ie0[bit_ctr];
                end
                8'h18: begin
                    next_dout = ch0ie1[bit_ctr];
                end
                8'h19: begin
                    next_dout = ch0qe0[bit_ctr];
                end
                8'h1A: begin
                    next_dout = ch0qe1[bit_ctr];
                end
                8'h1B: begin
                    next_dout = ch0ip0[bit_ctr];
                end
                8'h1C: begin
                    next_dout = ch0ip1[bit_ctr];
                end
                8'h1D: begin
                    next_dout = ch0qp0[bit_ctr];
                end
                8'h1E: begin
                    next_dout = ch0qp1[bit_ctr];
                end
                8'h1F: begin
                    next_dout = ch0il0[bit_ctr];
                end
                8'h20: begin
                    next_dout = ch0il1[bit_ctr];
                end
                8'h21: begin
                    next_dout = ch0ql0[bit_ctr];
                end
                8'h22: begin
                    next_dout = ch0ql1[bit_ctr];
                end
                8'h23: begin
                    next_dout = ch0cdph0[bit_ctr];
                end
                8'h24: begin
                    next_dout = ch0cdph1[bit_ctr];
                end
                8'h25: begin
                    next_dout = ch0cdph2[bit_ctr];
                end
                8'h26: begin
                    next_dout = ch0cdph3[bit_ctr];
                end
                8'h27: begin
                    next_dout = ch0loph0[bit_ctr];
                end
                8'h28: begin
                    next_dout = ch0loph1[bit_ctr];
                end
                8'h29: begin
                    next_dout = ch0loph2[bit_ctr];
                end
                8'h2A: begin
                    next_dout = ch0loph3[bit_ctr];
                end
                8'h2B: begin
                    next_dout = ch0cdrt0[bit_ctr];
                end
                8'h2C: begin
                    next_dout = ch0cdrt1[bit_ctr];
                end
                8'h2D: begin
                    next_dout = ch0cdrt2[bit_ctr];
                end
                8'h2E: begin
                    next_dout = ch0cdrt3[bit_ctr];
                end
                8'h2F: begin
                    next_dout = ch0lort0[bit_ctr];
                end
                8'h30: begin
                    next_dout = ch0lort1[bit_ctr];
                end
                8'h31: begin
                    next_dout = ch0lort2[bit_ctr];
                end
                8'h32: begin
                    next_dout = ch0lort3[bit_ctr];
                end
                default: begin
                    next_dout = '0;
                end
            endcase
        end else begin
            // Input data
            next_in_buf[bit_ctr] = din;

            if (bit_ctr == '0) begin
                // Send input to destination
                case (selected_addr)
                    8'h00: begin
                        if (next_in_buf[7:2] != 6'd0) begin
                            next_search_sv_reg = next_in_buf[7:2];
                        end
                        next_search_start_reg = next_in_buf[1] ? 1'b1 : next_search_start_reg;
                    end

                    8'h10: begin
                        if (next_in_buf[1]) begin
                            next_l1ca0_epoch_reg = 1'b0;
                        end
                    end
                    8'h11: begin
                        if (next_in_buf[0]) begin
                            next_l1ca0_active_reg = 1'b1;
                        end
                        if (next_in_buf[1]) begin
                            next_l1ca0_active_reg = 1'b0;
                        end
                    end
                    8'h12: begin
                        next_l1ca0_sv_reg = next_in_buf[5:0];
                    end
                    8'h13: begin
                        next_l1ca0_delay_reg[7:0] = next_in_buf;
                    end
                    8'h14: begin
                        next_l1ca0_delay_reg[15:8] = next_in_buf;
                    end
                    8'h2B: begin
                        next_l1ca0_code_rate_reg[7:0] = next_in_buf;
                    end
                    8'h2C: begin
                        next_l1ca0_code_rate_reg[15:8] = next_in_buf;
                    end
                    8'h2D: begin
                        next_l1ca0_code_rate_reg[23:16] = next_in_buf;
                    end
                    8'h2E: begin
                        next_l1ca0_code_rate_reg[31:24] = next_in_buf;
                        next_l1ca0_code_rate_commit = '1;
                    end
                    8'h2F: begin
                        next_l1ca0_lo_rate_reg[7:0] = next_in_buf;
                    end
                    8'h30: begin
                        next_l1ca0_lo_rate_reg[15:8] = next_in_buf;
                    end
                    8'h31: begin
                        next_l1ca0_lo_rate_reg[23:16] = next_in_buf;
                    end
                    8'h32: begin
                        next_l1ca0_lo_rate_reg[31:24] = next_in_buf;
                        next_l1ca0_lo_rate_commit = '1;
                    end
                endcase
            end
        end
    end

    // L1 C/A epoch signal
    if (l1ca_epoch) begin
        next_l1ca0_epoch_reg = 1'b1;
    end
end

endmodule