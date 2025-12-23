`timescale 1ns/1ns

`include "common_types.vh"
import common_types_pkg::*;

module spi_device_tb;

    logic clk, nrst;
    logic sck, cs, din, dout;
    logic search_start;
    sv_t search_sv;
    logic search_busy;
    word_t search_accumulator;
    logic [9:0] search_code_index;
    logic [4:0] search_start_index;
    logic [5:0] search_dop_index;

    logic l1ca_start, l1ca_stop, l1ca_pause;
    sv_t l1ca_sv;
    logic [31:0] l1ca_code_rate, l1ca_lo_rate;
    logic l1ca_epoch;
    gps_chip_t l1ca_chip;
    acc_t l1ca_ie, l1ca_qe;
    acc_t l1ca_ip, l1ca_qp;
    acc_t l1ca_il, l1ca_ql;
    logic [31:0] l1ca_code_phase, l1ca_lo_phase;

    parameter SCK_CLOCK_PERIOD = 1000ns;

    spi_device spi_inst (
        .clk(clk),
        .nrst(nrst),
        .sck(sck),
        .cs(cs),
        .din(din),
        .dout(dout),
        .search_start(search_start),
        .search_sv(search_sv),
        .search_busy(search_busy),
        .search_accumulator(search_accumulator),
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

    task set_search_regs;
		input busy;
        input [31:0] accumulator;
        input [9:0] code_index;
        input [4:0] start_index;
        input [5:0] dop_index;
		begin
			search_busy = busy;
            search_accumulator = accumulator;
            search_code_index = code_index;
            search_start_index = start_index;
            search_dop_index = dop_index;
		end
	endtask

    task set_l1ca_regs;
        input [15:0] ie;
        input [15:0] qe;
        input [15:0] ip;
        input [15:0] qp;
        input [15:0] il;
        input [15:0] ql;
        input [9:0] chip;
        input [31:0] code_phase;
        input [31:0] lo_phase;
		begin
			l1ca_ie = ie;
            l1ca_qe = qe;
            l1ca_ip = ip;
            l1ca_qp = qp;
            l1ca_il = il;
            l1ca_ql = ql;
            l1ca_chip = chip;
            l1ca_code_phase = code_phase;
            l1ca_lo_phase = lo_phase;
		end
	endtask

    task automatic spi_exchange;
        input logic check_output;
        ref byte task_din[];
        ref byte task_exp_dout[];
        logic [7:0] dout_buf = 8'd0;
        begin
            cs = 1'b0;
            #(SCK_CLOCK_PERIOD);

            foreach (task_din[i]) begin
                for (int j = 7; j >= 0; j--) begin
                    // At negedge
                    sck = 0;
                    din = task_din[i][j];
                    #(SCK_CLOCK_PERIOD/2);
                    // At posedge
                    sck = 1;
                    dout_buf[j] = dout;
                    #(SCK_CLOCK_PERIOD/2);
                end
                if (check_output && dout_buf != task_exp_dout[i]) begin
                    $display("Mismatch in output byte %d, got %02x expected %02x", i, dout_buf, task_exp_dout[i]);
                end
            end
            
            // At negedge
            sck = 0;
            #(SCK_CLOCK_PERIOD/2);
            cs = 1'b1;
            #(SCK_CLOCK_PERIOD*2);
        end
    endtask

    initial begin
        clk = 0;
        forever #10 clk = ~clk;
    end

    byte test_din[];
    byte test_dout[];

    initial begin
        nrst = 0;
        cs = 1;
        sck = 0;
        din = 0;
        l1ca_epoch = 0;
        #40 nrst = 1;
        #100;

        set_search_regs(0, 32'h1F329FE6, 10'h35A, 5'h16, 6'h29);
        set_l1ca_regs(16'h1208, 16'hF20A, 16'h12DE, 16'h98ED, 16'hAE67, 16'h1234, 10'h35D, 32'h19D310F2, 32'h21909ED3);

        // Read all search
        test_din = new[10];
        test_dout = new[10];
        test_din = '{8'h80, 8'h00, 8'h00, 8'h00, 8'h00, 8'h00, 8'h00, 8'h00, 8'h00, 8'h00};
        test_dout = '{8'h00, 8'h00, 8'hE6, 8'h9F, 8'h32, 8'h1F, 8'h5A, 8'h03, 8'h16, 8'h29};
        spi_exchange(1, test_din, test_dout);
        
        // Write all search
        test_din[0] = 8'h00;
        test_din[1] = 8'h72;
        spi_exchange(0, test_din, test_dout);

        #10;

        // Set busy search
        set_search_regs(1, 32'h1F329FE6, 10'h35A, 5'h16, 6'h29);
        
        // Read again search
        test_din[0] = 8'h80;
        test_din[1] = 8'h70;
        test_dout[1] = 8'h71;
        spi_exchange(1, test_din, test_dout);

        // Read all channel
        test_din = new[36];
        test_dout = new[36];
        test_din = '{8'h90, 8'h00, 8'h00, 8'h00, 
                     8'h00, 8'h00, 8'h00, 8'h00,
                     8'h00, 8'h00, 8'h00, 8'h00,
                     8'h00, 8'h00, 8'h00, 8'h00,
                     8'h00, 8'h00, 8'h00, 8'h00,
                     8'h00, 8'h00, 8'h00, 8'h00,
                     8'h00, 8'h00, 8'h00, 8'h00,
                     8'h0A, 8'hD7, 8'hA3, 8'h0D,
                     8'h9A, 8'h99, 8'h99, 8'h35};
        test_dout = '{8'h00, 8'h00, 8'h00, 8'h00, 
                      8'h00, 8'h00, 8'h5D, 8'h03,
                      8'h08, 8'h12, 8'h0A, 8'hF2,
                      8'hDE, 8'h12, 8'hED, 8'h98,
                      8'h67, 8'hAE, 8'h34, 8'h12,
                      8'hF2, 8'h10, 8'hD3, 8'h19,
                      8'hD3, 8'h9E, 8'h90, 8'h21,
                      8'h0A, 8'hD7, 8'hA3, 8'h0D,
                      8'h9A, 8'h99, 8'h99, 8'h35};
        spi_exchange(1, test_din, test_dout);

        // Write and read SV
        test_din[0] = 8'h10;
        test_din[3] = 8'd15;
        test_dout[3] = 8'd15;
        spi_exchange(0, test_din, test_dout);
        test_din[0] = 8'h90;
        spi_exchange(1, test_din, test_dout);

        // Write and read start/status
        test_din = new[6];
        test_dout = new[6];
        test_din = {8'h10, 8'h00, 8'h01, 8'h00, 8'h00, 8'h00};
        test_dout = {8'h00, 8'h01, 8'h00, 8'h00, 8'h00, 8'h00};
        spi_exchange(0, test_din, test_dout);
        test_din[0] = 8'h90;
        spi_exchange(1, test_din, test_dout);

        // Set epoch
        @(negedge clk);
        l1ca_epoch = 1'b1;
        @(negedge clk);
        l1ca_epoch = 1'b0;

        test_din[0] = 8'h90;
        test_din[1] = 8'h02;
        test_dout[1] = 8'h03;
        spi_exchange(1, test_din, test_dout);
        test_din[0] = 8'h10;
        spi_exchange(0, test_din, test_dout);
        test_din[0] = 8'h90;
        spi_exchange(1, test_din, test_dout);

        // Write delay
        test_din[0] = 8'h10;
        test_din[4] = 8'h45;
        test_din[5] = 8'h01;
        spi_exchange(0, test_din, test_dout);
        
        // Write code rate
        test_din = new[5];
        test_dout = new[5];
        test_din = {8'h2B, 8'h12, 8'h34, 8'h56, 8'h78};
        test_dout = {8'h00, 8'h00, 8'h00, 8'h00, 8'h00};
        spi_exchange(1, test_din, test_dout);
        
        #15us $finish; // End simulation
    end

endmodule