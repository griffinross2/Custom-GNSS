`timescale 1ns/1ns

`include "common_types.vh"
import common_types_pkg::*;

module ac_pca_search_tb;
    logic clk, nrst;                    // Clock and reset
    logic signal_in;                    // Input signal
    logic start;                        // Start acquisition
    sv_t sv;                            // SV number to search
    word_t acc_out;                     // Maximum correlation
    logic [9:0] code_index;             // Chip index of maximum correlation -> 0 thru 1022
    logic [4:0] start_index;            // Sample start index of maximum correlation -> 0 thru 18
    logic [5:0] dop_index;              // Doppler index of maximum correlation 0 thru 40 -> -5000 thru 5000 Hz in 250 Hz steps
    logic [23:0] code_slip;             // Current code slip since sample in 1/10 of a chip
    logic busy;
    logic start_out;
    sv_t sv_out;
    
    ac_pca_search dut (
        .clk(clk),
        .nrst(nrst),
        .start(start),
        .signal_in(signal_in),
        .sv(sv),
        .acc_out(acc_out),
        .code_index(code_index),
        .start_index(start_index),
        .dop_index(dop_index),
        .busy(busy),
        .start_out(start_out),
        .sv_out(sv_out)
    );
    initial begin
        clk = 0;
        forever #26.0417 clk = ~clk;
    end

    integer fd;
    logic [2:0] bit_count;
    logic [7:0] signal_byte;
    initial begin
        nrst = 0;
        start = 0;
        signal_in = 0;
        sv = 6'd25;
        bit_count = 0;

        #200 nrst = 1;
        
        @(posedge clk);
        start = 1;
        @(posedge clk);

        $display("Started search: %.2f ns", $realtime());

        fd = $fopen("../../../../signal.bin", "rb");
        if (fd == 0) begin
            $display("Error opening signal.bin");
            $finish;
        end

        // Read the input signal from the binary file
        while (!$feof(fd) && busy) begin
            @(negedge clk);
            if (bit_count == 0) begin
                // Read byte every 8 bits
                signal_byte = $fgetc(fd);
            end

            signal_in = signal_byte[bit_count];
            bit_count = bit_count + 1;
        end

        $fclose(fd);

        start = 0;

        wait (busy == 1'b0);

        $display("Finished search: %.2f ns", $realtime());

        #10 $finish; // End simulation
    end

endmodule