`ifndef COMMON_TYPES_VH
`define COMMON_TYPES_VH

// Common types package
package common_types_pkg;

    parameter SAMPLE_RATE = 19200000;           // Sample rate
    parameter IF_RATE = 4020000;                // GPS L1 C/A frequency
    parameter GPS_L1CA_FREQ = 1575420000;       // GPS L1 C/A frequency

    parameter WORD_W = 32;                      // Word width
    parameter ACC_W = 16;                       // Accumulator width

    typedef logic [WORD_W-1:0] word_t;          // Word type
    typedef logic [5:0] sv_t;                   // SV number type
    typedef logic [10:1] l1ca_lfsr_t;           // LFSR type for G1 and G2
    typedef logic [9:0] gps_chip_t;             // Chip index type
    typedef logic signed [ACC_W-1:0] acc_t;     // Accumulator type
endpackage

`endif // COMMON_TYPES_VH
