package cache_pkg;
    // System-wide parameters
    parameter int SYS_ADDR_WIDTH     = 16;
    parameter int SYS_LINE_BYTES     = 64;
    parameter int SYS_BEAT_WIDTH     = 64;
    parameter int L1_CACHE_BYTES     = 1024;
    parameter int L1_NUM_WAYS        = 4;
    parameter int L1_MSHR_ENTRIES    = 4;
    parameter int L1_MSHR_SUB_SLOTS  = 2;
    parameter int L1_WB_ENTRIES      = 4;
    parameter int L1_LSU_TAG_WIDTH   = 3;

    // L2 parameters (for upcoming L2 integration)
    parameter int L2_CACHE_BYTES     = 2048;
    parameter int L2_NUM_WAYS        = 8;
    parameter int L2_MSHR_ENTRIES    = 4;
    parameter int L2_MSHR_SUB_SLOTS  = 2;
    parameter int L2_WB_ENTRIES      = 4;
endpackage
