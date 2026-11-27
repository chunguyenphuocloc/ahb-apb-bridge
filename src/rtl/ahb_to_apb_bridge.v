// =============================================================================
// File: ahb_to_apb_bridge.v
// Project: AMBA AHB-Lite to APB4 Bridge with 4 APB Slaves (Topic 10)
// Course: Digital System Design (DSD) - Fall 2026
// Authors: Chu Nguyen Phuoc Loc 
// Standard: ARM AMBA 3 AHB-Lite (IHI 0033A) & AMBA APB v2.0/APB4 (IHI 0024D)
// =============================================================================

`timescale 1ns/1ps

module ahb_to_apb_bridge #(
    parameter ADDR_WIDTH = 32,
    parameter DATA_WIDTH = 32,
    parameter NUM_SLAVES = 4
)(
    // -------------------------------------------------------------------------
    // Global Clock & Reset
    // -------------------------------------------------------------------------
    input  wire                  HCLK,
    input  wire                  HRESETn,

    // -------------------------------------------------------------------------
    // AHB-Lite Slave Interface
    // -------------------------------------------------------------------------
    input  wire                  HSEL,
    input  wire [ADDR_WIDTH-1:0] HADDR,
    input  wire [1:0]            HTRANS,     // 2'b00: IDLE, 2'b01: BUSY, 2'b10: NONSEQ, 2'b11: SEQ
    input  wire                  HWRITE,
    input  wire [2:0]            HSIZE,      // 3'b000: Byte, 3'b001: Halfword, 3'b010: Word
    input  wire [2:0]            HBURST,
    input  wire [DATA_WIDTH-1:0] HWDATA,
    input  wire                  HREADY,     // Transfer ready input from interconnect
    output reg                   HREADYOUT,  // Transfer ready output to master
    output reg                   HRESP,      // Transfer response: 1'b0 = OKAY, 1'b1 = ERROR
    output wire [DATA_WIDTH-1:0] HRDATA,

    // -------------------------------------------------------------------------
    // APB4 Master Interface
    // -------------------------------------------------------------------------
    output wire                  PCLK,
    output wire                  PRESETn,
    output wire [ADDR_WIDTH-1:0] PADDR,
    output wire [NUM_SLAVES-1:0] PSEL,       // One-hot select for Slave 0, 1, 2, 3
    output wire                  PENABLE,
    output wire                  PWRITE,
    output wire [DATA_WIDTH-1:0] PWDATA,
    output wire [3:0]            PSTRB,      // Byte write strobes
    output wire [2:0]            PPROT,      // 3'b000: Normal, Secure, Data

    // Multiplexed APB Slave Responses
    input  wire [DATA_WIDTH-1:0] PRDATA,     // Multiplexed from active slave
    input  wire                  PREADY,     // Multiplexed from active slave
    input  wire                  PSLVERR     // Multiplexed from active slave
);

    // Synchronous clock and reset forwarding
    assign PCLK    = HCLK;
    assign PRESETn = HRESETn;
    assign PPROT   = 3'b000;

    // -------------------------------------------------------------------------
    // FSM State Definitions
    // -------------------------------------------------------------------------
    localparam [2:0]
        ST_IDLE    = 3'b000,
        ST_SETUP   = 3'b001,
        ST_ACCESS  = 3'b010,
        ST_ERROR_1 = 3'b011,
        ST_ERROR_2 = 3'b100;

    reg [2:0] current_state, next_state;

    // -------------------------------------------------------------------------
    // Address Phase Registers
    // -------------------------------------------------------------------------
    reg [ADDR_WIDTH-1:0] reg_haddr;
    reg                  reg_hwrite;
    reg [2:0]            reg_hsize;
    reg [NUM_SLAVES-1:0] reg_psel;
    reg                  reg_unmapped;
    reg [3:0]            reg_pstrb;
    reg [DATA_WIDTH-1:0] reg_pwdata;
    reg [DATA_WIDTH-1:0] reg_hrdata;

    // Detect valid active transfer request on AHB bus
    // Transfer is valid when HSEL is high, previous transfer finished (HREADY=1),
    // and HTRANS indicates a non-sequential or sequential transfer.
    wire ahb_transfer_valid = HSEL && HREADY && (HTRANS == 2'b10 || HTRANS == 2'b11);

    // -------------------------------------------------------------------------
    // Address Decoder Combinational Function (Address Phase)
    // Range: 0x4000_0000 - 0x4000_3FFF (4 Slaves, each 4KB)
    // -------------------------------------------------------------------------
    reg [NUM_SLAVES-1:0] dec_psel;
    reg                  dec_unmapped;

    always @(*) begin
        dec_psel     = 4'b0000;
        dec_unmapped = 1'b0;

        if (HADDR[31:16] == 16'h4000) begin
            case (HADDR[15:12])
                4'h0: dec_psel = 4'b0001; // Slave 0: APB GPIO (0x4000_0000 - 0x4000_0FFF)
                4'h1: dec_psel = 4'b0010; // Slave 1: APB 7-Segment (0x4000_1000 - 0x4000_1FFF)
                4'h2: dec_psel = 4'b0100; // Slave 2: APB Timer/PWM (0x4000_2000 - 0x4000_2FFF)
                4'h3: dec_psel = 4'b1000; // Slave 3: APB UART (0x4000_3000 - 0x4000_3FFF)
                default: dec_unmapped = 1'b1;
            endcase
        end else begin
            dec_unmapped = 1'b1;
        end
    end

    // -------------------------------------------------------------------------
    // Byte Strobe Generation Function (from HSIZE and HADDR[1:0])
    // -------------------------------------------------------------------------
    function [3:0] gen_pstrb;
        input [2:0] size;
        input [1:0] addr_low;
        begin
            case (size)
                3'b000: // Byte transfer (8-bit)
                    case (addr_low)
                        2'b00: gen_pstrb = 4'b0001;
                        2'b01: gen_pstrb = 4'b0010;
                        2'b10: gen_pstrb = 4'b0100;
                        2'b11: gen_pstrb = 4'b1000;
                    endcase
                3'b001: // Halfword transfer (16-bit)
                    case (addr_low[1])
                        1'b0:  gen_pstrb = 4'b0011;
                        1'b1:  gen_pstrb = 4'b1100;
                    endcase
                default: // Word transfer (32-bit)
                    gen_pstrb = 4'b1111;
            endcase
        end
    endfunction

    // -------------------------------------------------------------------------
    // Address Phase Sampling
    // Sample when entering ST_SETUP from ST_IDLE, or when pipelining from ST_ACCESS
    // -------------------------------------------------------------------------
    wire sample_address = ((current_state == ST_IDLE) && ahb_transfer_valid) ||
                          ((current_state == ST_ACCESS) && PREADY && ahb_transfer_valid) ||
                          ((current_state == ST_ERROR_2) && ahb_transfer_valid);

    always @(posedge HCLK or negedge HRESETn) begin
        if (!HRESETn) begin
            reg_haddr    <= {ADDR_WIDTH{1'b0}};
            reg_hwrite   <= 1'b0;
            reg_hsize    <= 3'b010;
            reg_psel     <= {NUM_SLAVES{1'b0}};
            reg_unmapped <= 1'b0;
            reg_pstrb    <= 4'b1111;
        end else if (sample_address) begin
            reg_haddr    <= HADDR;
            reg_hwrite   <= HWRITE;
            reg_hsize    <= HSIZE;
            reg_psel     <= dec_psel;
            reg_unmapped <= dec_unmapped;
            reg_pstrb    <= gen_pstrb(HSIZE, HADDR[1:0]);
        end
    end

    // -------------------------------------------------------------------------
    // FSM State Register
    // -------------------------------------------------------------------------
    always @(posedge HCLK or negedge HRESETn) begin
        if (!HRESETn) begin
            current_state <= ST_IDLE;
        end else begin
            current_state <= next_state;
        end
    end

    // -------------------------------------------------------------------------
    // Next State Logic
    // -------------------------------------------------------------------------
    always @(*) begin
        next_state = current_state;

        case (current_state)
            ST_IDLE: begin
                if (ahb_transfer_valid)
                    next_state = ST_SETUP;
                else
                    next_state = ST_IDLE;
            end

            ST_SETUP: begin
                // Transition directly to ACCESS phase per APB specification
                next_state = ST_ACCESS;
            end

            ST_ACCESS: begin
                if (reg_unmapped) begin
                    // Unmapped address triggers immediate 2-cycle ERROR response
                    next_state = ST_ERROR_1;
                end else if (!PREADY) begin
                    // Slave is inserting wait states; remain in ACCESS
                    next_state = ST_ACCESS;
                end else if (PSLVERR) begin
                    // Slave asserted error; initiate 2-cycle ERROR response
                    next_state = ST_ERROR_1;
                end else begin
                    // Normal transfer completion
                    if (ahb_transfer_valid)
                        next_state = ST_SETUP; // Back-to-back pipelined transfer
                    else
                        next_state = ST_IDLE;
                end
            end

            ST_ERROR_1: begin
                // Cycle 1 of 2-cycle AHB ERROR response
                next_state = ST_ERROR_2;
            end

            ST_ERROR_2: begin
                // Cycle 2 of 2-cycle AHB ERROR response completes
                if (ahb_transfer_valid)
                    next_state = ST_SETUP;
                else
                    next_state = ST_IDLE;
            end

            default: next_state = ST_IDLE;
        endcase
    end

    // -------------------------------------------------------------------------
    // Data Capture: Latch PWDATA and HRDATA
    // -------------------------------------------------------------------------
    always @(posedge HCLK or negedge HRESETn) begin
        if (!HRESETn) begin
            reg_pwdata <= {DATA_WIDTH{1'b0}};
            reg_hrdata <= {DATA_WIDTH{1'b0}};
        end else begin
            // Latch write data at transition from SETUP to ACCESS
            if (current_state == ST_SETUP) begin
                reg_pwdata <= HWDATA;
            end

            // Latch read data when transfer completes in ACCESS
            if (current_state == ST_ACCESS && PREADY && !PSLVERR && !reg_hwrite && !reg_unmapped) begin
                reg_hrdata <= PRDATA;
            end
        end
    end

    // -------------------------------------------------------------------------
    // APB Signal Assignments (Clean Glitch-Free Architecture)
    // -------------------------------------------------------------------------
    assign PADDR   = reg_haddr;
    assign PWRITE  = reg_hwrite;
    assign PSTRB   = reg_pstrb;
    assign PWDATA  = (current_state == ST_SETUP) ? HWDATA : reg_pwdata;
    assign PENABLE = (current_state == ST_ACCESS);

    // PSEL is active during SETUP and ACCESS phases for valid mapped slaves
    assign PSEL    = (current_state == ST_SETUP || current_state == ST_ACCESS) && !reg_unmapped ?
                     reg_psel : {NUM_SLAVES{1'b0}};

    // -------------------------------------------------------------------------
    // AHB Response Output Logic (HREADYOUT, HRESP, HRDATA)
    // -------------------------------------------------------------------------
    always @(*) begin
        HREADYOUT = 1'b1;
        HRESP     = 1'b0; // 1'b0 = OKAY

        case (current_state)
            ST_IDLE: begin
                HREADYOUT = 1'b1;
                HRESP     = 1'b0;
            end

            ST_SETUP: begin
                // Hold AHB master during APB setup phase
                HREADYOUT = 1'b0;
                HRESP     = 1'b0;
            end

            ST_ACCESS: begin
                if (reg_unmapped) begin
                    HREADYOUT = 1'b0;
                    HRESP     = 1'b0;
                end else if (!PREADY) begin
                    // Slave wait-state stretching
                    HREADYOUT = 1'b0;
                    HRESP     = 1'b0;
                end else if (PSLVERR) begin
                    // Error detected, will transition to ST_ERROR_1
                    HREADYOUT = 1'b0;
                    HRESP     = 1'b0;
                end else begin
                    // Normal completion
                    HREADYOUT = 1'b1;
                    HRESP     = 1'b0;
                end
            end

            ST_ERROR_1: begin
                // Cycle 1 of 2-cycle ERROR response: HRESP = 1, HREADYOUT = 0
                HREADYOUT = 1'b0;
                HRESP     = 1'b1;
            end

            ST_ERROR_2: begin
                // Cycle 2 of 2-cycle ERROR response: HRESP = 1, HREADYOUT = 1
                HREADYOUT = 1'b1;
                HRESP     = 1'b1;
            end

            default: begin
                HREADYOUT = 1'b1;
                HRESP     = 1'b0;
            end
        endcase
    end

    // Forward read data to master: in ACCESS phase forward PRDATA directly, otherwise held reg_hrdata
    assign HRDATA = (current_state == ST_ACCESS && PREADY) ? PRDATA : reg_hrdata;

endmodule
