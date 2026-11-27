// =============================================================================
// File: apb_gpio.v
// Project: AMBA AHB-Lite to APB4 Bridge with 4 APB Slaves (Topic 10)
// Module: Slave 0 - 32-bit APB General Purpose Input/Output (GPIO) Controller
// Course: Digital System Design (DSD) - Fall 2026
// Authors: Chu Nguyen Phuoc Loc 
// =============================================================================

`timescale 1ns/1ps

module apb_gpio #(
    parameter DATA_WIDTH = 32,
    parameter ADDR_WIDTH = 12   // 4KB address space per slave
)(
    // APB4 Interface
    input  wire                  PCLK,
    input  wire                  PRESETn,
    input  wire                  PSEL,
    input  wire                  PENABLE,
    input  wire                  PWRITE,
    input  wire [ADDR_WIDTH-1:0] PADDR,
    input  wire [DATA_WIDTH-1:0] PWDATA,
    input  wire [3:0]            PSTRB,
    output reg  [DATA_WIDTH-1:0] PRDATA,
    output wire                  PREADY,
    output reg                   PSLVERR,

    // External GPIO Physical Interface
    input  wire [31:0]           gpio_i,      // Physical inputs (SW, KEY, etc.)
    output wire [31:0]           gpio_o,      // Physical outputs (LEDR, LEDG, etc.)
    output wire [31:0]           gpio_oe,     // Output enable / direction (1=out, 0=in)
    output wire                  gpio_irq     // Interrupt output to system
);

    // -------------------------------------------------------------------------
    // Register Address Offsets
    // -------------------------------------------------------------------------
    localparam [ADDR_WIDTH-1:0]
        REG_DATA_OUT  = 12'h000, // 0x00: Data Output Register (R/W)
        REG_DATA_IN   = 12'h004, // 0x04: Data Input Register (RO)
        REG_DIRECTION = 12'h008, // 0x08: Direction Register (R/W, 1=out, 0=in)
        REG_INT_EN    = 12'h00C, // 0x0C: Interrupt Enable Register (R/W)
        REG_INT_STAT  = 12'h010, // 0x10: Interrupt Status Register (R/W1C)
        REG_INT_POL   = 12'h014; // 0x14: Interrupt Polarity (0=rising, 1=falling)

    // -------------------------------------------------------------------------
    // Internal Registers
    // -------------------------------------------------------------------------
    reg [31:0] reg_data_out;
    reg [31:0] reg_direction;
    reg [31:0] reg_int_en;
    reg [31:0] reg_int_stat;
    reg [31:0] reg_int_pol;

    // -------------------------------------------------------------------------
    // 2-Stage Flip-Flop Synchronizer for External Inputs (Anti-Metastability)
    // -------------------------------------------------------------------------
    reg [31:0] sync_ff1;
    reg [31:0] sync_ff2;
    reg [31:0] sync_ff2_prev;

    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) begin
            sync_ff1      <= 32'h0000_0000;
            sync_ff2      <= 32'h0000_0000;
            sync_ff2_prev <= 32'h0000_0000;
        end else begin
            sync_ff1      <= gpio_i;
            sync_ff2      <= sync_ff1;
            sync_ff2_prev <= sync_ff2;
        end
    end

    // -------------------------------------------------------------------------
    // Edge Detection & Interrupt Logic
    // -------------------------------------------------------------------------
    wire [31:0] rising_edges  =  sync_ff2 & ~sync_ff2_prev;
    wire [31:0] falling_edges = ~sync_ff2 &  sync_ff2_prev;
    wire [31:0] detected_edges;

    genvar i;
    generate
        for (i = 0; i < 32; i = i + 1) begin : gen_edge_detect
            assign detected_edges[i] = reg_int_pol[i] ? falling_edges[i] : rising_edges[i];
        end
    endgenerate

    // Interrupt output asserts when any unmasked interrupt status bit is high
    assign gpio_irq = |(reg_int_stat & reg_int_en);

    // Physical pin assignments
    assign gpio_o   = reg_data_out;
    assign gpio_oe  = reg_direction;
    assign PREADY   = 1'b1; // Single-cycle zero-wait-state slave

    // -------------------------------------------------------------------------
    // APB Write Transfers (Byte-Strobe Aware)
    // -------------------------------------------------------------------------
    wire apb_write_active = PSEL && PENABLE && PWRITE;
    wire [ADDR_WIDTH-1:0] word_addr = {PADDR[ADDR_WIDTH-1:2], 2'b00};

    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) begin
            reg_data_out  <= 32'h0000_0000;
            reg_direction <= 32'h0000_0000;
            reg_int_en    <= 32'h0000_0000;
            reg_int_stat  <= 32'h0000_0000;
            reg_int_pol   <= 32'h0000_0000;
        end else begin
            // Latch edge triggers into status register
            reg_int_stat <= reg_int_stat | detected_edges;

            if (apb_write_active) begin
                case (word_addr)
                    REG_DATA_OUT: begin
                        if (PSTRB[0]) reg_data_out[7:0]   <= PWDATA[7:0];
                        if (PSTRB[1]) reg_data_out[15:8]  <= PWDATA[15:8];
                        if (PSTRB[2]) reg_data_out[23:16] <= PWDATA[23:16];
                        if (PSTRB[3]) reg_data_out[31:24] <= PWDATA[31:24];
                    end

                    REG_DIRECTION: begin
                        if (PSTRB[0]) reg_direction[7:0]   <= PWDATA[7:0];
                        if (PSTRB[1]) reg_direction[15:8]  <= PWDATA[15:8];
                        if (PSTRB[2]) reg_direction[23:16] <= PWDATA[23:16];
                        if (PSTRB[3]) reg_direction[31:24] <= PWDATA[31:24];
                    end

                    REG_INT_EN: begin
                        if (PSTRB[0]) reg_int_en[7:0]   <= PWDATA[7:0];
                        if (PSTRB[1]) reg_int_en[15:8]  <= PWDATA[15:8];
                        if (PSTRB[2]) reg_int_en[23:16] <= PWDATA[23:16];
                        if (PSTRB[3]) reg_int_en[31:24] <= PWDATA[31:24];
                    end

                    REG_INT_STAT: begin
                        // W1C: Writing 1 clears the corresponding status bit
                        if (PSTRB[0]) reg_int_stat[7:0]   <= (reg_int_stat[7:0]   | detected_edges[7:0])   & ~PWDATA[7:0];
                        if (PSTRB[1]) reg_int_stat[15:8]  <= (reg_int_stat[15:8]  | detected_edges[15:8])  & ~PWDATA[15:8];
                        if (PSTRB[2]) reg_int_stat[23:16] <= (reg_int_stat[23:16] | detected_edges[23:16]) & ~PWDATA[23:16];
                        if (PSTRB[3]) reg_int_stat[31:24] <= (reg_int_stat[31:24] | detected_edges[31:24]) & ~PWDATA[31:24];
                    end

                    REG_INT_POL: begin
                        if (PSTRB[0]) reg_int_pol[7:0]   <= PWDATA[7:0];
                        if (PSTRB[1]) reg_int_pol[15:8]  <= PWDATA[15:8];
                        if (PSTRB[2]) reg_int_pol[23:16] <= PWDATA[23:16];
                        if (PSTRB[3]) reg_int_pol[31:24] <= PWDATA[31:24];
                    end

                    default: ; // Unmapped registers ignored or handled by PSLVERR
                endcase
            end
        end
    end

    // -------------------------------------------------------------------------
    // APB Read Transfers & Error Reporting
    // -------------------------------------------------------------------------
    always @(*) begin
        PRDATA  = 32'h0000_0000;
        PSLVERR = 1'b0;

        if (PSEL) begin
            // Address error checking: unaligned access or offset out of range
            if (PADDR[1:0] != 2'b00 || word_addr > REG_INT_POL) begin
                PSLVERR = 1'b1;
            end else begin
                case (word_addr)
                    REG_DATA_OUT:  PRDATA = reg_data_out;
                    REG_DATA_IN:   PRDATA = sync_ff2;
                    REG_DIRECTION: PRDATA = reg_direction;
                    REG_INT_EN:    PRDATA = reg_int_en;
                    REG_INT_STAT:  PRDATA = reg_int_stat;
                    REG_INT_POL:   PRDATA = reg_int_pol;
                    default: begin
                        PRDATA  = 32'h0000_0000;
                        PSLVERR = 1'b1;
                    end
                endcase
            end
        end
    end

endmodule
