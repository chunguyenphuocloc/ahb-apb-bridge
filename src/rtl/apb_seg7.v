// =============================================================================
// File: apb_seg7.v
// Project: AMBA AHB-Lite to APB4 Bridge with 4 APB Slaves (Topic 10)
// Module: Slave 1 - 8-Digit 7-Segment Display Controller
// Course: Digital System Design (DSD) - Fall 2026
// Authors: Chu Nguyen Phuoc Loc 
// =============================================================================

`timescale 1ns/1ps

module apb_seg7 #(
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

    // Physical 7-Segment Outputs (Active Low, HEX0 - HEX7)
    output wire [6:0]            hex0,
    output wire [6:0]            hex1,
    output wire [6:0]            hex2,
    output wire [6:0]            hex3,
    output wire [6:0]            hex4,
    output wire [6:0]            hex5,
    output wire [6:0]            hex6,
    output wire [6:0]            hex7
);

    // -------------------------------------------------------------------------
    // Register Address Offsets
    // -------------------------------------------------------------------------
    localparam [ADDR_WIDTH-1:0]
        REG_HEX_LOW   = 12'h000, // 0x00: HEX3..HEX0 Nibble Values (R/W)
        REG_HEX_HIGH  = 12'h004, // 0x04: HEX7..HEX4 Nibble Values (R/W)
        REG_HEX_CTRL  = 12'h008, // 0x08: Control Register (Enables & Mode) (R/W)
        REG_RAW_LOW   = 12'h00C, // 0x0C: Direct Raw Segments HEX3..HEX0 (R/W)
        REG_RAW_HIGH  = 12'h010; // 0x10: Direct Raw Segments HEX7..HEX4 (R/W)

    // -------------------------------------------------------------------------
    // Internal Registers
    // -------------------------------------------------------------------------
    reg [31:0] reg_hex_low;   // [3:0]=HEX0, [7:4]=HEX1, [11:8]=HEX2, [15:12]=HEX3
    reg [31:0] reg_hex_high;  // [3:0]=HEX4, [7:4]=HEX5, [11:8]=HEX6, [15:12]=HEX7
    reg [31:0] reg_hex_ctrl;  // [7:0]=Enable mask (1=On), [8]=Mode (0=Decode, 1=Raw)
    reg [31:0] reg_raw_low;   // [6:0]=HEX0, [14:8]=HEX1, [22:16]=HEX2, [30:24]=HEX3
    reg [31:0] reg_raw_high;  // [6:0]=HEX4, [14:8]=HEX5, [22:16]=HEX6, [30:24]=HEX7

    assign PREADY = 1'b1;

    // -------------------------------------------------------------------------
    // BCD / Hexadecimal to 7-Segment Decoder Function (Active-Low)
    // -------------------------------------------------------------------------
    function [6:0] bcd_to_7seg;
        input [3:0] nibble;
        begin
            case (nibble)
                4'h0: bcd_to_7seg = 7'b100_0000; // 0
                4'h1: bcd_to_7seg = 7'b111_1001; // 1
                4'h2: bcd_to_7seg = 7'b010_0100; // 2
                4'h3: bcd_to_7seg = 7'b011_0000; // 3
                4'h4: bcd_to_7seg = 7'b001_1001; // 4
                4'h5: bcd_to_7seg = 7'b001_0010; // 5
                4'h6: bcd_to_7seg = 7'b000_0010; // 6
                4'h7: bcd_to_7seg = 7'b111_1000; // 7
                4'h8: bcd_to_7seg = 7'b000_0000; // 8
                4'h9: bcd_to_7seg = 7'b001_0000; // 9
                4'hA: bcd_to_7seg = 7'b000_1000; // A
                4'hB: bcd_to_7seg = 7'b000_0011; // b
                4'hC: bcd_to_7seg = 7'b100_0110; // C
                4'hD: bcd_to_7seg = 7'b010_0001; // d
                4'hE: bcd_to_7seg = 7'b000_0110; // E
                4'hF: bcd_to_7seg = 7'b000_1110; // F
            endcase
        end
    endfunction

    // -------------------------------------------------------------------------
    // Segment Multiplexing & Blanking
    // -------------------------------------------------------------------------
    wire mode_raw = reg_hex_ctrl[8];
    wire [7:0] digit_en = reg_hex_ctrl[7:0];

    wire [6:0] dec_seg0 = bcd_to_7seg(reg_hex_low[3:0]);
    wire [6:0] dec_seg1 = bcd_to_7seg(reg_hex_low[7:4]);
    wire [6:0] dec_seg2 = bcd_to_7seg(reg_hex_low[11:8]);
    wire [6:0] dec_seg3 = bcd_to_7seg(reg_hex_low[15:12]);

    wire [6:0] dec_seg4 = bcd_to_7seg(reg_hex_high[3:0]);
    wire [6:0] dec_seg5 = bcd_to_7seg(reg_hex_high[7:4]);
    wire [6:0] dec_seg6 = bcd_to_7seg(reg_hex_high[11:8]);
    wire [6:0] dec_seg7 = bcd_to_7seg(reg_hex_high[15:12]);

    assign hex0 = !digit_en[0] ? 7'b111_1111 : (mode_raw ? reg_raw_low[6:0]   : dec_seg0);
    assign hex1 = !digit_en[1] ? 7'b111_1111 : (mode_raw ? reg_raw_low[14:8]  : dec_seg1);
    assign hex2 = !digit_en[2] ? 7'b111_1111 : (mode_raw ? reg_raw_low[22:16] : dec_seg2);
    assign hex3 = !digit_en[3] ? 7'b111_1111 : (mode_raw ? reg_raw_low[30:24] : dec_seg3);

    assign hex4 = !digit_en[4] ? 7'b111_1111 : (mode_raw ? reg_raw_high[6:0]   : dec_seg4);
    assign hex5 = !digit_en[5] ? 7'b111_1111 : (mode_raw ? reg_raw_high[14:8]  : dec_seg5);
    assign hex6 = !digit_en[6] ? 7'b111_1111 : (mode_raw ? reg_raw_high[22:16] : dec_seg6);
    assign hex7 = !digit_en[7] ? 7'b111_1111 : (mode_raw ? reg_raw_high[30:24] : dec_seg7);

    // -------------------------------------------------------------------------
    // APB Write Transfers (Byte-Strobe Aware)
    // -------------------------------------------------------------------------
    wire apb_write_active = PSEL && PENABLE && PWRITE;
    wire [ADDR_WIDTH-1:0] word_addr = {PADDR[ADDR_WIDTH-1:2], 2'b00};

    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) begin
            reg_hex_low  <= 32'h0000_0000;
            reg_hex_high <= 32'h0000_0000;
            reg_hex_ctrl <= 32'h0000_00FF; // All 8 digits enabled by default, decode mode
            reg_raw_low  <= 32'h7F7F_7F7F; // All digits blanked (active-low 1s)
            reg_raw_high <= 32'h7F7F_7F7F;
        end else if (apb_write_active) begin
            case (word_addr)
                REG_HEX_LOW: begin
                    if (PSTRB[0]) reg_hex_low[7:0]   <= PWDATA[7:0];
                    if (PSTRB[1]) reg_hex_low[15:8]  <= PWDATA[15:8];
                    if (PSTRB[2]) reg_hex_low[23:16] <= PWDATA[23:16];
                    if (PSTRB[3]) reg_hex_low[31:24] <= PWDATA[31:24];
                end

                REG_HEX_HIGH: begin
                    if (PSTRB[0]) reg_hex_high[7:0]   <= PWDATA[7:0];
                    if (PSTRB[1]) reg_hex_high[15:8]  <= PWDATA[15:8];
                    if (PSTRB[2]) reg_hex_high[23:16] <= PWDATA[23:16];
                    if (PSTRB[3]) reg_hex_high[31:24] <= PWDATA[31:24];
                end

                REG_HEX_CTRL: begin
                    if (PSTRB[0]) reg_hex_ctrl[7:0]   <= PWDATA[7:0];
                    if (PSTRB[1]) reg_hex_ctrl[15:8]  <= PWDATA[15:8];
                    if (PSTRB[2]) reg_hex_ctrl[23:16] <= PWDATA[23:16];
                    if (PSTRB[3]) reg_hex_ctrl[31:24] <= PWDATA[31:24];
                end

                REG_RAW_LOW: begin
                    if (PSTRB[0]) reg_raw_low[7:0]   <= PWDATA[7:0];
                    if (PSTRB[1]) reg_raw_low[15:8]  <= PWDATA[15:8];
                    if (PSTRB[2]) reg_raw_low[23:16] <= PWDATA[23:16];
                    if (PSTRB[3]) reg_raw_low[31:24] <= PWDATA[31:24];
                end

                REG_RAW_HIGH: begin
                    if (PSTRB[0]) reg_raw_high[7:0]   <= PWDATA[7:0];
                    if (PSTRB[1]) reg_raw_high[15:8]  <= PWDATA[15:8];
                    if (PSTRB[2]) reg_raw_high[23:16] <= PWDATA[23:16];
                    if (PSTRB[3]) reg_raw_high[31:24] <= PWDATA[31:24];
                end

                default: ;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // APB Read Transfers & Error Reporting
    // -------------------------------------------------------------------------
    always @(*) begin
        PRDATA  = 32'h0000_0000;
        PSLVERR = 1'b0;

        if (PSEL) begin
            if (PADDR[1:0] != 2'b00 || word_addr > REG_RAW_HIGH) begin
                PSLVERR = 1'b1;
            end else begin
                case (word_addr)
                    REG_HEX_LOW:  PRDATA = reg_hex_low;
                    REG_HEX_HIGH: PRDATA = reg_hex_high;
                    REG_HEX_CTRL: PRDATA = reg_hex_ctrl;
                    REG_RAW_LOW:  PRDATA = reg_raw_low;
                    REG_RAW_HIGH: PRDATA = reg_raw_high;
                    default: begin
                        PRDATA  = 32'h0000_0000;
                        PSLVERR = 1'b1;
                    end
                endcase
            end
        end
    end

endmodule
