// =============================================================================
// File: ahb_traffic_gen.v
// Project: AMBA AHB-Lite to APB4 Bridge with 4 APB Slaves (Topic 10)
// Module: Synthesizable AHB Master Traffic Generator for FPGA Demonstration
// Course: Digital System Design (DSD) - Fall 2026
// Authors: Chu Nguyen Phuoc Loc 
// =============================================================================

`timescale 1ns/1ps

module ahb_traffic_gen #(
    parameter ADDR_WIDTH = 32,
    parameter DATA_WIDTH = 32
)(
    input  wire                  clk,
    input  wire                  rst_n,

    // User Interactive Controls (from DE2-115 keys and switches)
    input  wire                  trigger_key, // KEY[1] debounced pulse
    input  wire                  mode_auto,   // SW[17]: 1=Auto Demo, 0=Manual
    input  wire                  cmd_write,   // SW[16]: 1=Write, 0=Read
    input  wire [3:0]            slave_sel,   // SW[15:12]: Slave 0..3
    input  wire [3:0]            reg_sel,     // SW[11:8]: Register Offset
    input  wire [7:0]            data_in,     // SW[7:0]: Data Byte

    // AHB-Lite Master Interface
    output reg                   HSEL,
    output reg  [ADDR_WIDTH-1:0] HADDR,
    output reg  [1:0]            HTRANS,
    output reg                   HWRITE,
    output reg  [2:0]            HSIZE,
    output reg  [2:0]            HBURST,
    output reg  [DATA_WIDTH-1:0] HWDATA,
    input  wire                  HREADYOUT,
    input  wire                  HRESP,
    input  wire [DATA_WIDTH-1:0] HRDATA,

    // Status Outputs
    output reg  [31:0]           last_read_data,
    output reg  [31:0]           last_addr,
    output reg                   busy
);

    // -------------------------------------------------------------------------
    // Master FSM States
    // -------------------------------------------------------------------------
    localparam [2:0]
        M_IDLE     = 3'b000,
        M_ADDR     = 3'b001,
        M_DATA     = 3'b010,
        M_WAIT     = 3'b011,
        M_DONE     = 3'b100;

    reg [2:0] state;

    // Automatic Demo Sequencer
    reg [23:0] auto_timer;
    reg [3:0]  auto_step;
    wire       auto_tick = (auto_timer == 24'd12_500_000); // 4 Hz step rate @ 50MHz

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            auto_timer <= 24'd0;
            auto_step  <= 4'd0;
        end else if (mode_auto) begin
            if (auto_tick) begin
                auto_timer <= 24'd0;
                auto_step  <= (auto_step == 4'd9) ? 4'd0 : auto_step + 1'b1;
            end else begin
                auto_timer <= auto_timer + 1'b1;
            end
        end else begin
            auto_timer <= 24'd0;
            auto_step  <= 4'd0;
        end
    end

    // Auto command decoding
    reg [ADDR_WIDTH-1:0] target_addr;
    reg [DATA_WIDTH-1:0] target_wdata;
    reg                  target_write;

    always @(*) begin
        if (mode_auto) begin
            case (auto_step)
                // Step 0: Write 0x0000_1234 to 7-Segment HEX_LOW (0x4000_1000)
                4'd0: begin
                    target_addr  = 32'h4000_1000;
                    target_wdata = 32'h0000_1234;
                    target_write = 1'b1;
                end
                // Step 1: Write 0x0000_5678 to 7-Segment HEX_HIGH (0x4000_1004)
                4'd1: begin
                    target_addr  = 32'h4000_1004;
                    target_wdata = 32'h0000_5678;
                    target_write = 1'b1;
                end
                // Step 2: Configure Timer Reload = 0x0005_0000 (0x4000_2000)
                4'd2: begin
                    target_addr  = 32'h4000_2000;
                    target_wdata = 32'h0005_0000;
                    target_write = 1'b1;
                end
                // Step 3: Configure Timer PWM Duty = 192 (75%) (0x4000_200C)
                4'd3: begin
                    target_addr  = 32'h4000_200C;
                    target_wdata = 32'h0000_00C0;
                    target_write = 1'b1;
                end
                // Step 4: Enable Timer + PWM + Interrupt (0x4000_2008)
                4'd4: begin
                    target_addr  = 32'h4000_2008;
                    target_wdata = 32'h0000_0017;
                    target_write = 1'b1;
                end
                // Step 5: Write pattern 0x0000_00AA to GPIO DATA_OUT (0x4000_0000)
                4'd5: begin
                    target_addr  = 32'h4000_0000;
                    target_wdata = 32'h0000_00AA;
                    target_write = 1'b1;
                end
                // Step 6: Read GPIO DATA_IN (0x4000_0004)
                4'd6: begin
                    target_addr  = 32'h4000_0004;
                    target_wdata = 32'h0000_0000;
                    target_write = 1'b0;
                end
                // Step 7: Send ASCII 'D' via UART (0x4000_3000)
                4'd7: begin
                    target_addr  = 32'h4000_3000;
                    target_wdata = 32'h0000_0044; // 'D'
                    target_write = 1'b1;
                end
                // Step 8: Send ASCII 'S' via UART (0x4000_3000)
                4'd8: begin
                    target_addr  = 32'h4000_3000;
                    target_wdata = 32'h0000_0053; // 'S'
                    target_write = 1'b1;
                end
                // Step 9: Send ASCII 'D' via UART (0x4000_3000)
                4'd9: begin
                    target_addr  = 32'h4000_3000;
                    target_wdata = 32'h0000_0044; // 'D'
                    target_write = 1'b1;
                end
                default: begin
                    target_addr  = 32'h4000_0000;
                    target_wdata = 32'h0000_0000;
                    target_write = 1'b0;
                end
            endcase
        end else begin
            // Manual user switch control
            target_addr  = {16'h4000, slave_sel, 6'd0, reg_sel, 2'b00};
            target_wdata = {24'd0, data_in};
            target_write = cmd_write;
        end
    end

    // Master FSM Execution
    wire req_trigger = mode_auto ? auto_tick : trigger_key;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= M_IDLE;
            HSEL           <= 1'b0;
            HADDR          <= {ADDR_WIDTH{1'b0}};
            HTRANS         <= 2'b00;
            HWRITE         <= 1'b0;
            HSIZE          <= 3'b010;
            HBURST         <= 3'b000;
            HWDATA         <= {DATA_WIDTH{1'b0}};
            last_read_data <= {DATA_WIDTH{1'b0}};
            last_addr      <= {ADDR_WIDTH{1'b0}};
            busy           <= 1'b0;
        end else begin
            case (state)
                M_IDLE: begin
                    busy <= 1'b0;
                    if (req_trigger && HREADYOUT) begin
                        busy      <= 1'b1;
                        HSEL      <= 1'b1;
                        HADDR     <= target_addr;
                        last_addr <= target_addr;
                        HTRANS    <= 2'b10; // NONSEQ
                        HWRITE    <= target_write;
                        HSIZE     <= 3'b010; // 32-bit Word
                        state     <= M_ADDR;
                    end
                end

                M_ADDR: begin
                    if (HREADYOUT) begin
                        // Address phase accepted; proceed to data phase
                        HWDATA <= target_wdata;
                        HSEL   <= 1'b0;
                        HTRANS <= 2'b00; // IDLE
                        HWRITE <= 1'b0;
                        state  <= M_DATA;
                    end
                end

                M_DATA: begin
                    if (HREADYOUT) begin
                        // Data phase completed
                        if (!HWRITE) begin
                            last_read_data <= HRDATA;
                        end
                        state <= M_DONE;
                    end
                end

                M_DONE: begin
                    busy  <= 1'b0;
                    state <= M_IDLE;
                end

                default: state <= M_IDLE;
            endcase
        end
    end

endmodule
