// =============================================================================
// File: apb_timer.v
// Project: AMBA AHB-Lite to APB4 Bridge with 4 APB Slaves (Topic 10)
// Module: Slave 2 - 32-bit Programmable Timer with PWM Generator
// Course: Digital System Design (DSD) - Fall 2026
// Authors: Chu Nguyen Phuoc Loc 
// =============================================================================

`timescale 1ns/1ps

module apb_timer #(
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
    output reg                   PREADY,
    output reg                   PSLVERR,

    // Peripheral Outputs
    output wire                  timer_irq,   // Timer timeout interrupt
    output reg                   pwm_out      // Pulse-Width Modulation output
);

    // -------------------------------------------------------------------------
    // Register Address Offsets
    // -------------------------------------------------------------------------
    localparam [ADDR_WIDTH-1:0]
        REG_TIMER_LOAD      = 12'h000, // 0x00: Timer Initial/Reload Value (R/W)
        REG_TIMER_VAL       = 12'h004, // 0x04: Current Timer Counter Value (R/W)
        REG_TIMER_CTRL      = 12'h008, // 0x08: Control Register (EN, Auto, IntEn, IntStat, PWM_EN) (R/W)
        REG_PWM_CONFIG      = 12'h00C, // 0x0C: PWM Duty & Period Configuration (R/W)
        REG_TIMER_PRESCALER = 12'h010, // 0x10: Clock Prescaler Divider (R/W)
        REG_WAIT_CONFIG     = 12'h014; // 0x14: Wait-State Injection Config (for BFM testing) (R/W)

    // -------------------------------------------------------------------------
    // Internal Registers
    // -------------------------------------------------------------------------
    reg [31:0] reg_timer_load;
    reg [31:0] reg_timer_val;
    reg [31:0] reg_timer_ctrl;
    reg [31:0] reg_pwm_config;
    reg [31:0] reg_prescaler;
    reg [31:0] reg_wait_config;

    // Prescaler internal counter
    reg [31:0] prescaler_cnt;

    // Control bit extraction
    wire timer_en        = reg_timer_ctrl[0];
    wire auto_reload     = reg_timer_ctrl[1];
    wire int_en          = reg_timer_ctrl[2];
    reg  int_pending;
    wire pwm_en          = reg_timer_ctrl[4];

    // PWM 8-bit counter
    reg [7:0] pwm_counter;
    wire [7:0] pwm_duty = reg_pwm_config[7:0];

    // Interrupt output
    assign timer_irq = int_pending && int_en;

    // -------------------------------------------------------------------------
    // Configurable Wait-State Counter (Hardware verification of PREADY=0)
    // -------------------------------------------------------------------------
    reg [3:0] wait_counter;
    wire [3:0] target_waits = reg_wait_config[3:0];

    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) begin
            wait_counter <= 4'h0;
            PREADY       <= 1'b1;
        end else if (PSEL && !PENABLE) begin
            // Setup phase: initialize wait counter
            wait_counter <= target_waits;
            PREADY       <= (target_waits == 4'h0);
        end else if (PSEL && PENABLE) begin
            // Access phase: count down wait states
            if (wait_counter > 4'h1) begin
                wait_counter <= wait_counter - 1'b1;
                PREADY       <= 1'b0;
            end else if (wait_counter == 4'h1) begin
                wait_counter <= 4'h0;
                PREADY       <= 1'b1;
            end else begin
                PREADY       <= 1'b1;
            end
        end else begin
            wait_counter <= 4'h0;
            PREADY       <= 1'b1;
        end
    end

    // -------------------------------------------------------------------------
    // Prescaler & 32-bit Down-Counter Core
    // -------------------------------------------------------------------------
    wire prescaler_tick = (prescaler_cnt == 32'd0);

    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) begin
            prescaler_cnt <= 32'd0;
            reg_timer_val <= 32'd0;
            int_pending   <= 1'b0;
        end else begin
            if (timer_en) begin
                if (prescaler_tick) begin
                    prescaler_cnt <= reg_prescaler;
                    if (reg_timer_val == 32'd0) begin
                        int_pending <= 1'b1; // Trigger interrupt
                        if (auto_reload)
                            reg_timer_val <= reg_timer_load;
                        else
                            reg_timer_val <= 32'd0;
                    end else begin
                        reg_timer_val <= reg_timer_val - 1'b1;
                    end
                end else begin
                    prescaler_cnt <= prescaler_cnt - 1'b1;
                end
            end

            // APB Write updates (overrides counter if written)
            if (PSEL && PENABLE && PWRITE && PREADY) begin
                if (PADDR[11:0] == REG_TIMER_VAL) begin
                    if (PSTRB[0]) reg_timer_val[7:0]   <= PWDATA[7:0];
                    if (PSTRB[1]) reg_timer_val[15:8]  <= PWDATA[15:8];
                    if (PSTRB[2]) reg_timer_val[23:16] <= PWDATA[23:16];
                    if (PSTRB[3]) reg_timer_val[31:24] <= PWDATA[31:24];
                end
                if (PADDR[11:0] == REG_TIMER_CTRL && PSTRB[0] && PWDATA[3]) begin
                    int_pending <= 1'b0; // W1C to clear interrupt
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 8-bit PWM Output Generator
    // -------------------------------------------------------------------------
    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) begin
            pwm_counter <= 8'd0;
            pwm_out     <= 1'b0;
        end else if (pwm_en) begin
            pwm_counter <= pwm_counter + 1'b1;
            pwm_out     <= (pwm_counter < pwm_duty);
        end else begin
            pwm_counter <= 8'd0;
            pwm_out     <= 1'b0;
        end
    end

    // -------------------------------------------------------------------------
    // APB Write Transfers (Byte-Strobe Aware)
    // -------------------------------------------------------------------------
    wire apb_write_active = PSEL && PENABLE && PWRITE && PREADY;
    wire [ADDR_WIDTH-1:0] word_addr = {PADDR[ADDR_WIDTH-1:2], 2'b00};

    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) begin
            reg_timer_load  <= 32'h0000_0000;
            reg_timer_ctrl  <= 32'h0000_0000;
            reg_pwm_config  <= 32'h0000_0080; // 50% duty default
            reg_prescaler   <= 32'h0000_0000;
            reg_wait_config <= 32'h0000_0000; // 0 wait states default
        end else if (apb_write_active) begin
            case (word_addr)
                REG_TIMER_LOAD: begin
                    if (PSTRB[0]) reg_timer_load[7:0]   <= PWDATA[7:0];
                    if (PSTRB[1]) reg_timer_load[15:8]  <= PWDATA[15:8];
                    if (PSTRB[2]) reg_timer_load[23:16] <= PWDATA[23:16];
                    if (PSTRB[3]) reg_timer_load[31:24] <= PWDATA[31:24];
                end

                REG_TIMER_CTRL: begin
                    if (PSTRB[0]) reg_timer_ctrl[7:0]   <= PWDATA[7:0];
                    if (PSTRB[1]) reg_timer_ctrl[15:8]  <= PWDATA[15:8];
                    if (PSTRB[2]) reg_timer_ctrl[23:16] <= PWDATA[23:16];
                    if (PSTRB[3]) reg_timer_ctrl[31:24] <= PWDATA[31:24];
                end

                REG_PWM_CONFIG: begin
                    if (PSTRB[0]) reg_pwm_config[7:0]   <= PWDATA[7:0];
                    if (PSTRB[1]) reg_pwm_config[15:8]  <= PWDATA[15:8];
                    if (PSTRB[2]) reg_pwm_config[23:16] <= PWDATA[23:16];
                    if (PSTRB[3]) reg_pwm_config[31:24] <= PWDATA[31:24];
                end

                REG_TIMER_PRESCALER: begin
                    if (PSTRB[0]) reg_prescaler[7:0]   <= PWDATA[7:0];
                    if (PSTRB[1]) reg_prescaler[15:8]  <= PWDATA[15:8];
                    if (PSTRB[2]) reg_prescaler[23:16] <= PWDATA[23:16];
                    if (PSTRB[3]) reg_prescaler[31:24] <= PWDATA[31:24];
                end

                REG_WAIT_CONFIG: begin
                    if (PSTRB[0]) reg_wait_config[7:0]   <= PWDATA[7:0];
                    if (PSTRB[1]) reg_wait_config[15:8]  <= PWDATA[15:8];
                    if (PSTRB[2]) reg_wait_config[23:16] <= PWDATA[23:16];
                    if (PSTRB[3]) reg_wait_config[31:24] <= PWDATA[31:24];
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
            if (PADDR[1:0] != 2'b00 || word_addr > REG_WAIT_CONFIG) begin
                PSLVERR = 1'b1;
            end else begin
                case (word_addr)
                    REG_TIMER_LOAD:      PRDATA = reg_timer_load;
                    REG_TIMER_VAL:       PRDATA = reg_timer_val;
                    REG_TIMER_CTRL:      PRDATA = {reg_timer_ctrl[31:4], int_pending, reg_timer_ctrl[2:0]};
                    REG_PWM_CONFIG:      PRDATA = reg_pwm_config;
                    REG_TIMER_PRESCALER: PRDATA = reg_prescaler;
                    REG_WAIT_CONFIG:     PRDATA = reg_wait_config;
                    default: begin
                        PRDATA  = 32'h0000_0000;
                        PSLVERR = 1'b1;
                    end
                endcase
            end
        end
    end

endmodule
