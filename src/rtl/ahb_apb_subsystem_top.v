// =============================================================================
// File: ahb_apb_subsystem_top.v
// Project: AMBA AHB-Lite to APB4 Bridge with 4 APB Slaves (Topic 10)
// Module: Complete Subsystem Top-Level Integration
// Course: Digital System Design (DSD) - Fall 2026
// Authors: Chu Nguyen Phuoc Loc 
// =============================================================================

`timescale 1ns/1ps

module ahb_apb_subsystem_top #(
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
    // AHB-Lite Slave Interface (Connected to Master / CPU / BFM / Traffic Gen)
    // -------------------------------------------------------------------------
    input  wire                  HSEL,
    input  wire [ADDR_WIDTH-1:0] HADDR,
    input  wire [1:0]            HTRANS,     // 2'b00: IDLE, 2'b10: NONSEQ, 2'b11: SEQ
    input  wire                  HWRITE,
    input  wire [2:0]            HSIZE,      // 3'b000: Byte, 3'b001: Halfword, 3'b010: Word
    input  wire [2:0]            HBURST,
    input  wire [DATA_WIDTH-1:0] HWDATA,
    input  wire                  HREADY,     // Transfer ready input
    output wire                  HREADYOUT,  // Transfer ready output
    output wire                  HRESP,      // Transfer response (0=OKAY, 1=ERROR)
    output wire [DATA_WIDTH-1:0] HRDATA,

    // -------------------------------------------------------------------------
    // External Peripheral Physical Interfaces
    // -------------------------------------------------------------------------
    // Slave 0: GPIO
    input  wire [31:0]           gpio_i,
    output wire [31:0]           gpio_o,
    output wire [31:0]           gpio_oe,
    output wire                  gpio_irq,

    // Slave 1: 7-Segment Displays (Active-Low)
    output wire [6:0]            hex0,
    output wire [6:0]            hex1,
    output wire [6:0]            hex2,
    output wire [6:0]            hex3,
    output wire [6:0]            hex4,
    output wire [6:0]            hex5,
    output wire [6:0]            hex6,
    output wire [6:0]            hex7,

    // Slave 2: Timer & PWM
    output wire                  timer_irq,
    output wire                  pwm_out,

    // Slave 3: UART
    input  wire                  uart_rxd,
    output wire                  uart_txd,
    output wire                  uart_irq,

    // Subsystem Aggregated Interrupt
    output wire                  subsystem_irq
);

    // -------------------------------------------------------------------------
    // Internal APB Interconnect Signals
    // -------------------------------------------------------------------------
    wire                  PCLK;
    wire                  PRESETn;
    wire [ADDR_WIDTH-1:0] PADDR;
    wire [NUM_SLAVES-1:0] PSEL;
    wire                  PENABLE;
    wire                  PWRITE;
    wire [DATA_WIDTH-1:0] PWDATA;
    wire [3:0]            PSTRB;
    wire [2:0]            PPROT;

    // Slave 0 (GPIO) signals
    wire [DATA_WIDTH-1:0] s0_prdata;
    wire                  s0_pready;
    wire                  s0_pslverr;

    // Slave 1 (7-Segment) signals
    wire [DATA_WIDTH-1:0] s1_prdata;
    wire                  s1_pready;
    wire                  s1_pslverr;

    // Slave 2 (Timer) signals
    wire [DATA_WIDTH-1:0] s2_prdata;
    wire                  s2_pready;
    wire                  s2_pslverr;

    // Slave 3 (UART) signals
    wire [DATA_WIDTH-1:0] s3_prdata;
    wire                  s3_pready;
    wire                  s3_pslverr;

    // Multiplexed APB Feedback Signals to Bridge
    reg  [DATA_WIDTH-1:0] mux_prdata;
    reg                   mux_pready;
    reg                   mux_pslverr;

    // Combined Interrupt
    assign subsystem_irq = gpio_irq | timer_irq | uart_irq;

    // -------------------------------------------------------------------------
    // AHB-Lite to APB4 Bridge Instance
    // -------------------------------------------------------------------------
    ahb_to_apb_bridge #(
        .ADDR_WIDTH(ADDR_WIDTH),
        .DATA_WIDTH(DATA_WIDTH),
        .NUM_SLAVES(NUM_SLAVES)
    ) u_bridge (
        .HCLK      (HCLK),
        .HRESETn   (HRESETn),
        .HSEL      (HSEL),
        .HADDR     (HADDR),
        .HTRANS    (HTRANS),
        .HWRITE    (HWRITE),
        .HSIZE     (HSIZE),
        .HBURST    (HBURST),
        .HWDATA    (HWDATA),
        .HREADY    (HREADY),
        .HREADYOUT (HREADYOUT),
        .HRESP     (HRESP),
        .HRDATA    (HRDATA),

        .PCLK      (PCLK),
        .PRESETn   (PRESETn),
        .PADDR     (PADDR),
        .PSEL      (PSEL),
        .PENABLE   (PENABLE),
        .PWRITE    (PWRITE),
        .PWDATA    (PWDATA),
        .PSTRB     (PSTRB),
        .PPROT     (PPROT),

        .PRDATA    (mux_prdata),
        .PREADY    (mux_pready),
        .PSLVERR   (mux_pslverr)
    );

    // -------------------------------------------------------------------------
    // APB Slave 0: GPIO Controller (0x4000_0000 - 0x4000_0FFF)
    // -------------------------------------------------------------------------
    apb_gpio #(
        .DATA_WIDTH(DATA_WIDTH),
        .ADDR_WIDTH(12)
    ) u_apb_gpio (
        .PCLK     (PCLK),
        .PRESETn  (PRESETn),
        .PSEL     (PSEL[0]),
        .PENABLE  (PENABLE),
        .PWRITE   (PWRITE),
        .PADDR    (PADDR[11:0]),
        .PWDATA   (PWDATA),
        .PSTRB    (PSTRB),
        .PRDATA   (s0_prdata),
        .PREADY   (s0_pready),
        .PSLVERR  (s0_pslverr),

        .gpio_i   (gpio_i),
        .gpio_o   (gpio_o),
        .gpio_oe  (gpio_oe),
        .gpio_irq (gpio_irq)
    );

    // -------------------------------------------------------------------------
    // APB Slave 1: 7-Segment Controller (0x4000_1000 - 0x4000_1FFF)
    // -------------------------------------------------------------------------
    apb_seg7 #(
        .DATA_WIDTH(DATA_WIDTH),
        .ADDR_WIDTH(12)
    ) u_apb_seg7 (
        .PCLK    (PCLK),
        .PRESETn (PRESETn),
        .PSEL    (PSEL[1]),
        .PENABLE (PENABLE),
        .PWRITE  (PWRITE),
        .PADDR   (PADDR[11:0]),
        .PWDATA  (PWDATA),
        .PSTRB   (PSTRB),
        .PRDATA  (s1_prdata),
        .PREADY  (s1_pready),
        .PSLVERR (s1_pslverr),

        .hex0    (hex0),
        .hex1    (hex1),
        .hex2    (hex2),
        .hex3    (hex3),
        .hex4    (hex4),
        .hex5    (hex5),
        .hex6    (hex6),
        .hex7    (hex7)
    );

    // -------------------------------------------------------------------------
    // APB Slave 2: Programmable Timer & PWM (0x4000_2000 - 0x4000_2FFF)
    // -------------------------------------------------------------------------
    apb_timer #(
        .DATA_WIDTH(DATA_WIDTH),
        .ADDR_WIDTH(12)
    ) u_apb_timer (
        .PCLK      (PCLK),
        .PRESETn   (PRESETn),
        .PSEL      (PSEL[2]),
        .PENABLE   (PENABLE),
        .PWRITE    (PWRITE),
        .PADDR     (PADDR[11:0]),
        .PWDATA    (PWDATA),
        .PSTRB     (PSTRB),
        .PRDATA    (s2_prdata),
        .PREADY    (s2_pready),
        .PSLVERR   (s2_pslverr),

        .timer_irq (timer_irq),
        .pwm_out   (pwm_out)
    );

    // -------------------------------------------------------------------------
    // APB Slave 3: Full-Duplex UART Controller (0x4000_3000 - 0x4000_3FFF)
    // -------------------------------------------------------------------------
    apb_uart #(
        .DATA_WIDTH(DATA_WIDTH),
        .ADDR_WIDTH(12),
        .FIFO_DEPTH(16)
    ) u_apb_uart (
        .PCLK     (PCLK),
        .PRESETn  (PRESETn),
        .PSEL     (PSEL[3]),
        .PENABLE  (PENABLE),
        .PWRITE   (PWRITE),
        .PADDR    (PADDR[11:0]),
        .PWDATA   (PWDATA),
        .PSTRB    (PSTRB),
        .PRDATA   (s3_prdata),
        .PREADY   (s3_pready),
        .PSLVERR  (s3_pslverr),

        .uart_rxd (uart_rxd),
        .uart_txd (uart_txd),
        .uart_irq (uart_irq)
    );

    // -------------------------------------------------------------------------
    // APB Slave Response Multiplexer
    // -------------------------------------------------------------------------
    always @(*) begin
        case (PSEL)
            4'b0001: begin
                mux_prdata  = s0_prdata;
                mux_pready  = s0_pready;
                mux_pslverr = s0_pslverr;
            end

            4'b0010: begin
                mux_prdata  = s1_prdata;
                mux_pready  = s1_pready;
                mux_pslverr = s1_pslverr;
            end

            4'b0100: begin
                mux_prdata  = s2_prdata;
                mux_pready  = s2_pready;
                mux_pslverr = s2_pslverr;
            end

            4'b1000: begin
                mux_prdata  = s3_prdata;
                mux_pready  = s3_pready;
                mux_pslverr = s3_pslverr;
            end

            default: begin
                mux_prdata  = {DATA_WIDTH{1'b0}};
                mux_pready  = 1'b1;
                mux_pslverr = 1'b0;
            end
        endcase
    end

endmodule
