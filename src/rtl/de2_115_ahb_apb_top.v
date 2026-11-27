// =============================================================================
// File: de2_115_ahb_apb_top.v
// Project: AMBA AHB-Lite to APB4 Bridge with 4 APB Slaves (Topic 10)
// Module: Physical FPGA Top-Level for Terasic DE2-115 Development Board
// Target Device: Altera Cyclone IV E EP4CE115F29C7
// Course: Digital System Design (DSD) - Fall 2026
// Authors: Chu Nguyen Phuoc Loc 
// =============================================================================

`timescale 1ns/1ps

module de2_115_ahb_apb_top (
    // 50 MHz Master Clock
    input  wire        CLOCK_50,

    // Push Buttons (Active-Low)
    input  wire [3:0]  KEY,

    // Slide Switches
    input  wire [17:0] SW,

    // Red LEDs
    output wire [17:0] LEDR,

    // Green LEDs
    output wire [8:0]  LEDG,

    // 8x 7-Segment Displays (Active-Low)
    output wire [6:0]  HEX0,
    output wire [6:0]  HEX1,
    output wire [6:0]  HEX2,
    output wire [6:0]  HEX3,
    output wire [6:0]  HEX4,
    output wire [6:0]  HEX5,
    output wire [6:0]  HEX6,
    output wire [6:0]  HEX7,

    // RS-232 UART Serial Port
    input  wire        UART_RXD,
    output wire        UART_TXD
);

    // -------------------------------------------------------------------------
    // Reset and Clock Conditioners
    // -------------------------------------------------------------------------
    wire clk = CLOCK_50;
    wire rst_n = KEY[0]; // Active-low master reset

    // -------------------------------------------------------------------------
    // Push Button Debouncers & Edge Detectors (KEY[1])
    // -------------------------------------------------------------------------
    reg [19:0] debounce_cnt;
    reg        key1_clean;
    reg        key1_sync1, key1_sync2, key1_clean_prev;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            debounce_cnt    <= 20'd0;
            key1_sync1      <= 1'b1;
            key1_sync2      <= 1'b1;
            key1_clean      <= 1'b1;
            key1_clean_prev <= 1'b1;
        end else begin
            key1_sync1 <= KEY[1];
            key1_sync2 <= key1_sync1;

            if (key1_sync2 != key1_clean) begin
                debounce_cnt <= debounce_cnt + 1'b1;
                if (debounce_cnt == 20'd1_000_000) begin // 20 ms debounce
                    key1_clean   <= key1_sync2;
                    debounce_cnt <= 20'd0;
                end
            end else begin
                debounce_cnt <= 20'd0;
            end

            key1_clean_prev <= key1_clean;
        end
    end

    // Trigger pulse on key press (falling edge because active-low)
    wire key1_pulse = (!key1_clean && key1_clean_prev);

    // -------------------------------------------------------------------------
    // 1 Hz Heartbeat LED (Confirms 50MHz oscillator is running)
    // -------------------------------------------------------------------------
    reg [25:0] heartbeat_cnt;
    reg        heartbeat_led;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            heartbeat_cnt <= 26'd0;
            heartbeat_led <= 1'b0;
        end else if (heartbeat_cnt >= 26'd24_999_999) begin
            heartbeat_cnt <= 26'd0;
            heartbeat_led <= ~heartbeat_led;
        end else begin
            heartbeat_cnt <= heartbeat_cnt + 1'b1;
        end
    end

    // -------------------------------------------------------------------------
    // AHB-Lite Master to Subsystem Interconnect Signals
    // -------------------------------------------------------------------------
    wire        hsel;
    wire [31:0] haddr;
    wire [1:0]  htrans;
    wire        hwrite;
    wire [2:0]  hsize;
    wire [2:0]  hburst;
    wire [31:0] hwdata;
    wire        hreadyout;
    wire        hresp;
    wire [31:0] hrdata;

    wire [31:0] last_read_data;
    wire [31:0] last_addr;
    wire        traffic_busy;

    // Peripheral Physical Signals
    wire [31:0] gpio_i = {14'd0, SW[17:0]};
    wire [31:0] gpio_o;
    wire [31:0] gpio_oe;
    wire        gpio_irq;

    wire [6:0]  s1_hex0, s1_hex1, s1_hex2, s1_hex3;
    wire [6:0]  s1_hex4, s1_hex5, s1_hex6, s1_hex7;

    wire        timer_irq;
    wire        pwm_out;

    wire        uart_irq;
    wire        subsystem_irq;

    // -------------------------------------------------------------------------
    // Synthesizable Master Traffic Generator Instance
    // -------------------------------------------------------------------------
    ahb_traffic_gen #(
        .ADDR_WIDTH(32),
        .DATA_WIDTH(32)
    ) u_master (
        .clk            (clk),
        .rst_n          (rst_n),

        .trigger_key    (key1_pulse),
        .mode_auto      (SW[17]),
        .cmd_write      (SW[16]),
        .slave_sel      (SW[15:12]),
        .reg_sel        (SW[11:8]),
        .data_in        (SW[7:0]),

        .HSEL           (hsel),
        .HADDR          (haddr),
        .HTRANS         (htrans),
        .HWRITE         (hwrite),
        .HSIZE          (hsize),
        .HBURST         (hburst),
        .HWDATA         (hwdata),
        .HREADYOUT      (hreadyout),
        .HRESP          (hresp),
        .HRDATA         (hrdata),

        .last_read_data (last_read_data),
        .last_addr      (last_addr),
        .busy           (traffic_busy)
    );

    // -------------------------------------------------------------------------
    // AHB-to-APB Subsystem Top-Level Instance (Bridge + 4 Slaves)
    // -------------------------------------------------------------------------
    ahb_apb_subsystem_top #(
        .ADDR_WIDTH(32),
        .DATA_WIDTH(32),
        .NUM_SLAVES(4)
    ) u_subsystem (
        .HCLK          (clk),
        .HRESETn       (rst_n),

        .HSEL          (hsel),
        .HADDR         (haddr),
        .HTRANS        (htrans),
        .HWRITE        (hwrite),
        .HSIZE         (hsize),
        .HBURST        (hburst),
        .HWDATA        (hwdata),
        .HREADY        (hreadyout),
        .HREADYOUT     (hreadyout),
        .HRESP         (hresp),
        .HRDATA        (hrdata),

        .gpio_i        (gpio_i),
        .gpio_o        (gpio_o),
        .gpio_oe       (gpio_oe),
        .gpio_irq      (gpio_irq),

        .hex0          (s1_hex0),
        .hex1          (s1_hex1),
        .hex2          (s1_hex2),
        .hex3          (s1_hex3),
        .hex4          (s1_hex4),
        .hex5          (s1_hex5),
        .hex6          (s1_hex6),
        .hex7          (s1_hex7),

        .timer_irq     (timer_irq),
        .pwm_out       (pwm_out),

        .uart_rxd      (UART_RXD),
        .uart_txd      (UART_TXD),
        .uart_irq      (uart_irq),

        .subsystem_irq (subsystem_irq)
    );

    // -------------------------------------------------------------------------
    // Physical Output Mappings to DE2-115
    // -------------------------------------------------------------------------
    // Red LEDs show GPIO outputs
    assign LEDR = gpio_o[17:0];

    // Green LEDs show system status and interrupts
    assign LEDG[0] = hreadyout;       // AHB Transfer Ready
    assign LEDG[1] = hresp;           // AHB Transfer Error Alert
    assign LEDG[2] = traffic_busy;    // Traffic Generator Active
    assign LEDG[3] = subsystem_irq;   // Combined Subsystem Interrupt
    assign LEDG[4] = gpio_irq;        // GPIO Interrupt
    assign LEDG[5] = timer_irq;       // Timer Interrupt
    assign LEDG[6] = uart_irq;        // UART Interrupt
    assign LEDG[7] = pwm_out;         // PWM Pulses (Variable Brightness LED)
    assign LEDG[8] = heartbeat_led;   // 1 Hz Clock Heartbeat

    // 7-Segment Displays: Driven by Slave 1 (apb_seg7)
    assign HEX0 = s1_hex0;
    assign HEX1 = s1_hex1;
    assign HEX2 = s1_hex2;
    assign HEX3 = s1_hex3;
    assign HEX4 = s1_hex4;
    assign HEX5 = s1_hex5;
    assign HEX6 = s1_hex6;
    assign HEX7 = s1_hex7;

endmodule
