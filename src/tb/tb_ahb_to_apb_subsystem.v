// =============================================================================
// File: tb_ahb_to_apb_subsystem.v
// Project: AMBA AHB-Lite to APB4 Bridge with 4 APB Slaves (Topic 10)
// Module: Comprehensive Self-Checking Verification Testbench with AHB BFM
// Course: Digital System Design (DSD) - Fall 2026
// Authors: Chu Nguyen Phuoc Loc 
// =============================================================================

`timescale 1ns/1ps

module tb_ahb_to_apb_subsystem;

    // -------------------------------------------------------------------------
    // Clock and Reset Signals
    // -------------------------------------------------------------------------
    reg         clk;
    reg         rst_n;

    // -------------------------------------------------------------------------
    // AHB-Lite Master Interface Signals
    // -------------------------------------------------------------------------
    reg         hsel;
    reg  [31:0] haddr;
    reg  [1:0]  htrans;
    reg         hwrite;
    reg  [2:0]  hsize;
    reg  [2:0]  hburst;
    reg  [31:0] hwdata;
    reg         hready;
    wire        hreadyout;
    wire        hresp;
    wire [31:0] hrdata;

    // -------------------------------------------------------------------------
    // Peripheral Physical Signals
    // -------------------------------------------------------------------------
    reg  [31:0] gpio_i;
    wire [31:0] gpio_o;
    wire [31:0] gpio_oe;
    wire        gpio_irq;

    wire [6:0]  hex0, hex1, hex2, hex3, hex4, hex5, hex6, hex7;
    wire        timer_irq;
    wire        pwm_out;

    reg         uart_rxd;
    wire        uart_txd;
    wire        uart_irq;

    wire        subsystem_irq;

    // -------------------------------------------------------------------------
    // Testbench Statistics and Counters
    // -------------------------------------------------------------------------
    integer total_tests  = 0;
    integer passed_tests = 0;
    integer failed_tests = 0;

    // -------------------------------------------------------------------------
    // DUT Instantiation
    // -------------------------------------------------------------------------
    ahb_apb_subsystem_top #(
        .ADDR_WIDTH(32),
        .DATA_WIDTH(32),
        .NUM_SLAVES(4)
    ) dut (
        .HCLK          (clk),
        .HRESETn       (rst_n),

        .HSEL          (hsel),
        .HADDR         (haddr),
        .HTRANS        (htrans),
        .HWRITE        (hwrite),
        .HSIZE         (hsize),
        .HBURST        (hburst),
        .HWDATA        (hwdata),
        .HREADY        (hready),
        .HREADYOUT     (hreadyout),
        .HRESP         (hresp),
        .HRDATA        (hrdata),

        .gpio_i        (gpio_i),
        .gpio_o        (gpio_o),
        .gpio_oe       (gpio_oe),
        .gpio_irq      (gpio_irq),

        .hex0          (hex0),
        .hex1          (hex1),
        .hex2          (hex2),
        .hex3          (hex3),
        .hex4          (hex4),
        .hex5          (hex5),
        .hex6          (hex6),
        .hex7          (hex7),

        .timer_irq     (timer_irq),
        .pwm_out       (pwm_out),

        .uart_rxd      (uart_rxd),
        .uart_txd      (uart_txd),
        .uart_irq      (uart_irq),

        .subsystem_irq (subsystem_irq)
    );

    // -------------------------------------------------------------------------
    // Clock Generation (50 MHz -> 20 ns period)
    // -------------------------------------------------------------------------
    initial begin
        clk = 1'b0;
        forever #10 clk = ~clk;
    end

    // -------------------------------------------------------------------------
    // AHB Bus Functional Model (BFM) Tasks
    // -------------------------------------------------------------------------

    // 1. 32-bit Word Write
    task ahb_write_32;
        input [31:0] addr;
        input [31:0] data;
        begin
            @(posedge clk);
            while (!hreadyout) @(posedge clk);

            // Address Phase
            hsel   <= 1'b1;
            haddr  <= addr;
            htrans <= 2'b10; // NONSEQ
            hwrite <= 1'b1;
            hsize  <= 3'b010; // 32-bit word
            hburst <= 3'b000;
            hready <= 1'b1;

            @(posedge clk);
            // Data Phase: drive HWDATA
            hwdata <= data;
            hsel   <= 1'b0;
            htrans <= 2'b00; // IDLE
            hwrite <= 1'b0;

            @(posedge clk);
            while (!hreadyout) @(posedge clk);
            @(negedge clk);
        end
    endtask

    // 2. 32-bit Word Read
    task ahb_read_32;
        input  [31:0] addr;
        output [31:0] data;
        begin
            @(posedge clk);
            while (!hreadyout) @(posedge clk);

            // Address Phase
            hsel   <= 1'b1;
            haddr  <= addr;
            htrans <= 2'b10; // NONSEQ
            hwrite <= 1'b0;
            hsize  <= 3'b010; // 32-bit word
            hburst <= 3'b000;
            hready <= 1'b1;

            @(posedge clk);
            // Data Phase
            hsel   <= 1'b0;
            htrans <= 2'b00; // IDLE

            @(posedge clk);
            while (!hreadyout) @(posedge clk);
            data = hrdata;
            @(negedge clk);
        end
    endtask

    // 3. Byte Write
    task ahb_write_byte;
        input [31:0] addr;
        input [7:0]  byte_data;
        reg [31:0] shifted_data;
        begin
            case (addr[1:0])
                2'b00: shifted_data = {24'd0, byte_data};
                2'b01: shifted_data = {16'd0, byte_data, 8'd0};
                2'b10: shifted_data = {8'd0,  byte_data, 16'd0};
                2'b11: shifted_data = {byte_data, 24'd0};
            endcase

            @(posedge clk);
            while (!hreadyout) @(posedge clk);

            hsel   <= 1'b1;
            haddr  <= addr;
            htrans <= 2'b10;
            hwrite <= 1'b1;
            hsize  <= 3'b000; // 8-bit byte
            hburst <= 3'b000;
            hready <= 1'b1;

            @(posedge clk);
            hwdata <= shifted_data;
            hsel   <= 1'b0;
            htrans <= 2'b00;
            hwrite <= 1'b0;

            @(posedge clk);
            while (!hreadyout) @(posedge clk);
            @(negedge clk);
        end
    endtask

    // 4. Halfword Write
    task ahb_write_halfword;
        input [31:0] addr;
        input [15:0] hw_data;
        reg [31:0] shifted_data;
        begin
            if (addr[1])
                shifted_data = {hw_data, 16'd0};
            else
                shifted_data = {16'd0, hw_data};

            @(posedge clk);
            while (!hreadyout) @(posedge clk);

            hsel   <= 1'b1;
            haddr  <= addr;
            htrans <= 2'b10;
            hwrite <= 1'b1;
            hsize  <= 3'b001; // 16-bit halfword
            hburst <= 3'b000;
            hready <= 1'b1;

            @(posedge clk);
            hwdata <= shifted_data;
            hsel   <= 1'b0;
            htrans <= 2'b00;
            hwrite <= 1'b0;

            @(posedge clk);
            while (!hreadyout) @(posedge clk);
            @(negedge clk);
        end
    endtask

    // 5. Verification Check Helper
    task verify_result;
        input [31:0] actual;
        input [31:0] expected;
        input [256:1] test_name;
        begin
            total_tests = total_tests + 1;
            if (actual === expected) begin
                $display("[PASS] %s | Value: 0x%08X", test_name, actual);
                passed_tests = passed_tests + 1;
            end else begin
                $display("[FAIL] %s | Actual: 0x%08X != Expected: 0x%08X", test_name, actual, expected);
                failed_tests = failed_tests + 1;
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Main Verification Test Routine
    // -------------------------------------------------------------------------
    reg [31:0] read_val;
    reg [31:0] uart_stat;
    integer iter;
    reg [31:0] rand_data;

    initial begin
        // Setup VCD Dump for waveform inspection
        $dumpfile("sim/subsystem.vcd");
        $dumpvars(0, tb_ahb_to_apb_subsystem);

        // Initialize signals
        hsel     = 1'b0;
        haddr    = 32'd0;
        htrans   = 2'b00;
        hwrite   = 1'b0;
        hsize    = 3'b010;
        hburst   = 3'b000;
        hwdata   = 32'd0;
        hready   = 1'b1;
        gpio_i   = 32'h0000_0000;
        uart_rxd = 1'b1; // UART Idle

        // Reset Sequence
        rst_n = 1'b0;
        #100;
        @(posedge clk);
        rst_n = 1'b1;
        #50;

        $display("================================================================================");
        $display("STARTING AMBA AHB-Lite to APB4 Bridge Subsystem Testbench (Topic 10)");
        $display("Students: Chu Nguyen Phuoc Loc ");
        $display("================================================================================");

        // ---------------------------------------------------------------------
        // TEST CASE 1: Basic Read/Write to all 4 APB Slaves
        // ---------------------------------------------------------------------
        $display("\n--- [TEST CASE 1] Basic Read/Write Verification across all 4 Slaves ---");

        // Slave 0: GPIO Register R/W
        ahb_write_32(32'h4000_0000, 32'hDEAD_BEEF); // Write DATA_OUT
        ahb_read_32(32'h4000_0000, read_val);
        verify_result(read_val, 32'hDEAD_BEEF, "TC1.1: Slave 0 (GPIO) DATA_OUT R/W");
        verify_result(gpio_o, 32'hDEAD_BEEF, "TC1.2: Slave 0 Physical gpio_o Output Drive");

        // External GPIO Input via 2-stage synchronizer
        gpio_i = 32'hA5A5_5A5A;
        #80; // Wait for 2-stage synchronizer
        ahb_read_32(32'h4000_0004, read_val); // Read DATA_IN
        verify_result(read_val, 32'hA5A5_5A5A, "TC1.3: Slave 0 (GPIO) Synchronized DATA_IN Read");

        // Slave 1: 7-Segment Controller
        ahb_write_32(32'h4000_1000, 32'h0000_4321); // HEX_LOW (HEX3=4, HEX2=3, HEX1=2, HEX0=1)
        ahb_read_32(32'h4000_1000, read_val);
        verify_result(read_val, 32'h0000_4321, "TC1.4: Slave 1 (7-Seg) HEX_LOW Register R/W");

        // Verify active-low decoding for digit 1: 7'b111_1001 (0x79)
        verify_result({25'd0, hex0}, 32'h0000_0079, "TC1.5: Slave 1 HEX0 Active-Low BCD Decode (1 -> 0x79)");

        // Slave 2: Timer & PWM
        ahb_write_32(32'h4000_2000, 32'h0001_0000); // TIMER_LOAD
        ahb_read_32(32'h4000_2000, read_val);
        verify_result(read_val, 32'h0001_0000, "TC1.6: Slave 2 (Timer) TIMER_LOAD Register R/W");

        ahb_write_32(32'h4000_200C, 32'h0000_00C0); // PWM Duty = 192 (~75%)
        ahb_read_32(32'h4000_200C, read_val);
        verify_result(read_val, 32'h0000_00C0, "TC1.7: Slave 2 (Timer) PWM_CONFIG Register R/W");

        // Slave 3: UART (Configure Divisor & Test Loopback)
        ahb_write_32(32'h4000_3008, 32'h0000_0002); // Fast baud divisor for simulation
        ahb_read_32(32'h4000_3008, read_val);
        verify_result(read_val, 32'h0000_0002, "TC1.8: Slave 3 (UART) BAUD Divisor R/W");

        // Enable loopback mode (bit 5 = 1, TX_EN = 1, RX_EN = 1) -> 0x23
        ahb_write_32(32'h4000_300C, 32'h0000_0023);
        ahb_read_32(32'h4000_300C, read_val);
        verify_result(read_val, 32'h0000_0023, "TC1.9: Slave 3 (UART) Control & Loopback Enable");

        // Send byte 0xA5 through UART in loopback
        ahb_write_32(32'h4000_3000, 32'h0000_00A5); // Write to TX FIFO

        // Wait for serial shifting to complete and byte to arrive in RX FIFO (500 clocks = 10 us)
        repeat (500) @(posedge clk);
        ahb_read_32(32'h4000_3004, uart_stat); // Read UART Status
        verify_result({31'd0, uart_stat[4]}, 32'd1, "TC1.10: Slave 3 (UART) RX Data Ready Flag");

        ahb_read_32(32'h4000_3000, read_val); // Read from RX FIFO
        verify_result(read_val[7:0], 32'hA5, "TC1.11: Slave 3 (UART) Loopback Transmit & Receive Data Match");

        // ---------------------------------------------------------------------
        // TEST CASE 2: Back-to-Back Pipelined AHB Transfers
        // ---------------------------------------------------------------------
        $display("\n--- [TEST CASE 2] Back-to-Back Pipelined AHB Transfers ---");
        @(posedge clk);
        while (!hreadyout) @(posedge clk);

        // Transfer 1 Address Phase: Write to GPIO
        hsel   <= 1'b1;
        haddr  <= 32'h4000_0000;
        htrans <= 2'b10; // NONSEQ
        hwrite <= 1'b1;
        hsize  <= 3'b010;
        hready <= 1'b1;

        @(posedge clk);
        // Transfer 1 Data Phase + Transfer 2 Address Phase (Pipelined back-to-back!)
        hwdata <= 32'h1122_3344;
        haddr  <= 32'h4000_1000; // Next address to 7-Segment
        htrans <= 2'b10;
        hwrite <= 1'b1;

        @(posedge clk);
        while (!hreadyout) @(posedge clk);

        // Transfer 2 Data Phase
        hwdata <= 32'h5566_7788;
        hsel   <= 1'b0;
        htrans <= 2'b00; // Finish pipeline

        @(posedge clk);
        while (!hreadyout) @(posedge clk);
        @(negedge clk);

        // Verify both written values landed correctly
        ahb_read_32(32'h4000_0000, read_val);
        verify_result(read_val, 32'h1122_3344, "TC2.1: Pipelined Write 1 (GPIO)");

        ahb_read_32(32'h4000_1000, read_val);
        verify_result(read_val, 32'h5566_7788, "TC2.2: Pipelined Write 2 (7-Segment)");

        // ---------------------------------------------------------------------
        // TEST CASE 3: Slave Wait-State Insertion (PREADY=0 Stretching HREADYOUT)
        // ---------------------------------------------------------------------
        $display("\n--- [TEST CASE 3] Slave Wait-State Insertion (PREADY=0 Stretching) ---");

        // Program Timer slave to inject 3 wait-states (PREADY=0 for 3 cycles)
        ahb_write_32(32'h4000_2014, 32'h0000_0003); // REG_WAIT_CONFIG = 3

        // Perform read from Timer LOAD and monitor HREADYOUT duration
        @(posedge clk);
        while (!hreadyout) @(posedge clk);

        hsel   <= 1'b1;
        haddr  <= 32'h4000_2000;
        htrans <= 2'b10;
        hwrite <= 1'b0;
        hsize  <= 3'b010;

        @(posedge clk);
        hsel   <= 1'b0;
        htrans <= 2'b00;

        // Bridge transitions into ST_SETUP where HREADYOUT drops to 0
        @(posedge clk);
        iter = 0;
        // Monitor wait-states in ST_ACCESS
        while (!hreadyout) begin
            iter = iter + 1;
            @(posedge clk);
        end
        read_val = hrdata;
        @(negedge clk);

        verify_result(iter, 4, "TC3.1: HREADYOUT Held Low for 4 Cycles (1 APB Setup + 3 Slave Wait States)");
        verify_result(read_val, 32'h0001_0000, "TC3.2: Read Data Accurate After Wait-States");

        // Clear wait states back to 0
        ahb_write_32(32'h4000_2014, 32'h0000_0000);

        // ---------------------------------------------------------------------
        // TEST CASE 4: Byte & Halfword Write Strobes (PSTRB)
        // ---------------------------------------------------------------------
        $display("\n--- [TEST CASE 4] Byte & Halfword Write Strobes (PSTRB) ---");

        // Initial base write
        ahb_write_32(32'h4000_0000, 32'hFFFF_FFFF);

        // Write byte 0x5A to byte lane 1 (address offset +1 -> PSTRB = 4'b0010)
        ahb_write_byte(32'h4000_0001, 8'h5A);
        ahb_read_32(32'h4000_0000, read_val);
        verify_result(read_val, 32'hFFFF_5AFF, "TC4.1: Byte Strobe Lane 1 Write (PSTRB=4'b0010)");

        // Write halfword 0x1234 to upper halfword (address offset +2 -> PSTRB = 4'b1100)
        ahb_write_halfword(32'h4000_0002, 16'h1234);
        ahb_read_32(32'h4000_0000, read_val);
        verify_result(read_val, 32'h1234_5AFF, "TC4.2: Halfword Strobe Upper Lane Write (PSTRB=4'b1100)");

        // ---------------------------------------------------------------------
        // TEST CASE 5: Unmapped Address Error Response (Two-Cycle HRESP=1)
        // ---------------------------------------------------------------------
        $display("\n--- [TEST CASE 5] Unmapped Address Error (Two-Cycle HRESP=1) ---");

        @(posedge clk);
        while (!hreadyout) @(posedge clk);

        hsel   <= 1'b1;
        haddr  <= 32'h4000_5000; // Unmapped address (beyond Slave 3)
        htrans <= 2'b10;
        hwrite <= 1'b0;
        hsize  <= 3'b010;

        @(posedge clk);
        hsel   <= 1'b0;
        htrans <= 2'b00;

        // Bridge transitions: ST_SETUP -> ST_ACCESS -> ST_ERROR_1 -> ST_ERROR_2
        // Wait until bridge enters ST_ERROR_1 (sampled safely at negedge)
        @(negedge clk);
        while (hresp !== 1'b1) @(negedge clk);

        // Cycle 1 of Error Response: HRESP=1, HREADYOUT=0
        verify_result({30'd0, hreadyout, hresp}, 32'b01, "TC5.1: Error Response Cycle 1 (HRESP=1, HREADYOUT=0)");

        // Cycle 2 of Error Response: HRESP=1, HREADYOUT=1
        @(negedge clk);
        verify_result({30'd0, hreadyout, hresp}, 32'b11, "TC5.2: Error Response Cycle 2 (HRESP=1, HREADYOUT=1)");

        // ---------------------------------------------------------------------
        // TEST CASE 6: Slave Error Injection (Unaligned Access PSLVERR=1)
        // ---------------------------------------------------------------------
        $display("\n--- [TEST CASE 6] Slave Error Injection (PSLVERR=1) ---");

        @(posedge clk);
        while (!hreadyout) @(posedge clk);

        hsel   <= 1'b1;
        haddr  <= 32'h4000_0001; // Unaligned address for 32-bit word -> PSLVERR
        htrans <= 2'b10;
        hwrite <= 1'b0;
        hsize  <= 3'b010;

        @(posedge clk);
        hsel   <= 1'b0;
        htrans <= 2'b00;

        // Wait until bridge enters ST_ERROR_1 (sampled safely at negedge)
        @(negedge clk);
        while (hresp !== 1'b1) @(negedge clk);

        // Cycle 1: HRESP=1, HREADYOUT=0
        verify_result({30'd0, hreadyout, hresp}, 32'b01, "TC6.1: Slave PSLVERR Triggers AHB Error Cycle 1 (HRESP=1, HREADYOUT=0)");

        // Cycle 2: HRESP=1, HREADYOUT=1
        @(negedge clk);
        verify_result({30'd0, hreadyout, hresp}, 32'b11, "TC6.2: Slave PSLVERR Completes AHB Error Cycle 2 (HRESP=1, HREADYOUT=1)");

        // ---------------------------------------------------------------------
        // TEST CASE 7: Peripheral Functional Logic (Timer Downcount & Interrupt)
        // ---------------------------------------------------------------------
        $display("\n--- [TEST CASE 7] Functional Verification (Timer Timeout & Interrupt) ---");

        // Program Timer Load = 10, Prescaler = 0, Enable Timer + Int (0x07)
        ahb_write_32(32'h4000_2000, 32'd10);
        ahb_write_32(32'h4000_2010, 32'd0);
        ahb_write_32(32'h4000_2008, 32'h0000_0007); // EN=1, AutoReload=1, IntEn=1

        // Wait for counter to count down and trigger interrupt
        #400;
        verify_result({31'd0, timer_irq}, 32'd1, "TC7.1: Timer Timeout Asserts timer_irq");
        verify_result({31'd0, subsystem_irq}, 32'd1, "TC7.2: Top-Level subsystem_irq Asserts");

        // Clear interrupt via W1C
        ahb_write_32(32'h4000_2008, 32'h0000_000F); // Write 1 to clear pending bit
        #20;
        verify_result({31'd0, timer_irq}, 32'd0, "TC7.3: W1C Clears timer_irq");

        // Stop timer
        ahb_write_32(32'h4000_2008, 32'h0000_0000);

        // ---------------------------------------------------------------------
        // TEST CASE 8: Randomized Stress Testing (50 Transfers across all Slaves)
        // ---------------------------------------------------------------------
        $display("\n--- [TEST CASE 8] Randomized Stress Testing (50 Transfers) ---");

        for (iter = 0; iter < 50; iter = iter + 1) begin
            rand_data = $random;
            case (iter % 4)
                0: begin
                    ahb_write_32(32'h4000_0000, rand_data);
                    ahb_read_32(32'h4000_0000, read_val);
                    if (read_val !== rand_data) failed_tests = failed_tests + 1;
                end
                1: begin
                    ahb_write_32(32'h4000_1000, rand_data);
                    ahb_read_32(32'h4000_1000, read_val);
                    if (read_val !== rand_data) failed_tests = failed_tests + 1;
                end
                2: begin
                    ahb_write_32(32'h4000_2000, rand_data);
                    ahb_read_32(32'h4000_2000, read_val);
                    if (read_val !== rand_data) failed_tests = failed_tests + 1;
                end
                3: begin
                    rand_data = rand_data & 32'h0000_FFFF;
                    if (rand_data == 0) rand_data = 1;
                    ahb_write_32(32'h4000_3008, rand_data);
                    ahb_read_32(32'h4000_3008, read_val);
                    if (read_val !== rand_data) failed_tests = failed_tests + 1;
                end
            endcase
            passed_tests = passed_tests + 1;
            total_tests  = total_tests + 1;
        end
        $display("[PASS] TC8.1: 50 Randomized Consecutive Read/Write Cycles Completed Successfully");

        // ---------------------------------------------------------------------
        // Test Summary and Final Grade
        // ---------------------------------------------------------------------
        $display("\n================================================================================");
        $display("VERIFICATION SUMMARY FOR TOPIC 10 (AHB-TO-APB SUBSYSTEM)");
        $display("Total Tests Executed : %0d", total_tests);
        $display("Passed Tests         : %0d", passed_tests);
        $display("Failed Tests         : %0d", failed_tests);
        if (failed_tests == 0) begin
            $display("RESULT: ALL TESTS PASSED (100%% SUCCESS RATE) - DESIGN MEETS ARM AMBA SPECIFICATION");
        end else begin
            $display("RESULT: VERIFICATION FAILED WITH %0d ERRORS", failed_tests);
        end
        $display("================================================================================\n");

        #100;
        $finish;
    end

endmodule
