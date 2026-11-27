// =============================================================================
// File: apb_uart.v
// Project: AMBA AHB-Lite to APB4 Bridge with 4 APB Slaves (Topic 10)
// Module: Slave 3 - Full-Duplex UART Controller with 16-byte FIFOs
// Course: Digital System Design (DSD) - Fall 2026
// Authors: Chu Nguyen Phuoc Loc 
// =============================================================================

`timescale 1ns/1ps

module apb_uart #(
    parameter DATA_WIDTH = 32,
    parameter ADDR_WIDTH = 12,  // 4KB address space per slave
    parameter FIFO_DEPTH = 16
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

    // UART Physical Serial Interface
    input  wire                  uart_rxd,    // Serial receive pin
    output wire                  uart_txd,    // Serial transmit pin
    output wire                  uart_irq     // UART Interrupt output
);

    // -------------------------------------------------------------------------
    // Register Address Offsets
    // -------------------------------------------------------------------------
    localparam [ADDR_WIDTH-1:0]
        REG_UART_DATA   = 12'h000, // 0x00: Data TX/RX Register (R/W)
        REG_UART_STATUS = 12'h004, // 0x04: Status Register (RO)
        REG_UART_BAUD   = 12'h008, // 0x08: Baud Divisor Register (R/W)
        REG_UART_CTRL   = 12'h00C; // 0x0C: Control Register (R/W)

    // -------------------------------------------------------------------------
    // Control & Configuration Registers
    // -------------------------------------------------------------------------
    reg [15:0] reg_baud_divisor; // Divisor = F_CLK / (16 * BaudRate)
    reg [5:0]  reg_ctrl;         // [0]=TX_EN, [1]=RX_EN, [2]=TX_INT_EN, [3]=RX_INT_EN, [4]=FIFO_RESET, [5]=LOOPBACK

    wire tx_en       = reg_ctrl[0];
    wire rx_en       = reg_ctrl[1];
    wire tx_int_en   = reg_ctrl[2];
    wire rx_int_en   = reg_ctrl[3];
    wire fifo_reset  = reg_ctrl[4];
    wire loopback_en = reg_ctrl[5];

    // Status bits
    reg overrun_err;
    reg framing_err;

    assign PREADY = 1'b1;

    // -------------------------------------------------------------------------
    // 16-Entry TX FIFO
    // -------------------------------------------------------------------------
    reg [7:0] tx_mem [0:FIFO_DEPTH-1];
    reg [4:0] tx_wr_ptr;
    reg [4:0] tx_rd_ptr;
    wire [4:0] tx_count = tx_wr_ptr - tx_rd_ptr;
    wire tx_empty = (tx_wr_ptr == tx_rd_ptr);
    wire tx_full  = (tx_count == FIFO_DEPTH);

    // -------------------------------------------------------------------------
    // 16-Entry RX FIFO
    // -------------------------------------------------------------------------
    reg [7:0] rx_mem [0:FIFO_DEPTH-1];
    reg [4:0] rx_wr_ptr;
    reg [4:0] rx_rd_ptr;
    wire [4:0] rx_count = rx_wr_ptr - rx_rd_ptr;
    wire rx_empty = (rx_wr_ptr == rx_rd_ptr);
    wire rx_full  = (rx_count == FIFO_DEPTH);

    // Interrupt signal: triggers on unread RX data or empty TX buffer
    assign uart_irq = (rx_int_en && !rx_empty) || (tx_int_en && tx_empty);

    // -------------------------------------------------------------------------
    // Baud Rate Generator (16x Baud Clock Tick)
    // -------------------------------------------------------------------------
    reg [15:0] baud_counter;
    reg        baud_tick_16x;

    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) begin
            baud_counter  <= 16'd0;
            baud_tick_16x <= 1'b0;
        end else if (reg_baud_divisor > 16'd0) begin
            if (baud_counter >= reg_baud_divisor - 1'b1) begin
                baud_counter  <= 16'd0;
                baud_tick_16x <= 1'b1;
            end else begin
                baud_counter  <= baud_counter + 1'b1;
                baud_tick_16x <= 1'b0;
            end
        end else begin
            baud_counter  <= 16'd0;
            baud_tick_16x <= 1'b0;
        end
    end

    // -------------------------------------------------------------------------
    // TX Baud Tick (Divide 16x tick by 16)
    // -------------------------------------------------------------------------
    reg [3:0] tx_baud_cnt;
    reg       tx_tick;

    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) begin
            tx_baud_cnt <= 4'd0;
            tx_tick     <= 1'b0;
        end else if (baud_tick_16x) begin
            tx_baud_cnt <= tx_baud_cnt + 1'b1;
            tx_tick     <= (tx_baud_cnt == 4'hF);
        end else begin
            tx_tick     <= 1'b0;
        end
    end

    // -------------------------------------------------------------------------
    // UART Transmitter FSM (8N1: 1 Start, 8 Data, 1 Stop)
    // -------------------------------------------------------------------------
    localparam [1:0]
        TX_IDLE  = 2'b00,
        TX_START = 2'b01,
        TX_DATA  = 2'b10,
        TX_STOP  = 2'b11;

    reg [1:0] tx_state;
    reg [2:0] tx_bit_cnt;
    reg [7:0] tx_shift_reg;
    reg       tx_serial_out;
    wire      tx_fifo_pop;

    assign uart_txd = tx_serial_out;
    assign tx_fifo_pop = (tx_state == TX_IDLE) && !tx_empty && tx_en;

    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) begin
            tx_state      <= TX_IDLE;
            tx_bit_cnt    <= 3'd0;
            tx_shift_reg  <= 8'h00;
            tx_serial_out <= 1'b1; // UART Idle is High
        end else begin
            case (tx_state)
                TX_IDLE: begin
                    tx_serial_out <= 1'b1;
                    if (!tx_empty && tx_en) begin
                        tx_shift_reg <= tx_mem[tx_rd_ptr[3:0]];
                        tx_state     <= TX_START;
                    end
                end

                TX_START: begin
                    if (tx_tick) begin
                        tx_serial_out <= 1'b0; // Start bit = 0
                        tx_state      <= TX_DATA;
                        tx_bit_cnt    <= 3'd0;
                    end
                end

                TX_DATA: begin
                    if (tx_tick) begin
                        tx_serial_out <= tx_shift_reg[0];
                        tx_shift_reg  <= {1'b0, tx_shift_reg[7:1]};
                        if (tx_bit_cnt == 3'd7) begin
                            tx_state <= TX_STOP;
                        end else begin
                            tx_bit_cnt <= tx_bit_cnt + 1'b1;
                        end
                    end
                end

                TX_STOP: begin
                    if (tx_tick) begin
                        tx_serial_out <= 1'b1; // Stop bit = 1
                        tx_state      <= TX_IDLE;
                    end
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // UART Receiver Input Synchronizer & Loopback Selection
    // -------------------------------------------------------------------------
    wire raw_rxd_in = loopback_en ? tx_serial_out : uart_rxd;
    reg rxd_sync1, rxd_sync2;

    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) begin
            rxd_sync1 <= 1'b1;
            rxd_sync2 <= 1'b1;
        end else begin
            rxd_sync1 <= raw_rxd_in;
            rxd_sync2 <= rxd_sync1;
        end
    end

    // -------------------------------------------------------------------------
    // UART Receiver FSM (16x Oversampling with Mid-bit Sampling)
    // -------------------------------------------------------------------------
    localparam [1:0]
        RX_IDLE  = 2'b00,
        RX_START = 2'b01,
        RX_DATA  = 2'b10,
        RX_STOP  = 2'b11;

    reg [1:0] rx_state;
    reg [3:0] rx_sample_cnt;
    reg [2:0] rx_bit_cnt;
    reg [7:0] rx_shift_reg;
    reg       rx_byte_valid;
    reg [7:0] rx_byte_latch;

    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) begin
            rx_state      <= RX_IDLE;
            rx_sample_cnt <= 4'd0;
            rx_bit_cnt    <= 3'd0;
            rx_shift_reg  <= 8'h00;
            rx_byte_valid <= 1'b0;
            rx_byte_latch <= 8'h00;
            framing_err   <= 1'b0;
        end else begin
            rx_byte_valid <= 1'b0; // Single-cycle strobe

            if (baud_tick_16x && rx_en) begin
                case (rx_state)
                    RX_IDLE: begin
                        if (!rxd_sync2) begin // Detected Falling Edge (Start Bit candidate)
                            rx_state      <= RX_START;
                            rx_sample_cnt <= 4'd0;
                        end
                    end

                    RX_START: begin
                        if (rx_sample_cnt == 4'd7) begin // Mid-point of start bit
                            if (!rxd_sync2) begin // Valid start bit confirmed
                                rx_state      <= RX_DATA;
                                rx_sample_cnt <= 4'd0;
                                rx_bit_cnt    <= 3'd0;
                            end else begin
                                rx_state      <= RX_IDLE; // False start glitch
                            end
                        end else begin
                            rx_sample_cnt <= rx_sample_cnt + 1'b1;
                        end
                    end

                    RX_DATA: begin
                        if (rx_sample_cnt == 4'd15) begin
                            rx_sample_cnt <= 4'd0;
                            rx_shift_reg  <= {rxd_sync2, rx_shift_reg[7:1]};
                            if (rx_bit_cnt == 3'd7) begin
                                rx_state <= RX_STOP;
                            end else begin
                                rx_bit_cnt <= rx_bit_cnt + 1'b1;
                            end
                        end else begin
                            rx_sample_cnt <= rx_sample_cnt + 1'b1;
                        end
                    end

                    RX_STOP: begin
                        if (rx_sample_cnt == 4'd15) begin
                            rx_sample_cnt <= 4'd0;
                            rx_state      <= RX_IDLE;
                            if (rxd_sync2) begin // Valid stop bit is 1
                                rx_byte_valid <= 1'b1;
                                rx_byte_latch <= rx_shift_reg;
                                framing_err   <= 1'b0;
                            end else begin
                                framing_err   <= 1'b1;
                            end
                        end else begin
                            rx_sample_cnt <= rx_sample_cnt + 1'b1;
                        end
                    end
                endcase
            end
        end
    end

    // -------------------------------------------------------------------------
    // FIFO Pointers & Memory Management
    // -------------------------------------------------------------------------
    wire apb_write_active = PSEL && PENABLE && PWRITE;
    wire apb_read_active  = PSEL && PENABLE && !PWRITE;
    wire [ADDR_WIDTH-1:0] word_addr = {PADDR[ADDR_WIDTH-1:2], 2'b00};

    // Push to TX FIFO on APB write to REG_UART_DATA
    wire tx_push = apb_write_active && (word_addr == REG_UART_DATA) && PSTRB[0] && !tx_full;

    // Pop from RX FIFO on APB read from REG_UART_DATA
    wire rx_pop = apb_read_active && (word_addr == REG_UART_DATA) && !rx_empty;

    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) begin
            tx_wr_ptr   <= 5'd0;
            tx_rd_ptr   <= 5'd0;
            rx_wr_ptr   <= 5'd0;
            rx_rd_ptr   <= 5'd0;
            overrun_err <= 1'b0;
        end else if (fifo_reset) begin
            tx_wr_ptr   <= 5'd0;
            tx_rd_ptr   <= 5'd0;
            rx_wr_ptr   <= 5'd0;
            rx_rd_ptr   <= 5'd0;
            overrun_err <= 1'b0;
        end else begin
            // TX FIFO Push/Pop
            if (tx_push) begin
                tx_mem[tx_wr_ptr[3:0]] <= PWDATA[7:0];
                tx_wr_ptr              <= tx_wr_ptr + 1'b1;
            end
            if (tx_fifo_pop) begin
                tx_rd_ptr              <= tx_rd_ptr + 1'b1;
            end

            // RX FIFO Push (from serial RX engine)
            if (rx_byte_valid) begin
                if (!rx_full) begin
                    rx_mem[rx_wr_ptr[3:0]] <= rx_byte_latch;
                    rx_wr_ptr              <= rx_wr_ptr + 1'b1;
                end else begin
                    overrun_err            <= 1'b1;
                end
            end

            // RX FIFO Pop (from APB read)
            if (rx_pop) begin
                rx_rd_ptr <= rx_rd_ptr + 1'b1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // APB Write Register Processing
    // -------------------------------------------------------------------------
    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) begin
            reg_baud_divisor <= 16'd27; // Default: 50MHz / (16 * 115200) = 27
            reg_ctrl         <= 6'b000011; // TX_EN and RX_EN enabled by default
        end else if (apb_write_active) begin
            case (word_addr)
                REG_UART_BAUD: begin
                    if (PSTRB[0]) reg_baud_divisor[7:0]  <= PWDATA[7:0];
                    if (PSTRB[1]) reg_baud_divisor[15:8] <= PWDATA[15:8];
                end

                REG_UART_CTRL: begin
                    if (PSTRB[0]) reg_ctrl <= PWDATA[5:0];
                end

                default: ;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // APB Read Data Multiplexing & Error Handling
    // -------------------------------------------------------------------------
    wire [31:0] uart_status_reg = {
        8'd0,
        3'd0, rx_count,       // [23:16] RX FIFO Level
        3'd0, tx_count,       // [15:8]  TX FIFO Level
        framing_err,          // [7]
        overrun_err,          // [6]
        (tx_state != TX_IDLE),// [5] TX Busy
        !rx_empty,            // [4] RX Data Ready
        rx_full,              // [3] RX Full
        rx_empty,             // [2] RX Empty
        tx_full,              // [1] TX Full
        tx_empty              // [0] TX Empty
    };

    always @(*) begin
        PRDATA  = 32'h0000_0000;
        PSLVERR = 1'b0;

        if (PSEL) begin
            if (PADDR[1:0] != 2'b00 || word_addr > REG_UART_CTRL) begin
                PSLVERR = 1'b1;
            end else begin
                case (word_addr)
                    REG_UART_DATA:   PRDATA = {24'd0, rx_mem[rx_rd_ptr[3:0]]};
                    REG_UART_STATUS: PRDATA = uart_status_reg;
                    REG_UART_BAUD:   PRDATA = {16'd0, reg_baud_divisor};
                    REG_UART_CTRL:   PRDATA = {26'd0, reg_ctrl};
                    default: begin
                        PRDATA  = 32'h0000_0000;
                        PSLVERR = 1'b1;
                    end
                endcase
            end
        end
    end

endmodule
