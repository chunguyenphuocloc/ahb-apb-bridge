================================================================================
AMBA AHB-Lite to APB4 Bridge Subsystem with 4 APB Slaves (Topic 10)
Digital System Design (DSD) - Fall 2026 - International University - VNU-HCM
Authors: Chu Nguyen Phuoc Loc 
Supervisor: Vo Minh Thanh, M.Eng.
================================================================================

1. DIRECTORY STRUCTURE
----------------------
Midterm Project/
├── rtl/
│   ├── ahb_to_apb_bridge.v     : Core AMBA 3 AHB-Lite to APB4 Protocol Bridge
│   ├── apb_gpio.v              : Slave 0: 32-bit GPIO (SW/KEY inputs, LED outputs, IRQ)
│   ├── apb_seg7.v              : Slave 1: 8-digit 7-Segment Display Controller (HEX0..HEX7)
│   ├── apb_timer.v             : Slave 2: 32-bit Programmable Timer & PWM Generator
│   ├── apb_uart.v              : Slave 3: Full-duplex UART 8N1 with 16-byte FIFOs
│   ├── ahb_apb_subsystem_top.v : Complete System Integration Top-Level
│   ├── ahb_traffic_gen.v       : Hardware Master Traffic Generator for DE2-115
│   ├── de2_115_ahb_apb_top.v   : Physical FPGA Board Top-Level for DE2-115
│   └── README.txt              : This documentation file
├── tb/
│   └── tb_ahb_to_apb_subsystem.v: Comprehensive self-checking testbench with AHB BFM
└── sim/
    ├── run_sim.bat             : Simulation batch script for Icarus Verilog
    └── subsystem.vcd           : GTKWave waveform dump

2. SYSTEM MEMORY MAP (4KB PER SLAVE)
------------------------------------
Base Address Range          Slave Device     Functionality
--------------------------------------------------------------------------------
0x4000_0000 - 0x4000_0FFF   Slave 0: GPIO    DATA_OUT(0x00), DATA_IN(0x04), DIR(0x08),
                                             INT_EN(0x0C), INT_STAT(0x10), INT_POL(0x14)
0x4000_1000 - 0x4000_1FFF   Slave 1: SEG7    HEX_LOW(0x00), HEX_HIGH(0x04), CTRL(0x08),
                                             RAW_LOW(0x0C), RAW_HIGH(0x10)
0x4000_2000 - 0x4000_2FFF   Slave 2: TIMER   TIMER_LOAD(0x00), TIMER_VAL(0x04), CTRL(0x08),
                                             PWM_CFG(0x0C), PRESCALER(0x10), WAIT_CFG(0x14)
0x4000_3000 - 0x4000_3FFF   Slave 3: UART    UART_DATA(0x00), UART_STAT(0x04),
                                             BAUD_DIV(0x08), CTRL(0x0C)
Other / Unmapped Addresses  N/A              Triggers two-cycle AHB ERROR response (HRESP=1)

3. REGISTER DEFINITIONS
-----------------------
- GPIO (Base 0x4000_0000):
  * 0x00 (DATA_OUT) : [31:0] Output values driving LEDs. Supports byte strobes.
  * 0x04 (DATA_IN)  : [31:0] Read-only inputs from switches/keys with 2-stage synchronizers.
  * 0x08 (DIRECTION): [31:0] Pin direction (1 = output, 0 = input).
  * 0x0C (INT_EN)   : [31:0] Interrupt mask per GPIO line.
  * 0x10 (INT_STAT) : [31:0] Interrupt status flags. W1C (write 1 to clear).
  * 0x14 (INT_POL)  : [31:0] Polarity: 0 = rising edge, 1 = falling edge.

- 7-Segment (Base 0x4000_1000):
  * 0x00 (HEX_LOW)  : [3:0]=HEX0, [7:4]=HEX1, [11:8]=HEX2, [15:12]=HEX3 (Hexadecimal BCD).
  * 0x04 (HEX_HIGH) : [3:0]=HEX4, [7:4]=HEX5, [11:8]=HEX6, [15:12]=HEX7.
  * 0x08 (HEX_CTRL) : [7:0]=Display enable mask (1=On), [8]=Mode (0=Decode, 1=Raw).
  * 0x0C (RAW_LOW)  : Direct 7-bit segment drives for HEX0..HEX3.
  * 0x10 (RAW_HIGH) : Direct 7-bit segment drives for HEX4..HEX7.

- Timer & PWM (Base 0x4000_2000):
  * 0x00 (LOAD)     : [31:0] 32-bit initial reload counter value.
  * 0x04 (VAL)      : [31:0] Current 32-bit down-counter value.
  * 0x08 (CTRL)     : [0]=Timer Enable, [1]=Auto-Reload, [2]=Int Enable, [3]=Int Pending (W1C), [4]=PWM Enable.
  * 0x0C (PWM_CFG)  : [7:0]=PWM Duty cycle (0..255).
  * 0x10 (PRESCALE) : [31:0] Clock prescaler divisor.
  * 0x14 (WAIT_CFG) : [3:0]=Injected wait cycles for PREADY bus test.

- UART (Base 0x4000_3000):
  * 0x00 (DATA)     : [7:0] Write to push TX FIFO; Read to pop RX FIFO.
  * 0x04 (STATUS)   : [0]=TX Empty, [1]=TX Full, [2]=RX Empty, [3]=RX Full, [4]=RX Ready, [5]=TX Busy, [6]=Overrun, [7]=Framing, [15:8]=TX level, [23:16]=RX level.
  * 0x08 (BAUD)     : [15:0] Divisor = 50MHz / (16 * BaudRate).
  * 0x0C (CTRL)     : [0]=TX En, [1]=RX En, [2]=TX Int En, [3]=RX Int En, [4]=FIFO Reset, [5]=Loopback.

4. SIMULATION INSTRUCTIONS
--------------------------
To compile and simulate using Icarus Verilog:
  cd "D:\Study\Digital Signal Design\Midterm Project"
  iverilog -g2012 -o sim/subsystem_sim.vvp rtl/ahb_to_apb_bridge.v rtl/apb_gpio.v rtl/apb_seg7.v rtl/apb_timer.v rtl/apb_uart.v rtl/ahb_apb_subsystem_top.v tb/tb_ahb_to_apb_subsystem.v
  vvp sim/subsystem_sim.vvp

Waveform Viewing:
  gtkwave sim/subsystem.vcd

5. HARDWARE SYNTHESIS (QUARTUS PRIME)
-------------------------------------
Target Device: Altera Cyclone IV E EP4CE115F29C7 (Terasic DE2-115)
Clock Source : 50 MHz (PIN_Y2)
Reset        : KEY[0] (PIN_M23, active-low)
================================================================================
