# AMBA AHB-Lite to APB4 Bridge Subsystem on Terasic DE2-115 FPGA

Synthesizable Verilog RTL design, self-checking verification testbench, and Intel Quartus Prime FPGA project for an **AMBA 3 AHB-Lite to AMBA 4 APB4 Protocol Bridge Subsystem** integrating **four memory-mapped APB peripheral slaves** (GPIO, Programmable Timer, UART Transmitter, and 7-Segment Display Controller) targeting the **Terasic DE2-115 (Cyclone IV E `EP4CE115F29C7`)** FPGA board.

> Related course portfolio: [`https://github.com/chunguyenphuocloc/digital-system-design`](https://github.com/chunguyenphuocloc/digital-system-design)

## Subsystem Architecture & Memory Map

The bridge converts pipelined **AHB-Lite** transfers (`HADDR`, `HTRANS`, `HWRITE`, `HWDATA`, `HSELAHB`, `HREADY`) into two-cycle **APB4** transfers (`PADDR`, `PSELx`, `PENABLE`, `PWRITE`, `PWDATA`, `PSTRB`, `PPROT`, `PRDATA`, `PREADY`, `PSLVERR`), inserting wait states (`HREADYOUT = 0`) during APB `SETUP` and `ACCESS` phases.

| Peripheral Slave | Module | APB Address Range | Key Registers & Functionality |
|---|---|---|---|
| **Slave 0: APB GPIO** | [`src/rtl/apb_gpio.v`](src/rtl/apb_gpio.v) | `0x4000_0000` – `0x4000_0FFF` | `DATA_OUT` (`0x00`), `DATA_IN` (`0x04`), `DIR` (`0x08`), byte-lane `PSTRB` support |
| **Slave 1: APB Timer** | [`src/rtl/apb_timer.v`](src/rtl/apb_timer.v) | `0x4000_1000` – `0x4000_1FFF` | `CTRL` (`0x00`: enable, auto-reload, IRQ en), `LOAD` (`0x04`), `VALUE` (`0x08`), `STATUS/W1C` (`0x0C`) |
| **Slave 2: APB UART TX** | [`src/rtl/apb_uart.v`](src/rtl/apb_uart.v) | `0x4000_2000` – `0x4000_2FFF` | `TX_DATA` (`0x00`), `BAUD_DIV` (`0x04`), `CTRL` (`0x08`), `STATUS` (`0x0C`: `tx_busy`, `tx_done` W1C) |
| **Slave 3: APB 7-Segment** | [`src/rtl/apb_seg7.v`](src/rtl/apb_seg7.v) | `0x4000_3000` – `0x4000_3FFF` | Drives four active-low 7-segment displays (`HEX3`..`HEX0`) with hex decoding and blanking control |

## Directory Structure (`18` files)

- [`src/rtl/ahb_to_apb_bridge.v`](src/rtl/ahb_to_apb_bridge.v) — Core AHB-Lite slave to APB4 master FSM.
- [`src/rtl/apb_gpio.v`](src/rtl/apb_gpio.v), [`src/rtl/apb_timer.v`](src/rtl/apb_timer.v), [`src/rtl/apb_uart.v`](src/rtl/apb_uart.v), [`src/rtl/apb_seg7.v`](src/rtl/apb_seg7.v) — Four APB4 peripheral slaves.
- [`src/rtl/ahb_apb_subsystem_top.v`](src/rtl/ahb_apb_subsystem_top.v) — Top-level interconnect integrating the bridge and all four APB slaves.
- [`src/rtl/ahb_traffic_gen.v`](src/rtl/ahb_traffic_gen.v) — On-chip AHB-Lite master traffic generator for standalone FPGA demonstration.
- [`src/rtl/de2_115_ahb_apb_top.v`](src/rtl/de2_115_ahb_apb_top.v) — Terasic DE2-115 board wrapper mapping `CLOCK_50`, `KEY`, `SW`, `LEDR`, `LEDG`, `HEX0`–`HEX3`, and `UART_TXD`.
- [`src/rtl/README.txt`](src/rtl/README.txt) — Module overview and register map quick reference.
- [`src/tb/tb_ahb_to_apb_subsystem.v`](src/tb/tb_ahb_to_apb_subsystem.v) — Self-checking testbench executing 74 automated protocol and peripheral verification tests.
- [`src/sim/run_sim.bat`](src/sim/run_sim.bat), [`src/sim/open_gtkwave.bat`](src/sim/open_gtkwave.bat), [`src/sim/subsystem.gtkw`](src/sim/subsystem.gtkw) — Icarus Verilog simulation runner and GTKWave signal layout (generated `.vcd` waveform files are excluded via `.gitignore`).
- [`src/fpga_de2_115/de2_115_ahb_apb.qpf`](src/fpga_de2_115/de2_115_ahb_apb.qpf), [`de2_115_ahb_apb.qsf`](src/fpga_de2_115/de2_115_ahb_apb.qsf), [`de2_115_ahb_apb.sdc`](src/fpga_de2_115/de2_115_ahb_apb.sdc) — Intel Quartus Prime project and timing constraints targeting Cyclone IV `EP4CE115F29C7`.

## How to Run Simulation

Requires Icarus Verilog (`iverilog` & `vvp`) and optionally GTKWave:

```bash
cd src/sim
run_sim.bat
```
Or compile and run directly from the repository root (generates `subsystem.vcd` locally):
```bash
iverilog -g2012 -o sim.vvp src/rtl/ahb_to_apb_bridge.v src/rtl/apb_gpio.v src/rtl/apb_timer.v src/rtl/apb_uart.v src/rtl/apb_seg7.v src/rtl/ahb_apb_subsystem_top.v src/tb/tb_ahb_to_apb_subsystem.v
vvp sim.vvp
```

## Verification Results (`74 / 74 PASSED`)

The self-checking testbench [`src/tb/tb_ahb_to_apb_subsystem.v`](src/tb/tb_ahb_to_apb_subsystem.v) was executed with Icarus Verilog and verified **74/74 checks passing (`0` failures)**:
1. **Suite 1 — Reset & Idle State Verification:** Default register reset values and idle bus handshakes.
2. **Suite 2 — APB GPIO Read/Write & `PSTRB` Byte Masking:** Full-word and byte-strobe masked writes, direction masking, and external input synchronization.
3. **Suite 3 — APB Programmable Timer:** Countdown operation, terminal count interrupt assertion (`timer_irq`), auto-reload mode, and write-one-to-clear (`W1C`) status clearing.
4. **Suite 4 — APB UART 8N1 Transmitter:** Configurable baud divisor, serial start/data/stop bit framing on `uart_txd`, and `tx_busy`/`tx_done` handshake flags.
5. **Suite 5 — APB 7-Segment Display Controller:** Hex-to-7-segment active-low decoding across `HEX3..HEX0`.
6. **Suite 6 — Back-to-Back AHB Transfers & Wait-State (`HREADYOUT`) Timing:** Consecutive pipelined AHB writes/reads and error response propagation.

## My Contribution

TODO
