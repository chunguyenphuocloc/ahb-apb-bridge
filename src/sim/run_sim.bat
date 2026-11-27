@echo off
echo ================================================================================
echo AMBA AHB-Lite to APB4 Bridge Subsystem Simulation (Topic 10)
echo Students: Chu Nguyen Phuoc Loc  ^
echo ================================================================================

where iverilog >nul 2>nul
if %errorlevel% neq 0 (
    set "PATH=C:\iverilog\bin;%PATH%"
)

echo [1/2] Compiling Verilog RTL and Testbench with Icarus Verilog...
iverilog -g2012 -o "subsystem_sim.vvp" "../rtl/ahb_to_apb_bridge.v" "../rtl/apb_gpio.v" "../rtl/apb_seg7.v" "../rtl/apb_timer.v" "../rtl/apb_uart.v" "../rtl/ahb_apb_subsystem_top.v" "../tb/tb_ahb_to_apb_subsystem.v"

if %errorlevel% neq 0 (
    echo [ERROR] Compilation failed!
    pause
    exit /b %errorlevel%
)

echo [2/2] Running Simulation with VVP...
vvp subsystem_sim.vvp

echo.
echo Waveform dumped to: sim\subsystem.vcd
echo To inspect waveform, run: gtkwave subsystem.vcd
echo ================================================================================
pause
