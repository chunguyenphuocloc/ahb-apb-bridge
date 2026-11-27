@echo off
echo =====================================================================
echo Opening GTKWave for AMBA AHB-Lite to APB Subsystem (TC1 to TC8)
echo =====================================================================
start "" "C:\iverilog\gtkwave\bin\gtkwave.exe" "%~dp0subsystem.vcd" "%~dp0subsystem.gtkw"
echo GTKWave launched!
