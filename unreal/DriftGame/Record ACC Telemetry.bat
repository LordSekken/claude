@echo off
rem Records Assetto Corsa Competizione telemetry while you drive (same recorder as AC: ACC uses the same
rem shared memory and also publishes per-tyre forces, slip angles and slip ratios).
rem Files go to Documents\DriftLab\telemetry. Close the window to stop.
start "ACC telemetry recorder" "%~dp0Binaries\Win64\ac_telemetry.exe"
