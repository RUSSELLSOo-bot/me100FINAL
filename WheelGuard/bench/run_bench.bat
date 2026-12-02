@echo off
REM Launch the WheelGuard logic test bench (PC only).
cd /d "%~dp0.."
python bench\wheel_bench.py
if errorlevel 1 pause
