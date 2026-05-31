@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo.
echo ===================================
echo   STM32 串口数据记录器
echo   按 Ctrl+C 停止并保存日志
echo ===================================
echo.
python serial_logger.py
pause
