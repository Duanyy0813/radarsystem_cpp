@echo off
title 安装 Mars 红外热像驱动 (libusb-win32)
cd /d "%~dp0"

echo ============================================================
echo   Mars 红外热像驱动安装 (libusb-win32)
echo   需要管理员权限；若弹出 UAC 请点"是"
echo ============================================================
echo.

:: 请求管理员权限（提权后重新以管理员运行本脚本）
net session >nul 2>&1
if %errorLevel% NEQ 0 (
    echo 正在请求管理员权限...
    powershell -NoProfile -ExecutionPolicy Bypass -Command "Start-Process -FilePath '%~f0' -Verb RunAs"
    exit /b
)

powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0install_ir_driver.ps1"
echo.
echo ------------------------------------------------------------
pause
