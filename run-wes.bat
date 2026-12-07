@echo off
chcp 65001 >nul
title WES 仓储搬运执行系统 (Port: 5100)
echo ========================================================
echo   正在启动 WES 仓储搬运执行系统 (http://localhost:5100)
echo ========================================================
cd /d "%~dp0ws\Wes"
dotnet run
pause
