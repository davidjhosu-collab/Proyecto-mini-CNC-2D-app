@echo off
title Compilador a Ejecutable Windows (.exe) - Fresadora CNC
cd /d "%~dp0"

echo =======================================================
echo  COMPILANDO FRESADORA / GRABADORA MECANICA CNC A EXE
echo =======================================================
echo.

python -m pip show pyinstaller >nul 2>&1
if %ERRORLEVEL% NEQ 0 (
    echo [INFO] PyInstaller no esta instalado. Instalando...
    python -m pip install pyinstaller
)

echo.
echo [INFO] Generando el archivo ejecutable con icono personalizado...
pyinstaller --noconfirm --onedir --noconsole --icon="assets/cnc_icon.ico" --name "CNCFresadoMecanico" --add-data "app;app" --add-data "assets;assets" --add-data "config.json;." main.py

if %ERRORLEVEL% EQU 0 (
    echo.
    echo =======================================================
    echo  COMPILACION EXITOSA!
    echo  Tu archivo ejecutable esta en: dist\CNCFresadoMecanico\CNCFresadoMecanico.exe
    echo =======================================================
) else (
    echo.
    echo [ERROR] Hubo un problema durante la compilacion.
)

pause
