#!/usr/bin/env python3
"""
Punto de entrada de la aplicación de control de Fresadora y Grabadora Mecánica CNC.
Control de husillo DC mediante PWM (L298N), biblioteca de brocas intercambiables y paro de emergencia.
"""

import ctypes
import os
import sys

# Protección para ejecución silenciosa con pythonw.exe en Windows (stdout/stderr pueden ser None)
if sys.stdout is None:
    sys.stdout = open(os.devnull, "w", encoding="utf-8")
if sys.stderr is None:
    sys.stderr = open(os.devnull, "w", encoding="utf-8")

# Registrar AppUserModelID único en Windows antes de instanciar QApplication
# para mostrar el icono personalizado en la barra de tareas en lugar del de Python
if sys.platform == "win32":
    try:
        ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID("cnc.fresadora.mecanica.app.1.0")
    except Exception:
        pass

from PyQt6.QtWidgets import QApplication
from PyQt6.QtGui import QIcon
from app.main_window import MainWindow


def main():
    app = QApplication(sys.argv)
    app.setApplicationName("Fresadora Mecánica CNC Controller")
    app.setOrganizationName("CNCFresado")

    # Ruta absoluta al icono de la aplicación (soporta ejecución desde accesos directos o PyInstaller)
    base_dir = getattr(sys, "_MEIPASS", os.path.dirname(os.path.abspath(__file__)))
    icon_ico = os.path.join(base_dir, "assets", "cnc_icon.ico")
    icon_png = os.path.join(base_dir, "assets", "cnc_icon.png")
    icon_path = icon_ico if os.path.exists(icon_ico) else icon_png

    app_icon = QIcon(icon_path) if os.path.exists(icon_path) else QIcon()
    if not app_icon.isNull():
        app.setWindowIcon(app_icon)

    window = MainWindow()
    if not app_icon.isNull():
        window.setWindowIcon(app_icon)
    window.show()

    sys.exit(app.exec())


if __name__ == "__main__":
    main()
