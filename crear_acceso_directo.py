#!/usr/bin/env python3
"""
Generador portable de acceso directo en el Escritorio de Windows para la Fresadora CNC.
Apunta directamente a pythonw.exe para abrir la aplicación GUI sin ventana de consola
(ni cmd.exe ni Windows Terminal en Windows 11).
"""

import os
import subprocess
import sys


def find_pythonw(project_dir: str) -> str:
    """Busca pythonw.exe en .venv, venv o junto al intérprete actual."""
    candidates = [
        os.path.join(project_dir, ".venv", "Scripts", "pythonw.exe"),
        os.path.join(project_dir, "venv", "Scripts", "pythonw.exe"),
    ]

    exe_dir = os.path.dirname(os.path.abspath(sys.executable))
    exe_name = os.path.basename(sys.executable).lower()
    if exe_name == "pythonw.exe":
        candidates.append(os.path.abspath(sys.executable))
    else:
        candidates.append(os.path.join(exe_dir, "pythonw.exe"))

    for path in candidates:
        if os.path.isfile(path):
            return os.path.abspath(path)

    raise FileNotFoundError(
        "No se encontró pythonw.exe en .venv, venv ni junto a sys.executable:\n"
        + "\n".join(f"  - {c}" for c in candidates)
    )


def create_desktop_shortcut() -> str:
    project_dir = os.path.dirname(os.path.abspath(__file__))
    pythonw_path = find_pythonw(project_dir)
    main_py_path = os.path.join(project_dir, "main.py")
    icon_path = os.path.join(project_dir, "assets", "cnc_icon.ico")

    if not os.path.isfile(main_py_path):
        raise FileNotFoundError(f"No se encontró main.py en: {main_py_path}")
    if not os.path.isfile(icon_path):
        raise FileNotFoundError(f"No se encontró el icono en: {icon_path}")

    # Escapar comillas simples para literales PowerShell
    ps_pythonw = pythonw_path.replace("'", "''")
    ps_main_py = main_py_path.replace("'", "''")
    ps_workdir = project_dir.replace("'", "''")
    ps_icon = f"{icon_path},0".replace("'", "''")

    ps_script = (
        "$desktop = [System.Environment]::GetFolderPath('Desktop'); "
        "$lnkPath = Join-Path $desktop 'Fresadora CNC.lnk'; "
        "$shell = New-Object -ComObject WScript.Shell; "
        "$sc = $shell.CreateShortcut($lnkPath); "
        f"$sc.TargetPath = '{ps_pythonw}'; "
        f"$sc.Arguments = '\"{ps_main_py}\"'; "
        f"$sc.WorkingDirectory = '{ps_workdir}'; "
        f"$sc.IconLocation = '{ps_icon}'; "
        "$sc.Description = 'Controlador Fresadora y Grabadora CNC'; "
        "$sc.Save(); "
        "Write-Output $lnkPath"
    )

    result = subprocess.run(
        ["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-Command", ps_script],
        capture_output=True,
        text=True,
        check=True,
    )
    lnk_path = result.stdout.strip()
    print(f"Acceso directo creado correctamente: {lnk_path}")
    print(f"  TargetPath:       {pythonw_path}")
    print(f"  Arguments:        \"{main_py_path}\"")
    print(f"  WorkingDirectory: {project_dir}")
    print(f"  IconLocation:     {icon_path},0")
    return lnk_path


if __name__ == "__main__":
    create_desktop_shortcut()
