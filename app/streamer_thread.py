"""
Hilo secundario QThread para streaming de G-Code 2D (XY + Husillo DC) línea a línea.
Maneja confirmación 'ok', dwell de aceleración de husillo (G04), pausa/reanudación en tiempo real
('@' / '~' incluso a mitad de línea G01), inyección prioritaria de velocidad (CAL:SPEED),
candado de seguridad XY y aborto instantáneo ante Paro de Emergencia (E-STOP).
"""

import queue
import re
import time
from typing import List, Tuple, Optional
from PyQt6.QtCore import QThread, pyqtSignal
from app.serial_manager import SerialManager

REGEX_X = re.compile(r'[xX]([-+]?[0-9]*\.?[0-9]+)')
REGEX_Y = re.compile(r'[yY]([-+]?[0-9]*\.?[0-9]+)')
REGEX_P = re.compile(r'[pP]([-+]?[0-9]*\.?[0-9]+)')
REGEX_S = re.compile(r'[sS]([0-9]+)')


class GCodeStreamerThread(QThread):
    progress_updated = pyqtSignal(int, int, float, str)          # current, total, percentage, eta_str
    log_emitted = pyqtSignal(str, bool)                          # text, is_error
    status_changed = pyqtSignal(str)                             # status text
    position_updated = pyqtSignal(float, float)                  # x_mm, y_mm
    tool_lift_pause_requested = pyqtSignal(str)                  # aviso para levantar broca entre trazos
    finished_successfully = pyqtSignal()
    stopped_or_failed = pyqtSignal(str)

    def __init__(
        self,
        serial_mgr: SerialManager,
        gcode_lines: List[str],
        initial_pos: Tuple[float, float] = (0.0, 0.0),
        spindle_pwm: int = 255,
        spin_up_dwell: float = 2.0,
        axis_limits: Optional[Tuple[float, float]] = None
    ):
        super().__init__()
        self.serial_mgr = serial_mgr
        self.gcode_lines = gcode_lines
        self.spindle_pwm = int(spindle_pwm)
        self.spin_up_dwell = float(spin_up_dwell)
        self.axis_limits = axis_limits  # (x_max_mm, y_max_mm)

        self._is_running = True
        self._is_paused = False
        self._is_emergency_stopped = False
        self._active_spindle_pwm: int = 0
        self._in_motion_wait: bool = False
        self._paused_mid_line: bool = False
        self._need_between_lines_spinup: bool = False
        self._priority_commands: queue.Queue = queue.Queue()

        self.current_x = float(initial_pos[0])
        self.current_y = float(initial_pos[1])

    def enqueue_priority_command(self, cmd: str):
        """Inyecta un comando prioritario (ej. CAL:SPEED,<us>) entre la línea actual y la siguiente."""
        clean = cmd.strip()
        if clean:
            self._priority_commands.put(clean)

    def _flush_priority_commands(self):
        """Despacha inmediatamente cualquier comando prioritario en cola (ej. cambio de velocidad en vivo)."""
        while not self._priority_commands.empty():
            if not self._is_running or self._is_emergency_stopped:
                break
            try:
                cmd = self._priority_commands.get_nowait()
            except queue.Empty:
                break
            ok = self.serial_mgr.send_line(cmd)
            if ok:
                self.log_emitted.emit(f">> [PRIORIDAD] {cmd}", False)
                if getattr(self.serial_mgr, "serial_port", None) is not None:
                    deadline = time.time() + 3.0
                    while self._is_running and not self._is_emergency_stopped and time.time() < deadline:
                        resp = self.serial_mgr.read_line(timeout=0.15)
                        if resp and "ok" in resp.lower():
                            break

    def _clamp_command_to_limits(self, line: str, clean_cmd: str) -> Tuple[str, float, float, bool]:
        """Última barrera de seguridad (clamp XY) antes de despachar al puerto serial."""
        target_x = self.current_x
        target_y = self.current_y
        clamped = False
        out_line = line

        mx = REGEX_X.search(clean_cmd)
        my = REGEX_Y.search(clean_cmd)
        if mx:
            target_x = float(mx.group(1))
        if my:
            target_y = float(my.group(1))

        if self.axis_limits is not None:
            x_max, y_max = self.axis_limits[0], self.axis_limits[1]
            if mx and (target_x < 0.0 or target_x > x_max):
                safe_x = max(0.0, min(x_max, target_x))
                out_line = REGEX_X.sub(f"X{safe_x:.3f}", out_line, count=1)
                target_x = safe_x
                clamped = True
            if my and (target_y < 0.0 or target_y > y_max):
                safe_y = max(0.0, min(y_max, target_y))
                out_line = REGEX_Y.sub(f"Y{safe_y:.3f}", out_line, count=1)
                target_y = safe_y
                clamped = True

        return out_line, target_x, target_y, clamped

    def pause(self):
        """
        Pausa inmediata en tiempo real:
        Marca estado pausado y despacha '@' (send_pause) para frenar al instante
        trayectoria y motor L298N incluso a mitad de una línea larga G01.
        """
        self._is_paused = True
        self._paused_mid_line = self._in_motion_wait
        try:
            self.serial_mgr.send_pause()
        except Exception:
            pass
        self.status_changed.emit("⏸ Mecanizado en PAUSA (motores y L298N detenidos)")

    def resume(self):
        """
        Reanuda el mecanizado:
        - Si se pausó a mitad de una línea G01 en el Arduino: envía '~' (send_resume)
          para que el Arduino reactive el L298N (2.5 s) y continúe en el paso exacto.
        - Si estaba pausado entre líneas en Python: reactiva M03 S<pwm> + G04 P2.5
          antes de continuar con la siguiente línea G01.
        """
        if self._paused_mid_line:
            self.status_changed.emit("🔄 Acelerando broca L298N (2.5 s)...")
            try:
                self.serial_mgr.send_resume()
            except Exception:
                pass
            self._paused_mid_line = False
            self._is_paused = False
        else:
            pwm_to_restore = self._active_spindle_pwm if self._active_spindle_pwm > 0 else self.spindle_pwm
            self.status_changed.emit("🔄 Acelerando broca L298N (2.5 s)...")
            if self.isRunning():
                self._need_between_lines_spinup = True
                self._is_paused = False
            else:
                # Modo síncrono (pruebas unitarias sin hilo corriendo)
                if self.serial_mgr.is_connected() and pwm_to_restore > 0:
                    try:
                        self.serial_mgr.send_line(f"M03 S{pwm_to_restore}")
                        self.serial_mgr.send_line("G04 P2.5")
                    except Exception:
                        pass
                self._is_paused = False
                self.status_changed.emit("▶ Grabado reanudado")

    def stop(self):
        """Detención normal por el usuario."""
        self._is_running = False
        self._is_paused = False
        self._paused_mid_line = False
        self._need_between_lines_spinup = False
        try:
            self.serial_mgr.send_line("M05")
            self.serial_mgr.send_line("M18")
        except Exception:
            pass

    def emergency_stop(self):
        """Aborto inmediato absoluto por Paro de Emergencia (E-STOP)."""
        self._is_emergency_stopped = True
        self._is_running = False
        self._is_paused = False
        self._paused_mid_line = False
        self._need_between_lines_spinup = False

    def _run_between_lines_spinup(self) -> bool:
        """Envía M03 S<pwm> + G04 P2.5 al reanudar una pausa entre líneas."""
        pwm = self._active_spindle_pwm if self._active_spindle_pwm > 0 else self.spindle_pwm
        if pwm <= 0:
            self.status_changed.emit("▶ Grabado reanudado")
            return True

        self.status_changed.emit("🔄 Acelerando broca L298N (2.5 s)...")
        self.serial_mgr.send_line(f"M03 S{pwm}")
        self.log_emitted.emit(f">> M03 S{pwm} (Reanudación)", False)
        self.serial_mgr.send_line("G04 P2.5")
        self.log_emitted.emit(">> G04 P2.5 (Spin-up 2.5 s)", False)

        if getattr(self.serial_mgr, "serial_port", None) is not None:
            wait_end = time.time() + 2.5
            while time.time() < wait_end:
                if self._is_emergency_stopped or not self._is_running:
                    return False
                self.msleep(40)
            self.serial_mgr.read_line(timeout=0.5)

        self.status_changed.emit("▶ Grabado reanudado")
        return True

    def run(self):
        if not self.serial_mgr.is_connected():
            self.stopped_or_failed.emit("El puerto serie no está conectado.")
            return

        total_lines = len(self.gcode_lines)
        if total_lines == 0:
            self.stopped_or_failed.emit("No hay comandos G-Code para enviar.")
            return

        self.serial_mgr.flush_buffers()
        start_time = time.time()
        self.status_changed.emit("Iniciando mecanizado CNC 2D...")
        self.position_updated.emit(self.current_x, self.current_y)

        for idx, raw_line in enumerate(self.gcode_lines, 1):
            while self._is_paused and self._is_running and not self._is_emergency_stopped:
                self._flush_priority_commands()
                self.msleep(40)

            if self._is_emergency_stopped:
                self.stopped_or_failed.emit("🛑 Paro de Emergencia activado. Proceso abortado de inmediato.")
                return

            if not self._is_running:
                self.stopped_or_failed.emit("Mecanizado cancelado por el usuario.")
                return

            if self._need_between_lines_spinup:
                self._need_between_lines_spinup = False
                if not self._run_between_lines_spinup():
                    self.stopped_or_failed.emit("Mecanizado cancelado durante aceleración de reanudación.")
                    return

            # Inyectar cualquier CAL:SPEED prioritario antes de la siguiente línea
            self._flush_priority_commands()

            line = raw_line.strip()
            if line.upper().startswith(";PAUSE_TOOL_LIFT"):
                self.serial_mgr.send_line("M05")
                self._active_spindle_pwm = 0
                self._is_paused = True
                self._paused_mid_line = False
                msg = "Levanta la broca para saltar al siguiente trazo y pulsa Reanudar"
                self.status_changed.emit("⏸ Pausa entre trazos (husillo apagado)")
                self.log_emitted.emit(f"⏸ {msg}", False)
                self.tool_lift_pause_requested.emit(msg)
                while self._is_paused and self._is_running and not self._is_emergency_stopped:
                    self._flush_priority_commands()
                    self.msleep(50)
                if self._is_emergency_stopped:
                    self.stopped_or_failed.emit("🛑 Paro de Emergencia activado.")
                    return
                if not self._is_running:
                    self.stopped_or_failed.emit("Mecanizado cancelado por el usuario.")
                    return
                self._need_between_lines_spinup = False
                self._update_progress(idx, total_lines, start_time)
                continue

            if not line or line.startswith(";"):
                self._update_progress(idx, total_lines, start_time)
                continue

            clean_cmd = line.split(";")[0].strip()
            cmd_upper = clean_cmd.upper()

            # Rastrear siempre el último PWM activo de M03/M05
            if cmd_upper.startswith("M03") or cmd_upper.startswith("M3 ") or cmd_upper == "M3":
                ms = REGEX_S.search(clean_cmd)
                self._active_spindle_pwm = int(ms.group(1)) if ms else self.spindle_pwm
            elif cmd_upper == "M05" or cmd_upper == "M5" or cmd_upper.startswith("M05 ") or cmd_upper.startswith("M5 "):
                self._active_spindle_pwm = 0

            if cmd_upper.startswith("G04") or cmd_upper.startswith("G4"):
                mp = REGEX_P.search(clean_cmd)
                dwell_sec = float(mp.group(1)) if mp else self.spin_up_dwell
                self.status_changed.emit(f"Acelerando husillo ({dwell_sec:.1f} s)...")
                self.log_emitted.emit(f">> {line}", False)
                self.serial_mgr.send_line(line)

                if getattr(self.serial_mgr, "serial_port", None) is not None:
                    wait_end = time.time() + dwell_sec
                    while time.time() < wait_end:
                        if self._is_emergency_stopped:
                            self.stopped_or_failed.emit("🛑 Paro de Emergencia activado durante aceleración.")
                            return
                        if not self._is_running:
                            self.stopped_or_failed.emit("Cancelado durante aceleración.")
                            return
                        self.msleep(40)

                    resp = self.serial_mgr.read_line(timeout=0.8)
                    if resp:
                        self.log_emitted.emit(f"<< {resp}", False)

                self.status_changed.emit("Mecanizando contornos...")
                self._update_progress(idx, total_lines, start_time)
                continue

            is_move = False
            target_x = self.current_x
            target_y = self.current_y

            tokens = cmd_upper.replace(",", " ").split()
            first_tok = tokens[0] if tokens else ""
            if first_tok in ("G0", "G00", "G1", "G01", "G92") or any(cmd_upper.startswith(p) for p in ("G0 ", "G00 ", "G1 ", "G01 ", "G92 ")):
                is_move = True
                if first_tok != "G92":
                    line, target_x, target_y, was_clamped = self._clamp_command_to_limits(line, clean_cmd)
                    if was_clamped:
                        self.log_emitted.emit(
                            f"⚠️ Candado operacional: coordenada recortada al límite seguro -> {line}",
                            True
                        )
                else:
                    mx = REGEX_X.search(clean_cmd)
                    my = REGEX_Y.search(clean_cmd)
                    if mx:
                        target_x = float(mx.group(1))
                    if my:
                        target_y = float(my.group(1))

            success = self.serial_mgr.send_line(line)
            if not success:
                if self._is_emergency_stopped:
                    self.stopped_or_failed.emit("🛑 Paro de emergencia disparado.")
                else:
                    self.stopped_or_failed.emit(f"Error de comunicación enviando: {line}")
                return

            self.log_emitted.emit(f">> {line}", False)

            got_ok = False
            wait_start = time.time()
            timeout_sec = 120.0  # Mayor holgura para velocidades muy lentas (5% = 7500 us)

            self._in_motion_wait = True
            try:
                if getattr(self.serial_mgr, "serial_port", None) is None:
                    got_ok = True
                else:
                    while self._is_running and not got_ok and not self._is_emergency_stopped:
                        # Mientras esté en pausa a mitad de línea, no consumir timeout
                        if self._is_paused:
                            wait_start = time.time()
                            self._flush_priority_commands()

                        resp = self.serial_mgr.read_line(timeout=0.15)
                        if resp:
                            upper_r = resp.upper()
                            if not upper_r.startswith("POS:"):
                                self.log_emitted.emit(f"<< {resp}", False)
                            if upper_r == "PAUSED":
                                self.status_changed.emit("⏸ Mecanizado en PAUSA (motores y L298N detenidos)")
                            elif upper_r == "RESUMING_SPINDLE":
                                self.status_changed.emit("🔄 Acelerando broca L298N (2.5 s)...")
                            elif upper_r == "RESUMED":
                                self.status_changed.emit("▶ Grabado reanudado")
                            elif "ok" in resp.lower():
                                got_ok = True
                                break
                            elif "alarm" in resp.lower() or "error" in resp.lower():
                                self.log_emitted.emit(f"Alerta del microcontrolador CNC: {resp}", True)

                        if not self._is_paused and (time.time() - wait_start > timeout_sec):
                            self.log_emitted.emit(f"Advertencia: Tiempo de espera agotado para '{line}', continuando...", True)
                            got_ok = True
                            break

                        self.msleep(5)
            finally:
                self._in_motion_wait = False

            if self._is_emergency_stopped:
                self.stopped_or_failed.emit("🛑 Paro de Emergencia activado.")
                return

            if not self._is_running:
                self.stopped_or_failed.emit("Mecanizado interrumpido.")
                return

            if got_ok and is_move:
                self.current_x = target_x
                self.current_y = target_y
                self.position_updated.emit(self.current_x, self.current_y)

            self._update_progress(idx, total_lines, start_time)

        # Fin exitoso del trabajo: garantizar husillo apagado
        self.serial_mgr.send_line("M05")
        self._active_spindle_pwm = 0
        self.status_changed.emit("¡Mecanizado completado! Husillo apagado (M05).")
        self.finished_successfully.emit()

    def _update_progress(self, current: int, total: int, start_time: float):
        percent = (current / total) * 100.0
        elapsed = time.time() - start_time
        if current > 5 and elapsed > 0:
            lines_per_sec = current / elapsed
            rem_lines = total - current
            rem_sec = int(rem_lines / lines_per_sec) if lines_per_sec > 0 else 0
            mins, secs = divmod(rem_sec, 60)
            eta_str = f"{mins:02d}:{secs:02d}"
        else:
            eta_str = "--:--"

        self.progress_updated.emit(current, total, percent, eta_str)
