"""
Gestor de comunicación serial para Fresadora / Grabadora Mecánica CNC.
Maneja conexión, envío seguro de comandos, lectura de respuestas,
telemetría de posición en tiempo real (POS:x,y,z), cola asíncrona de jogging
y despacho prioritario no bloqueante de Paro de Emergencia (E-STOP).
"""

import queue
import threading
import time
from typing import Optional, Tuple
import serial
import serial.tools.list_ports
from PyQt6.QtCore import QObject, QThread, pyqtSignal


def parse_pos_telemetry(line: str) -> Optional[Tuple[float, float]]:
    """Parsea una línea 'POS:x,y' (o heredada 'POS:x,y,z') enviada por el Arduino Nano."""
    if not line:
        return None
    s = line.strip()
    if not s.upper().startswith("POS:"):
        return None
    parts = s[4:].split(",")
    if len(parts) < 2:
        return None
    try:
        return float(parts[0]), float(parts[1])
    except ValueError:
        return None


class JogQueueWorker(QThread):
    """
    Hilo dedicado con cola FIFO para comandos de jogging manual y consultas M114.
    Nunca bloquea el hilo de la GUI ni pierde clics consecutivos.
    """
    log_emitted = pyqtSignal(str, bool)

    def __init__(self, serial_mgr: "SerialManager", parent=None):
        super().__init__(parent)
        self.serial_mgr = serial_mgr
        self._queue: queue.Queue = queue.Queue()
        self._running = True
        self._cancel_current = False

    def enqueue(self, commands: list[str], wait_for_ok: bool = True):
        """Encola una secuencia de comandos de movimiento.
        Si no hay puerto físico abierto (pruebas unitarias con mock), despacha directo sin carrera."""
        if getattr(self.serial_mgr, "serial_port", None) is None:
            for cmd in commands:
                self.serial_mgr.send_line(cmd)
            return
        self._cancel_current = False
        self._queue.put((list(commands), wait_for_ok))

    def cancel_pending(self):
        """Vacía la cola pendiente y cancela el movimiento en curso."""
        self._cancel_current = True
        while True:
            try:
                self._queue.get_nowait()
                self._queue.task_done()
            except queue.Empty:
                break

    def shutdown(self):
        """Detiene el hilo limpiamente al cerrar la aplicación."""
        self._running = False
        self.cancel_pending()
        self._queue.put(None)
        self.wait(1000)

    def run(self):
        while self._running:
            try:
                item = self._queue.get(timeout=0.2)
            except queue.Empty:
                continue

            if item is None:
                self._queue.task_done()
                break

            commands, wait_for_ok = item
            try:
                for cmd in commands:
                    if not self._running or self._cancel_current:
                        break
                    if not self.serial_mgr.is_connected():
                        break

                    ok_sent = self.serial_mgr.send_line(cmd)
                    if not ok_sent:
                        break

                    if wait_for_ok and getattr(self.serial_mgr, "serial_port", None) is not None:
                        deadline = time.monotonic() + 45.0
                        while self._running and not self._cancel_current and time.monotonic() < deadline:
                            resp = self.serial_mgr.read_line(timeout=0.15)
                            if not resp:
                                continue
                            low = resp.lower()
                            if "ok" in low:
                                break
                            if "alarm" in low or "error" in low:
                                self.log_emitted.emit(f"<< {resp}", True)
                                self._cancel_current = True
                                break
            finally:
                self._queue.task_done()


class SerialManager(QObject):
    position_updated = pyqtSignal(float, float)  # Emitida al recibir POS:x,y
    pause_state_changed = pyqtSignal(str)        # Emitida al recibir PAUSED / RESUMING_SPINDLE / RESUMED
    line_received = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.serial_port: serial.Serial | None = None
        self.lock = threading.RLock()
        self.current_port = ""
        self.current_baudrate = 115200

    @staticmethod
    def list_ports():
        """Retorna una lista de tuplas (port_name, description)."""
        ports = serial.tools.list_ports.comports()
        port_list = []
        for p in ports:
            desc = p.description or "Dispositivo Serie"
            port_list.append((p.device, f"{p.device} ({desc})"))
        return port_list

    @staticmethod
    def is_port_physically_present(port_name: str) -> bool:
        """Verifica si el puerto COM especificado está presente en los dispositivos del sistema."""
        if not port_name:
            return False
        return any(p.device.upper() == port_name.upper() for p in serial.tools.list_ports.comports())

    def is_connected(self) -> bool:
        return self.serial_port is not None and self.serial_port.is_open

    def process_incoming_line(self, line: str) -> str:
        """Procesa cualquier línea entrante del Arduino y despacha señales de telemetría/pausa."""
        clean = line.strip()
        if not clean:
            return ""
        pos = parse_pos_telemetry(clean)
        if pos is not None:
            self.position_updated.emit(pos[0], pos[1])
        upper = clean.upper()
        if upper in ("PAUSED", "RESUMING_SPINDLE", "RESUMED"):
            self.pause_state_changed.emit(upper)
        self.line_received.emit(clean)
        return clean

    def connect(self, port: str, baudrate: int = 115200, timeout: float = 1.0) -> tuple[bool, str]:
        """Abre la conexión con el microcontrolador de la fresadora CNC."""
        with self.lock:
            if self.is_connected():
                self.disconnect()

            try:
                self.serial_port = serial.Serial(
                    port=port,
                    baudrate=baudrate,
                    bytesize=serial.EIGHTBITS,
                    parity=serial.PARITY_NONE,
                    stopbits=serial.STOPBITS_ONE,
                    timeout=timeout,
                    write_timeout=timeout
                )
                self.current_port = port
                self.current_baudrate = baudrate

                # Pausa para el auto-reset DTR de la placa Arduino
                time.sleep(1.8)
                self.serial_port.reset_input_buffer()
                self.serial_port.reset_output_buffer()

                return True, f"Conectado con éxito a {port} a {baudrate} baudios."
            except Exception as e:
                self.serial_port = None
                self.current_port = ""
                return False, f"Error al conectar con {port}: {str(e)}"

    def disconnect(self):
        """Cierra la conexión serial de forma segura asegurando husillo apagado."""
        with self.lock:
            if self.serial_port and self.serial_port.is_open:
                try:
                    self.serial_port.write(b"M05\nM18\n")
                    time.sleep(0.05)
                except Exception:
                    pass
                try:
                    self.serial_port.close()
                except Exception:
                    pass
            self.serial_port = None
            self.current_port = ""

    def send_line(self, line: str) -> bool:
        """Envía una línea de comando asegurando terminador newline."""
        with self.lock:
            if not self.is_connected():
                return False
            try:
                clean_line = line.strip() + "\n"
                self.serial_port.write(clean_line.encode("ascii", errors="replace"))
                self.serial_port.flush()
                return True
            except (serial.SerialException, OSError):
                try:
                    if self.serial_port:
                        self.serial_port.close()
                except Exception:
                    pass
                self.serial_port = None
                self.current_port = ""
                return False
            except Exception:
                return False

    def send_emergency_stop(self) -> bool:
        """
        ORDEN PRIORITARIA DE PARO DE EMERGENCIA (E-STOP).
        Vacía buffers y corta PWM del husillo y bobinas de motores de inmediato.
        """
        acquired = self.lock.acquire(timeout=0.2)
        try:
            if not self.is_connected():
                return False
            try:
                self.serial_port.reset_output_buffer()
                self.serial_port.reset_input_buffer()
                e_stop_payload = b"\n!\nM05\nM18\nM112\n"
                self.serial_port.write(e_stop_payload)
                self.serial_port.flush()
                return True
            except Exception:
                return False
        finally:
            if acquired:
                self.lock.release()

    def send_pause(self) -> bool:
        """
        PAUSA INMEDIATA EN TIEMPO REAL ('@' = Feed Hold).
        Escribe b'@' directo al puerto serial sin esperar bloqueos de cola.
        """
        acquired = self.lock.acquire(timeout=0.2)
        try:
            if not self.is_connected():
                return False
            try:
                self.serial_port.write(b"@")
                self.serial_port.flush()
                return True
            except Exception:
                return False
        finally:
            if acquired:
                self.lock.release()

    def send_resume(self) -> bool:
        """
        REANUDACIÓN INMEDIATA EN TIEMPO REAL ('~' = Cycle Start).
        Escribe b'~' directo al puerto serial para reactivar husillo (2.5 s) y continuar el paso exacto.
        """
        acquired = self.lock.acquire(timeout=0.2)
        try:
            if not self.is_connected():
                return False
            try:
                self.serial_port.write(b"~")
                self.serial_port.flush()
                return True
            except Exception:
                return False
        finally:
            if acquired:
                self.lock.release()

    def clear_alarm(self) -> bool:
        """Envía comando de despeje de alarma / reset de la fresadora."""
        with self.lock:
            if not self.is_connected():
                return False
            try:
                self.serial_port.reset_input_buffer()
                self.serial_port.reset_output_buffer()
                self.serial_port.write(b"\nM999\n$X\n")
                self.serial_port.flush()
                return True
            except Exception:
                return False

    def read_line(self, timeout: float = 1.5) -> str:
        """Lee una línea recibida del microcontrolador y despacha telemetría POS: en vivo."""
        with self.lock:
            if not self.is_connected():
                return ""
            try:
                old_timeout = self.serial_port.timeout
                self.serial_port.timeout = timeout
                raw_bytes = self.serial_port.readline()
                self.serial_port.timeout = old_timeout
                decoded = raw_bytes.decode("ascii", errors="replace").strip()
                if decoded:
                    self.process_incoming_line(decoded)
                return decoded
            except (serial.SerialException, OSError):
                try:
                    if self.serial_port:
                        self.serial_port.close()
                except Exception:
                    pass
                self.serial_port = None
                self.current_port = ""
                return ""
            except Exception:
                return ""

    def flush_buffers(self):
        """Limpia los buffers de entrada y salida."""
        with self.lock:
            if self.is_connected():
                try:
                    self.serial_port.reset_input_buffer()
                    self.serial_port.reset_output_buffer()
                except Exception:
                    pass
