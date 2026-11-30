"""
Diálogo modal de Configuración (SettingsDialog) para la Fresadora / Grabadora CNC 2D (XY).
Pestañas organizadas (sin Eje Z):
  • Pestaña 0 — 🔩 Biblioteca de Brocas & Husillo
  • Pestaña 1 — 📐 Mesa & OpenCV
  • Pestaña 2 — 🧭 Calibración de Ejes X/Y y Límites Físicos (28BYJ-48 / ULN2003)
"""

import os
import time
from PyQt6.QtWidgets import (
    QDialog, QVBoxLayout, QHBoxLayout, QGridLayout, QTabWidget,
    QGroupBox, QLabel, QPushButton, QComboBox, QSpinBox,
    QDoubleSpinBox, QSlider, QRadioButton, QCheckBox, QWidget,
    QDialogButtonBox, QMessageBox, QButtonGroup, QScrollArea, QFrame
)
from PyQt6.QtCore import Qt, QThread, pyqtSignal

from app.config_manager import (
    ConfigManager, ToolPreset, AxisLimits,
    STEPS_PER_REV, DEFAULT_SCREW_PITCH_MM,
    steps_per_mm_from_pitch,
    speed_percent_to_delay_us
)

# Constantes cinemáticas para motor 28BYJ-48 (2048 pasos = 1 vuelta = 360°)
STEPS_PER_DEGREE = STEPS_PER_REV / 360.0   # ~5.6888889 pasos/grado


class PerimeterTestThread(QThread):
    """
    Hilo no bloqueante de 1 solo ciclo (sin repetición) para probar los límites
    guardados mediante ida y vuelta independiente por cada motor (primero X, luego Y)
    con el husillo apagado (M05) y en modo absoluto (G90).
    """
    status_updated = pyqtSignal(str)
    position_updated = pyqtSignal(float, float)
    finished_ok = pyqtSignal()
    aborted = pyqtSignal(str)

    def __init__(self, serial_mgr, x_max_mm: float, y_max_mm: float, wait_for_ok: bool = True, pause_s: float = 0.4, parent=None):
        super().__init__(parent)
        self.serial_mgr = serial_mgr
        self.x_max_mm = float(x_max_mm)
        self.y_max_mm = float(y_max_mm)
        self.wait_for_ok = wait_for_ok
        self.pause_s = float(pause_s)
        self._abort_flag = False

    def abort(self):
        self._abort_flag = True

    def _wait_device_ok(self, max_wait_s: float = 120.0) -> bool:
        if not self.wait_for_ok or getattr(self.serial_mgr, "serial_port", None) is None:
            return not self._abort_flag

        deadline = time.monotonic() + max_wait_s
        while not self._abort_flag and time.monotonic() < deadline:
            if not self.serial_mgr.is_connected():
                return False
            resp = self.serial_mgr.read_line(timeout=0.15)
            if resp:
                low = resp.lower()
                if "ok" in low:
                    return True
                if "alarm" in low or "error" in low:
                    return False
        return not self._abort_flag

    def _sleep_interruptible(self, seconds: float) -> bool:
        if getattr(self.serial_mgr, "serial_port", None) is None or seconds <= 0:
            return not self._abort_flag
        end_t = time.monotonic() + seconds
        while not self._abort_flag and time.monotonic() < end_t:
            self.msleep(40)
        return not self._abort_flag

    def run(self):
        # Secuencia única (1 ciclo): M05 -> G90 -> Origen -> Ida/vuelta X -> Ida/vuelta Y
        sequence = [
            ("M05", None, None, 0.0, "Garantizando husillo apagado (M05)..."),
            ("G90", None, None, 0.0, "Activando modo de coordenadas absolutas (G90)..."),
            ("G00 X0.00 Y0.00", 0.0, 0.0, 0.0, "Yendo al origen (0.00, 0.00 mm)..."),
            (f"G00 X{self.x_max_mm:.2f}", self.x_max_mm, 0.0, self.pause_s, f"Prueba Eje X (ida): yendo a X={self.x_max_mm:.2f} mm..."),
            ("G00 X0.00", 0.0, 0.0, 0.0, "Prueba Eje X (vuelta): regresando a X=0.00 mm..."),
            (f"G00 Y{self.y_max_mm:.2f}", 0.0, self.y_max_mm, self.pause_s, f"Prueba Eje Y (ida): yendo a Y={self.y_max_mm:.2f} mm..."),
            ("G00 Y0.00", 0.0, 0.0, 0.0, "Prueba Eje Y (vuelta): regresando a Y=0.00 mm..."),
        ]

        for cmd, tx, ty, post_pause, msg in sequence:
            if self._abort_flag:
                self.aborted.emit("🛑 Prueba de límites abortada por Paro de Emergencia (E-STOP).")
                return
            if not (self.serial_mgr and self.serial_mgr.is_connected()):
                self.aborted.emit("⚠️ Conexión serial interrumpida durante la prueba de límites.")
                return

            self.status_updated.emit(msg)
            self.serial_mgr.send_line(cmd)

            if not self._wait_device_ok():
                if self._abort_flag:
                    self.aborted.emit("🛑 Prueba de límites abortada por Paro de Emergencia (E-STOP).")
                else:
                    self.aborted.emit("⚠️ Sin confirmación del controlador durante la prueba de límites.")
                return

            if tx is not None and ty is not None:
                self.position_updated.emit(tx, ty)

            if post_pause > 0.0 and not self._sleep_interruptible(post_pause):
                self.aborted.emit("🛑 Prueba de límites abortada por Paro de Emergencia (E-STOP).")
                return

        if self._abort_flag:
            self.aborted.emit("🛑 Prueba de límites abortada por Paro de Emergencia (E-STOP).")
            return

        self.finished_ok.emit()


class SettingsDialog(QDialog):
    """Ventana modal de configuración avanzada y calibración de ejes XY CNC."""

    settings_applied = pyqtSignal()

    def __init__(self, config_mgr: ConfigManager, serial_mgr=None, parent=None):
        super().__init__(parent)
        self.config_mgr = config_mgr
        self.serial_mgr = serial_mgr
        self.perimeter_thread: PerimeterTestThread | None = None
        self._position_synced_on_close = False

        # Recargar siempre desde config.json al abrir
        if os.path.exists(self.config_mgr.config_path):
            self.config_mgr.config = self.config_mgr.load()
        cfg = self.config_mgr.config

        # Inicializar contadores de calibración XY con la posición real actual del padre si existe
        self.calib_angle_step: float = 10.0
        spm = steps_per_mm_from_pitch(getattr(cfg, "screw_pitch_mm", DEFAULT_SCREW_PITCH_MM))
        init_x = float(getattr(parent, "machine_x", 0.0)) if parent is not None else 0.0
        init_y = float(getattr(parent, "machine_y", 0.0)) if parent is not None else 0.0
        self.calib_pos_mm = {'X': init_x, 'Y': init_y}
        self.calib_pos_steps = {'X': round(init_x * spm), 'Y': round(init_y * spm)}
        self.calib_pos_deg = {
            'X': round((self.calib_pos_steps['X'] / STEPS_PER_REV) * 360.0, 2),
            'Y': round((self.calib_pos_steps['Y'] / STEPS_PER_REV) * 360.0, 2),
        }

        self.setWindowTitle("⚙ Configuración de la Fresadora CNC (2D XY)")
        self.setMinimumSize(850, 700)
        self.resize(900, 760)
        self.setModal(True)

        # Centrar respecto a MainWindow
        if parent is not None:
            parent_center = parent.frameGeometry().center()
            dlg_geo = self.frameGeometry()
            dlg_geo.moveCenter(parent_center)
            self.move(dlg_geo.topLeft())

        # Heredar icono de la aplicación
        if parent is not None and not parent.windowIcon().isNull():
            self.setWindowIcon(parent.windowIcon())
        else:
            from PyQt6.QtWidgets import QApplication
            app_inst = QApplication.instance()
            if app_inst is not None and not app_inst.windowIcon().isNull():
                self.setWindowIcon(app_inst.windowIcon())

        root = QVBoxLayout(self)
        root.setSpacing(10)
        root.setContentsMargins(14, 12, 14, 12)

        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_tools_tab(cfg), "🔩 Biblioteca de Brocas & Husillo")
        self.tabs.addTab(self._build_cv_tab(cfg), "📐 Mesa & OpenCV")
        self.tabs.addTab(self._build_calib_tab(cfg), "🧭 Calibración de Ejes y Límites")
        root.addWidget(self.tabs, 1)

        btn_box = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel
        )
        btn_box.button(QDialogButtonBox.StandardButton.Ok).setText("💾 Guardar")
        btn_box.button(QDialogButtonBox.StandardButton.Cancel).setText("✖ Cancelar")
        btn_box.accepted.connect(self._on_accept)
        btn_box.rejected.connect(self.reject)
        root.addWidget(btn_box)

    def set_active_tab(self, index: int):
        """Permite abrir directamente una pestaña específica del diálogo modal."""
        if 0 <= index < self.tabs.count():
            self.tabs.setCurrentIndex(index)

    # =========================================================================
    # PESTAÑA 0: BIBLIOTECA DE BROCAS Y DWELL DE HUSILLO
    # =========================================================================
    def _build_tools_tab(self, cfg) -> QWidget:
        w = QWidget()
        layout = QVBoxLayout(w)
        layout.setSpacing(12)
        layout.setContentsMargins(12, 12, 12, 12)

        grp = QGroupBox("Presets de Herramientas (Brocas Intercambiables)")
        v = QVBoxLayout(grp)

        h_sel = QHBoxLayout()
        h_sel.addWidget(QLabel("Herramienta activa:"))
        self.combo_tools = QComboBox()
        self.combo_tools.addItems(["Broca 1.0 mm", "Broca 1.5 mm", "Broca 2.5 mm", "Personalizada"])
        idx = self.combo_tools.findText(cfg.selected_tool)
        if idx >= 0:
            self.combo_tools.setCurrentIndex(idx)
        self.combo_tools.currentIndexChanged.connect(self._on_tool_selected)
        h_sel.addWidget(self.combo_tools, 1)
        v.addLayout(h_sel)

        grid = QGridLayout()
        grid.setSpacing(8)

        grid.addWidget(QLabel("Diámetro (mm):"), 0, 0)
        self.spin_tool_dia = QDoubleSpinBox()
        self.spin_tool_dia.setDecimals(3)
        self.spin_tool_dia.setRange(0.1, 25.0)
        self.spin_tool_dia.setSingleStep(0.1)
        grid.addWidget(self.spin_tool_dia, 0, 1)

        grid.addWidget(QLabel("Velocidad Spindle (PWM 0-255):"), 0, 2)
        self.spin_tool_pwm = QSpinBox()
        self.spin_tool_pwm.setRange(0, 255)
        grid.addWidget(self.spin_tool_pwm, 0, 3)

        grid.addWidget(QLabel("Avance XY (mm/min):"), 1, 0)
        self.spin_tool_feed = QDoubleSpinBox()
        self.spin_tool_feed.setRange(10.0, 3000.0)
        grid.addWidget(self.spin_tool_feed, 1, 1)

        v.addLayout(grid)

        self.btn_save_preset = QPushButton("💾 Guardar Preset Actual en config.json")
        self.btn_save_preset.setObjectName("btn_primary")
        self.btn_save_preset.clicked.connect(self._save_preset)
        v.addWidget(self.btn_save_preset)

        grp_dwell = QGroupBox("Ciclo de Aceleración del Husillo DC (L298N)")
        h_dwell = QHBoxLayout(grp_dwell)
        h_dwell.addWidget(QLabel("Dwell Aceleración Spindle (Spin-up s):"))
        self.spin_spin_up_dwell = QDoubleSpinBox()
        self.spin_spin_up_dwell.setRange(1.0, 5.0)
        self.spin_spin_up_dwell.setSingleStep(0.5)
        self.spin_spin_up_dwell.setValue(cfg.spin_up_dwell_sec)
        self.spin_spin_up_dwell.setToolTip("Pausa no bloqueante para estabilizar RPM completas antes de iniciar el corte")
        h_dwell.addWidget(self.spin_spin_up_dwell)
        h_dwell.addStretch()

        layout.addWidget(grp)
        layout.addWidget(grp_dwell)
        layout.addStretch()

        self._load_tool_into_fields(self.config_mgr.get_tool(cfg.selected_tool))
        return w

    def _on_tool_selected(self, _):
        name = self.combo_tools.currentText()
        self._load_tool_into_fields(self.config_mgr.get_tool(name))

    def _load_tool_into_fields(self, tool: ToolPreset):
        self.spin_tool_dia.setValue(tool.diameter_mm)
        self.spin_tool_pwm.setValue(tool.spindle_pwm)
        self.spin_tool_feed.setValue(tool.feedrate_xy)

    def _save_preset(self):
        name = self.combo_tools.currentText()
        tool = ToolPreset(
            name=name,
            diameter_mm=self.spin_tool_dia.value(),
            spindle_pwm=self.spin_tool_pwm.value(),
            feedrate_xy=self.spin_tool_feed.value(),
        )
        self.config_mgr.set_tool(tool)
        QMessageBox.information(self, "Preset Guardado", f"Los parámetros de '{name}' se guardaron en config.json.")

    # =========================================================================
    # PESTAÑA 1: DIMENSIONES Y OPENCV
    # =========================================================================
    def _build_cv_tab(self, cfg) -> QWidget:
        w = QWidget()
        layout = QVBoxLayout(w)
        layout.setSpacing(12)
        layout.setContentsMargins(12, 12, 12, 12)

        grp = QGroupBox("Dimensiones de la Mesa de Trabajo (XY) y Detección de Bordes (OpenCV)")
        grid = QGridLayout(grp)
        grid.setSpacing(8)

        grid.addWidget(QLabel("Ancho X (mm):"), 0, 0)
        self.spin_w = QDoubleSpinBox()
        self.spin_w.setDecimals(4)
        self.spin_w.setRange(0.01, max(0.01, cfg.axis_limits.x_max_mm))
        self.spin_w.setValue(min(cfg.work_width_mm, cfg.axis_limits.x_max_mm))
        grid.addWidget(self.spin_w, 0, 1)

        grid.addWidget(QLabel("Alto Y (mm):"), 0, 2)
        self.spin_h = QDoubleSpinBox()
        self.spin_h.setDecimals(4)
        self.spin_h.setRange(0.01, max(0.01, cfg.axis_limits.y_max_mm))
        self.spin_h.setValue(min(cfg.work_height_mm, cfg.axis_limits.y_max_mm))
        grid.addWidget(self.spin_h, 0, 3)

        self.chk_aspect = QCheckBox("Bloquear proporción de aspecto")
        self.chk_aspect.setChecked(True)
        grid.addWidget(self.chk_aspect, 1, 0, 1, 2)

        self.chk_invert = QCheckBox("Invertir colores de la imagen")
        grid.addWidget(self.chk_invert, 1, 2, 1, 2)

        self.lbl_canny_min = QLabel("Canny Min (50):")
        grid.addWidget(self.lbl_canny_min, 2, 0)
        self.slider_canny_min = QSlider(Qt.Orientation.Horizontal)
        self.slider_canny_min.setRange(5, 250)
        self.slider_canny_min.setValue(50)
        self.slider_canny_min.valueChanged.connect(lambda v: self.lbl_canny_min.setText(f"Canny Min ({v}):"))
        grid.addWidget(self.slider_canny_min, 2, 1)

        self.lbl_canny_max = QLabel("Canny Max (150):")
        grid.addWidget(self.lbl_canny_max, 2, 2)
        self.slider_canny_max = QSlider(Qt.Orientation.Horizontal)
        self.slider_canny_max.setRange(10, 255)
        self.slider_canny_max.setValue(150)
        self.slider_canny_max.valueChanged.connect(lambda v: self.lbl_canny_max.setText(f"Canny Max ({v}):"))
        grid.addWidget(self.slider_canny_max, 2, 3)

        layout.addWidget(grp)
        layout.addStretch()
        return w

    # =========================================================================
    # PESTAÑA 2: 🧭 CALIBRACIÓN ANGULAR Y LÍMITES FÍSICOS (SOLO X e Y)
    # =========================================================================
    def _build_calib_tab(self, cfg) -> QWidget:
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        container = QWidget()
        layout = QVBoxLayout(container)
        layout.setSpacing(12)
        layout.setContentsMargins(16, 16, 16, 16)

        # 0. Botón de Paro de Emergencia (E-STOP)
        self.btn_calib_estop = QPushButton("🛑 PARO DE EMERGENCIA / E-STOP (ESC)")
        self.btn_calib_estop.setObjectName("btn_estop")
        self.btn_calib_estop.setMinimumHeight(44)
        self.btn_calib_estop.setToolTip("Corta el husillo y detiene todos los motores de inmediato (tecla Escape)")
        self.btn_calib_estop.clicked.connect(lambda: self._trigger_emergency_stop())
        layout.addWidget(self.btn_calib_estop)

        # 1. Velocidad de Motores Paso a Paso
        grp_speed = QGroupBox("⚡ Velocidad Motores Paso a Paso (28BYJ-48 / ULN2003)")
        v_speed = QVBoxLayout(grp_speed)

        h_speed = QHBoxLayout()
        self.slider_speed = QSlider(Qt.Orientation.Horizontal)
        self.slider_speed.setRange(5, 100)
        curr_speed = getattr(cfg, "stepper_speed_percent", 60)
        self.slider_speed.setValue(curr_speed)
        self.slider_speed.setTickPosition(QSlider.TickPosition.TicksBelow)
        self.slider_speed.setTickInterval(10)

        self.lbl_speed_val = QLabel()
        self.lbl_speed_val.setStyleSheet("font-weight: bold; color: #38bdf8; min-width: 250px;")
        curr_delay = getattr(cfg, "step_delay_us", speed_percent_to_delay_us(curr_speed))
        self._update_speed_label(curr_speed, curr_delay)
        self.slider_speed.valueChanged.connect(self._on_speed_slider_changed)

        h_speed.addWidget(QLabel("5% (Lento)"))
        h_speed.addWidget(self.slider_speed, 1)
        h_speed.addWidget(QLabel("100% (Máx)"))
        h_speed.addWidget(self.lbl_speed_val)
        v_speed.addLayout(h_speed)

        lbl_speed_note = QLabel(
            "💡 Mapeo: 5% = 7500 µs (Muy lento/preciso) ➔ 100% = 1150 µs (Máxima velocidad segura sin pérdida de pasos)."
        )
        lbl_speed_note.setStyleSheet("color: #71717a; font-size: 11px;")
        v_speed.addWidget(lbl_speed_note)
        layout.addWidget(grp_speed)

        # 1B. Paso de Tornillo / Relación Lineal
        grp_pitch = QGroupBox("🔩 Relación de Transmisión Lineal (Paso de Tornillo)")
        h_pitch = QHBoxLayout(grp_pitch)
        h_pitch.addWidget(QLabel("Avance por vuelta (2048 pasos):"))
        self.spin_screw_pitch = QDoubleSpinBox()
        self.spin_screw_pitch.setDecimals(3)
        self.spin_screw_pitch.setRange(0.05, 50.0)
        self.spin_screw_pitch.setSingleStep(0.05)
        self.spin_screw_pitch.setSuffix(" mm/vuelta")
        curr_pitch = getattr(cfg, "screw_pitch_mm", DEFAULT_SCREW_PITCH_MM)
        self.spin_screw_pitch.setValue(curr_pitch)
        self.lbl_steps_per_mm_info = QLabel(f"≈ {steps_per_mm_from_pitch(curr_pitch):.2f} pasos/mm")
        self.lbl_steps_per_mm_info.setStyleSheet("color: #38bdf8; font-weight: 600;")
        self.spin_screw_pitch.valueChanged.connect(self._on_screw_pitch_changed)
        h_pitch.addWidget(self.spin_screw_pitch)
        h_pitch.addWidget(self.lbl_steps_per_mm_info)
        h_pitch.addStretch()
        layout.addWidget(grp_pitch)

        # 2. Selector de Incremento Angular y Modo Libre
        grp_inc = QGroupBox("Paso de Calibración Angular (28BYJ-48: 2048 pasos/vuelta)")
        v_inc = QVBoxLayout(grp_inc)

        h_step = QHBoxLayout()
        self.rb_step_10 = QRadioButton("10° (Aproximación rápida)")
        self.rb_step_5 = QRadioButton("5° (Ajuste medio)")
        self.rb_step_1 = QRadioButton("1° (Ajuste fino)")
        self.rb_step_custom = QRadioButton("Personalizado:")
        self.rb_step_10.setChecked(True)

        self.spin_custom_deg = QDoubleSpinBox()
        self.spin_custom_deg.setRange(0.5, 36000.0)
        self.spin_custom_deg.setSingleStep(10.0)
        self.spin_custom_deg.setValue(90.0)
        self.spin_custom_deg.setDecimals(1)
        self.spin_custom_deg.setSuffix(" °")
        self.spin_custom_deg.setEnabled(False)
        self.spin_custom_deg.setFixedWidth(105)

        self.bg_steps = QButtonGroup(self)
        for rb in [self.rb_step_10, self.rb_step_5, self.rb_step_1, self.rb_step_custom]:
            self.bg_steps.addButton(rb)

        self.rb_step_10.toggled.connect(lambda checked: checked and self._on_calib_step_changed(10.0))
        self.rb_step_5.toggled.connect(lambda checked: checked and self._on_calib_step_changed(5.0))
        self.rb_step_1.toggled.connect(lambda checked: checked and self._on_calib_step_changed(1.0))
        self.rb_step_custom.toggled.connect(self._on_custom_step_toggled)
        self.spin_custom_deg.valueChanged.connect(self._on_custom_spin_changed)

        h_step.addWidget(self.rb_step_10)
        h_step.addWidget(self.rb_step_5)
        h_step.addWidget(self.rb_step_1)
        h_step.addWidget(self.rb_step_custom)
        h_step.addWidget(self.spin_custom_deg)
        h_step.addStretch()
        v_inc.addLayout(h_step)

        self.chk_free_mode = QCheckBox("🔓 Modo Libre: Ignorar límites actuales durante calibración")
        self.chk_free_mode.setChecked(True)
        self.chk_free_mode.setStyleSheet("color: #38bdf8; font-weight: 600;")
        v_inc.addWidget(self.chk_free_mode)
        layout.addWidget(grp_inc)

        # --- EJE X ---
        grp_x = QGroupBox("Eje X (Carro Horizontal — ULN2003: D2, D3, D4, D5)")
        v_x = QVBoxLayout(grp_x)

        self.lbl_readout_x = QLabel(self._format_readout('X'))
        self.lbl_readout_x.setStyleSheet(
            "background-color: #0d1117; color: #38bdf8; font-family: monospace; "
            "font-size: 13px; font-weight: bold; padding: 7px; border-radius: 5px; border: 1px solid #30363d;"
        )
        v_x.addWidget(self.lbl_readout_x)

        h_btn_x = QHBoxLayout()
        self.btn_x_neg = QPushButton("◀ Retroceder (-10°)")
        self.btn_x_pos = QPushButton("Avanzar (+10°) ▶")
        for b in [self.btn_x_neg, self.btn_x_pos]:
            b.setAutoRepeat(True)
            b.setAutoRepeatInterval(150)
            b.setAutoRepeatDelay(300)

        self.btn_x_neg.clicked.connect(lambda: self._jog_calib('X', -1))
        self.btn_x_pos.clicked.connect(lambda: self._jog_calib('X', +1))

        self.btn_zero_x = QPushButton("📍 Cero X")
        self.btn_zero_x.clicked.connect(lambda: self._zero_axis('X'))

        self.btn_limit_x = QPushButton("🛑 Fijar Límite Máx X")
        self.btn_limit_x.setObjectName("btn_warning")
        self.btn_limit_x.clicked.connect(lambda: self._set_axis_max_limit('X'))

        h_btn_x.addWidget(self.btn_x_neg, 2)
        h_btn_x.addWidget(self.btn_x_pos, 2)
        h_btn_x.addWidget(self.btn_zero_x, 1)
        h_btn_x.addWidget(self.btn_limit_x, 2)
        v_x.addLayout(h_btn_x)
        layout.addWidget(grp_x)

        # --- EJE Y ---
        grp_y = QGroupBox("Eje Y (Carro Longitudinal — ULN2003: D6, D7, D8, D9)")
        v_y = QVBoxLayout(grp_y)

        self.lbl_readout_y = QLabel(self._format_readout('Y'))
        self.lbl_readout_y.setStyleSheet(
            "background-color: #0d1117; color: #38bdf8; font-family: monospace; "
            "font-size: 13px; font-weight: bold; padding: 7px; border-radius: 5px; border: 1px solid #30363d;"
        )
        v_y.addWidget(self.lbl_readout_y)

        h_btn_y = QHBoxLayout()
        self.btn_y_neg = QPushButton("◀ Retroceder (-10°)")
        self.btn_y_pos = QPushButton("Avanzar (+10°) ▶")
        for b in [self.btn_y_neg, self.btn_y_pos]:
            b.setAutoRepeat(True)
            b.setAutoRepeatInterval(150)
            b.setAutoRepeatDelay(300)

        self.btn_y_neg.clicked.connect(lambda: self._jog_calib('Y', -1))
        self.btn_y_pos.clicked.connect(lambda: self._jog_calib('Y', +1))

        self.btn_zero_y = QPushButton("📍 Cero Y")
        self.btn_zero_y.clicked.connect(lambda: self._zero_axis('Y'))

        self.btn_limit_y = QPushButton("🛑 Fijar Límite Máx Y")
        self.btn_limit_y.setObjectName("btn_warning")
        self.btn_limit_y.clicked.connect(lambda: self._set_axis_max_limit('Y'))

        h_btn_y.addWidget(self.btn_y_neg, 2)
        h_btn_y.addWidget(self.btn_y_pos, 2)
        h_btn_y.addWidget(self.btn_zero_y, 1)
        h_btn_y.addWidget(self.btn_limit_y, 2)
        v_y.addLayout(h_btn_y)
        layout.addWidget(grp_y)

        # 3. Gestión Global de Límites y Prueba de Zona (Ida y vuelta independiente X e Y)
        grp_actions = QGroupBox("Gestión Global de Límites XY y Origen Físico")
        v_act = QVBoxLayout(grp_actions)

        h_act = QHBoxLayout()
        self.btn_zero_all = QPushButton("📍 Fijar INICIO XY (0° / 0 mm)")
        self.btn_zero_all.setObjectName("btn_primary")
        self.btn_zero_all.clicked.connect(lambda: self._zero_all_axes())

        self.btn_set_all_limits = QPushButton("🛑 Fijar Posición Actual como LÍMITE MÁXIMO")
        self.btn_set_all_limits.setObjectName("btn_danger")
        self.btn_set_all_limits.clicked.connect(lambda: self._set_all_max_limits())

        self.btn_apply_std_area = QPushButton("📐 Aplicar Área Estándar 50×60 mm")
        self.btn_apply_std_area.setObjectName("btn_warning")
        self.btn_apply_std_area.clicked.connect(lambda: self._apply_standard_area_50x60())

        h_act.addWidget(self.btn_zero_all)
        h_act.addWidget(self.btn_set_all_limits)
        h_act.addWidget(self.btn_apply_std_area)
        v_act.addLayout(h_act)

        # Botón único de prueba de límites (1 ciclo: ida/vuelta X, luego ida/vuelta Y)
        self.btn_test_limits = QPushButton("🔲 Probar Zona de Operación (Ida y Vuelta X / Y)")
        self.btn_test_limits.setObjectName("btn_primary")
        self.btn_test_limits.setMinimumHeight(38)
        self.btn_test_limits.setToolTip(
            "Ejecuta un único ciclo de ida y vuelta en el Eje X y luego en el Eje Y (husillo apagado)"
        )
        self.btn_test_limits.clicked.connect(self._on_test_limits_clicked)
        v_act.addWidget(self.btn_test_limits)

        self.lbl_perimeter_status = QLabel("Estado de prueba de zona: Listo para verificar límites X e Y.")
        self.lbl_perimeter_status.setStyleSheet(
            "background-color: #0d1117; color: #93c5fd; font-size: 12px; font-weight: 600; "
            "padding: 7px 10px; border-radius: 5px; border: 1px solid #30363d;"
        )
        v_act.addWidget(self.lbl_perimeter_status)

        grid_lim = QGridLayout()
        grid_lim.setSpacing(8)
        limits = cfg.axis_limits

        grid_lim.addWidget(QLabel("Límite X guardado:"), 0, 0)
        self.spin_lim_x_mm = QDoubleSpinBox()
        self.spin_lim_x_mm.setDecimals(4)
        self.spin_lim_x_mm.setRange(0.01, 2000.0)
        self.spin_lim_x_mm.setSuffix(" mm")
        self.spin_lim_x_mm.setValue(limits.x_max_mm)
        self.spin_lim_x_mm.valueChanged.connect(lambda v: self._on_saved_limit_spin_edited('X', v))
        grid_lim.addWidget(self.spin_lim_x_mm, 0, 1)

        grid_lim.addWidget(QLabel("Límite Y guardado:"), 0, 2)
        self.spin_lim_y_mm = QDoubleSpinBox()
        self.spin_lim_y_mm.setDecimals(4)
        self.spin_lim_y_mm.setRange(0.01, 2000.0)
        self.spin_lim_y_mm.setSuffix(" mm")
        self.spin_lim_y_mm.setValue(limits.y_max_mm)
        self.spin_lim_y_mm.valueChanged.connect(lambda v: self._on_saved_limit_spin_edited('Y', v))
        grid_lim.addWidget(self.spin_lim_y_mm, 0, 3)

        v_act.addLayout(grid_lim)

        self.lbl_saved_limits = QLabel(self._format_saved_limits_text())
        self.lbl_saved_limits.setStyleSheet("color: #a1a1aa; font-size: 11px; margin-top: 4px;")
        v_act.addWidget(self.lbl_saved_limits)

        layout.addWidget(grp_actions)
        layout.addStretch()

        scroll.setWidget(container)
        return scroll

    # =========================================================================
    # CINEMÁTICA DE PASO DE TORNILLO Y LÍMITES EDITABLES
    # =========================================================================
    def _get_steps_per_mm(self) -> float:
        pitch = (
            self.spin_screw_pitch.value()
            if hasattr(self, "spin_screw_pitch")
            else getattr(self.config_mgr.config, "screw_pitch_mm", DEFAULT_SCREW_PITCH_MM)
        )
        return steps_per_mm_from_pitch(pitch)

    def _on_screw_pitch_changed(self, val: float):
        spm = steps_per_mm_from_pitch(val)
        if hasattr(self, "lbl_steps_per_mm_info"):
            self.lbl_steps_per_mm_info.setText(f"≈ {spm:.2f} pasos/mm")
        self.config_mgr.config.screw_pitch_mm = val
        for ax in ['X', 'Y']:
            self.calib_pos_mm[ax] = self.calib_pos_steps[ax] / spm
            self._update_readout_label(ax)
        self.config_mgr.save()
        self._sync_pitch_to_firmware()
        self._refresh_saved_limits_label()

    def _on_saved_limit_spin_edited(self, axis: str, val_mm: float):
        spm = self._get_steps_per_mm()
        steps = max(1, round(val_mm * spm))
        deg = round((steps / STEPS_PER_REV) * 360.0, 2)
        cfg = self.config_mgr.config
        limits = cfg.axis_limits

        if axis == 'X':
            limits.x_max_mm = val_mm
            limits.x_max_steps = steps
            limits.x_max_deg = deg
            cfg.work_width_mm = val_mm
            if hasattr(self, 'spin_w'):
                self.spin_w.blockSignals(True)
                self.spin_w.setMaximum(max(0.01, val_mm))
                self.spin_w.setValue(val_mm)
                self.spin_w.blockSignals(False)
        elif axis == 'Y':
            limits.y_max_mm = val_mm
            limits.y_max_steps = steps
            limits.y_max_deg = deg
            cfg.work_height_mm = val_mm
            if hasattr(self, 'spin_h'):
                self.spin_h.blockSignals(True)
                self.spin_h.setMaximum(max(0.01, val_mm))
                self.spin_h.setValue(val_mm)
                self.spin_h.blockSignals(False)

        self.config_mgr.save()
        self._sync_limits_to_firmware()
        self._refresh_saved_limits_label()
        self.settings_applied.emit()

    # =========================================================================
    # VELOCIDAD DE MOTORES Y PASO ANGULAR
    # =========================================================================
    def _update_speed_label(self, percent: int, delay_us: int):
        category = "Rápido" if percent >= 80 else ("Medio" if percent >= 45 else "Lento/Preciso")
        self.lbl_speed_val.setText(f"{percent}% ({category} - {delay_us} µs/paso)")

    def _on_speed_slider_changed(self, val: int):
        delay_us = speed_percent_to_delay_us(val)
        self._update_speed_label(val, delay_us)
        if self.serial_mgr and self.serial_mgr.is_connected():
            self.serial_mgr.send_line(f"CAL:SPEED,{delay_us}")

    def _on_custom_step_toggled(self, checked: bool):
        self.spin_custom_deg.setEnabled(checked)
        if checked:
            self._on_calib_step_changed(self.spin_custom_deg.value())

    def _on_custom_spin_changed(self, val: float):
        if self.rb_step_custom.isChecked():
            self._on_calib_step_changed(val)

    def _on_calib_step_changed(self, step: float):
        self.calib_angle_step = step
        sign_str = f"{step:g}°"
        self.btn_x_neg.setText(f"◀ Retroceder (-{sign_str})")
        self.btn_x_pos.setText(f"Avanzar (+{sign_str}) ▶")
        self.btn_y_neg.setText(f"◀ Retroceder (-{sign_str})")
        self.btn_y_pos.setText(f"Avanzar (+{sign_str}) ▶")

    # =========================================================================
    # PRUEBA DE LÍMITES (1 CICLO ÚNICO: IDA/VUELTA X, LUEGO IDA/VUELTA Y)
    # =========================================================================
    def _on_test_limits_clicked(self):
        self._start_perimeter_test(confirm_dialog=True)

    def _start_perimeter_test(self, confirm_dialog: bool = True) -> bool:
        if self.perimeter_thread is not None and self.perimeter_thread.isRunning():
            return False

        if not (self.serial_mgr and self.serial_mgr.is_connected()):
            if confirm_dialog:
                QMessageBox.warning(
                    self, "Sin Conexión",
                    "Conecta primero el puerto serie de la fresadora CNC antes de probar los límites."
                )
            return False

        if os.path.exists(self.config_mgr.config_path):
            self.config_mgr.config = self.config_mgr.load()
        limits = self.config_mgr.config.axis_limits

        self._sync_pitch_to_firmware()
        self._sync_limits_to_firmware()

        if confirm_dialog:
            reply = QMessageBox.question(
                self,
                "Confirmar Prueba de Límites (Ida y Vuelta X / Y)",
                f"Se realizará una prueba única en vacío (husillo apagado):\n"
                f"1. Origen (0, 0)\n"
                f"2. Eje X: ida hasta {limits.x_max_mm:.2f} mm y vuelta a 0.00 mm\n"
                f"3. Eje Y: ida hasta {limits.y_max_mm:.2f} mm y vuelta a 0.00 mm\n\n"
                f"Verifica que la broca esté sin obstáculos. ¿Deseas iniciar?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No
            )
            if reply != QMessageBox.StandardButton.Yes:
                return False

        self.btn_test_limits.setEnabled(False)
        self.lbl_perimeter_status.setStyleSheet(
            "background-color: #0d1117; color: #38bdf8; font-size: 12px; font-weight: 600; "
            "padding: 7px 10px; border-radius: 5px; border: 1px solid #30363d;"
        )
        self.lbl_perimeter_status.setText("Iniciando prueba de límites (ida y vuelta X e Y)...")

        self.perimeter_thread = PerimeterTestThread(
            self.serial_mgr,
            limits.x_max_mm,
            limits.y_max_mm,
            parent=self
        )
        self.perimeter_thread.status_updated.connect(self._on_perimeter_status)
        self.perimeter_thread.position_updated.connect(self._on_perimeter_position)
        self.perimeter_thread.finished_ok.connect(self._on_perimeter_finished)
        self.perimeter_thread.aborted.connect(self._on_perimeter_aborted)
        self.perimeter_thread.start()
        return True

    def _on_perimeter_status(self, msg: str):
        if hasattr(self, "lbl_perimeter_status"):
            self.lbl_perimeter_status.setText(msg)

    def _on_perimeter_position(self, x: float, y: float):
        spm = self._get_steps_per_mm()
        self.calib_pos_mm['X'] = x
        self.calib_pos_mm['Y'] = y
        self.calib_pos_steps['X'] = round(x * spm)
        self.calib_pos_steps['Y'] = round(y * spm)
        self.calib_pos_deg['X'] = round((self.calib_pos_steps['X'] / STEPS_PER_REV) * 360.0, 2)
        self.calib_pos_deg['Y'] = round((self.calib_pos_steps['Y'] / STEPS_PER_REV) * 360.0, 2)
        self._update_readout_label('X')
        self._update_readout_label('Y')

        parent = self.parent()
        if parent is not None and hasattr(parent, "_update_tool_position"):
            parent._update_tool_position(x, y, sync_target=True)

    def _on_perimeter_finished(self):
        if hasattr(self, "btn_test_limits"):
            self.btn_test_limits.setEnabled(True)
        if hasattr(self, "lbl_perimeter_status"):
            self.lbl_perimeter_status.setStyleSheet(
                "background-color: #052e16; color: #4ade80; font-size: 12px; font-weight: 700; "
                "padding: 7px 10px; border-radius: 5px; border: 1px solid #16a34a;"
            )
            self.lbl_perimeter_status.setText("✅ Prueba de límites completada (ida y vuelta X e Y)")

    def _on_perimeter_aborted(self, reason: str):
        if hasattr(self, "btn_test_limits"):
            self.btn_test_limits.setEnabled(True)
        if hasattr(self, "lbl_perimeter_status"):
            self.lbl_perimeter_status.setStyleSheet(
                "background-color: #450a0a; color: #fca5a5; font-size: 12px; font-weight: 700; "
                "padding: 7px 10px; border-radius: 5px; border: 1px solid #dc2626;"
            )
            self.lbl_perimeter_status.setText(reason)

    # =========================================================================
    # PARO DE EMERGENCIA (E-STOP)
    # =========================================================================
    def _trigger_emergency_stop(self, show_dialog: bool = True):
        if self.perimeter_thread is not None and self.perimeter_thread.isRunning():
            self.perimeter_thread.abort()

        if self.serial_mgr and self.serial_mgr.is_connected():
            self.serial_mgr.send_emergency_stop()

        parent = self.parent()
        if parent and hasattr(parent, '_trigger_emergency_stop'):
            parent._trigger_emergency_stop()

        if show_dialog:
            QMessageBox.critical(
                self,
                "🛑 PARO DE EMERGENCIA ACTIVADO",
                "¡Paro de Emergencia ejecutado!\nSe enviaron comandos de parada inmediata al controlador CNC."
            )

    def keyPressEvent(self, event):
        if event.key() == Qt.Key.Key_Escape:
            self._trigger_emergency_stop()
            event.accept()
            return
        super().keyPressEvent(event)

    # =========================================================================
    # MOVIMIENTO ANGULAR LIBRE Y CAPTURA DE LÍMITES (SOLO X e Y)
    # =========================================================================
    def _jog_calib(self, axis: str, direction: int):
        if axis not in ('X', 'Y'):
            return
        delta_deg = direction * self.calib_angle_step
        self.calib_pos_deg[axis] += delta_deg
        delta_steps = round(delta_deg * STEPS_PER_DEGREE)
        self.calib_pos_steps[axis] += delta_steps
        self.calib_pos_mm[axis] = self.calib_pos_steps[axis] / self._get_steps_per_mm()
        self._update_readout_label(axis)

        if self.serial_mgr and self.serial_mgr.is_connected():
            self.serial_mgr.send_line(f"CAL:DEG,{axis},{delta_deg:.1f}")

    def _format_readout(self, axis: str) -> str:
        deg = self.calib_pos_deg[axis]
        vueltas = deg / 360.0
        pasos = self.calib_pos_steps[axis]
        mm = self.calib_pos_mm[axis]
        return f"Eje {axis}: {deg:+.1f}° ({vueltas:+.2f} vueltas)  |  {pasos:+d} pasos  |  {mm:+.2f} mm"

    def _update_readout_label(self, axis: str):
        text = self._format_readout(axis)
        if axis == 'X' and hasattr(self, 'lbl_readout_x'):
            self.lbl_readout_x.setText(text)
        elif axis == 'Y' and hasattr(self, 'lbl_readout_y'):
            self.lbl_readout_y.setText(text)

    def _zero_axis(self, axis: str):
        if axis not in ('X', 'Y'):
            return
        self.calib_pos_deg[axis] = 0.0
        self.calib_pos_steps[axis] = 0
        self.calib_pos_mm[axis] = 0.0
        self._update_readout_label(axis)

        if hasattr(self, 'spin_screw_pitch'):
            self.config_mgr.config.screw_pitch_mm = self.spin_screw_pitch.value()
        self.config_mgr.save()

        if self.serial_mgr and self.serial_mgr.is_connected():
            self.serial_mgr.send_line(f"CAL:ZERO,{axis}")

        parent = self.parent()
        if parent and hasattr(parent, '_sync_zero_from_calibration'):
            parent._sync_zero_from_calibration(axis)

    def _zero_all_axes(self, show_dialog: bool = True):
        for ax in ['X', 'Y']:
            self.calib_pos_deg[ax] = 0.0
            self.calib_pos_steps[ax] = 0
            self.calib_pos_mm[ax] = 0.0
            self._update_readout_label(ax)

        if hasattr(self, 'spin_screw_pitch'):
            self.config_mgr.config.screw_pitch_mm = self.spin_screw_pitch.value()
        self.config_mgr.save()

        if self.serial_mgr and self.serial_mgr.is_connected():
            self.serial_mgr.send_line("CAL:ZERO")

        parent = self.parent()
        if parent and hasattr(parent, '_sync_zero_from_calibration'):
            parent._sync_zero_from_calibration(None)

        if show_dialog:
            QMessageBox.information(
                self, "Origen Calibrado",
                "Posición física actual fijada como INICIO (0° / 0 pasos / 0 mm) para X e Y."
            )

    def _sync_limit_spinboxes_from_config(self):
        limits = self.config_mgr.config.axis_limits
        if hasattr(self, 'spin_w'):
            self.spin_w.blockSignals(True)
            self.spin_w.setMaximum(max(0.01, limits.x_max_mm))
            self.spin_w.setValue(min(self.config_mgr.config.work_width_mm, limits.x_max_mm))
            self.spin_w.blockSignals(False)
        if hasattr(self, 'spin_h'):
            self.spin_h.blockSignals(True)
            self.spin_h.setMaximum(max(0.01, limits.y_max_mm))
            self.spin_h.setValue(min(self.config_mgr.config.work_height_mm, limits.y_max_mm))
            self.spin_h.blockSignals(False)
        if hasattr(self, 'spin_lim_x_mm'):
            self.spin_lim_x_mm.blockSignals(True)
            self.spin_lim_x_mm.setValue(limits.x_max_mm)
            self.spin_lim_x_mm.blockSignals(False)
        if hasattr(self, 'spin_lim_y_mm'):
            self.spin_lim_y_mm.blockSignals(True)
            self.spin_lim_y_mm.setValue(limits.y_max_mm)
            self.spin_lim_y_mm.blockSignals(False)

    def _set_axis_max_limit(self, axis: str, show_dialog: bool = True):
        if axis not in ('X', 'Y'):
            return
        steps = abs(self.calib_pos_steps[axis])
        deg = abs(self.calib_pos_deg[axis])
        mm = abs(self.calib_pos_mm[axis])

        if steps == 0:
            if show_dialog:
                QMessageBox.warning(
                    self, "Aviso",
                    f"El eje {axis} está en 0. Desplaza el carro hasta el extremo antes de fijar el límite."
                )
            return

        cfg = self.config_mgr.config
        if hasattr(self, 'spin_screw_pitch'):
            cfg.screw_pitch_mm = self.spin_screw_pitch.value()
        limits = cfg.axis_limits

        if axis == 'X':
            limits.x_max_steps = steps
            limits.x_max_deg = deg
            limits.x_max_mm = mm
            cfg.work_width_mm = mm
        elif axis == 'Y':
            limits.y_max_steps = steps
            limits.y_max_deg = deg
            limits.y_max_mm = mm
            cfg.work_height_mm = mm

        self._sync_limit_spinboxes_from_config()
        self.config_mgr.save()
        self._sync_pitch_to_firmware()
        self._sync_limits_to_firmware()
        self._refresh_saved_limits_label()
        self.settings_applied.emit()

        if show_dialog:
            QMessageBox.information(
                self, "Límite Guardado",
                f"Límite Máximo Eje {axis} guardado con éxito:\n"
                f"• Carrera: {mm:.2f} mm\n"
                f"• Ángulo: {deg:.1f}° ({deg/360.0:.2f} vueltas)\n"
                f"• Pasos: {steps} pasos\n\n"
                f"Guardado en config.json y despachado al firmware."
            )

    def _set_all_max_limits(self, show_dialog: bool = True):
        cfg = self.config_mgr.config
        if hasattr(self, 'spin_screw_pitch'):
            cfg.screw_pitch_mm = self.spin_screw_pitch.value()
        limits = cfg.axis_limits
        updated = []

        for ax in ['X', 'Y']:
            steps = abs(self.calib_pos_steps[ax])
            deg = abs(self.calib_pos_deg[ax])
            mm = abs(self.calib_pos_mm[ax])
            if steps > 0:
                if ax == 'X':
                    limits.x_max_steps = steps
                    limits.x_max_deg = deg
                    limits.x_max_mm = mm
                    cfg.work_width_mm = mm
                elif ax == 'Y':
                    limits.y_max_steps = steps
                    limits.y_max_deg = deg
                    limits.y_max_mm = mm
                    cfg.work_height_mm = mm
                updated.append(f"• Eje {ax}: {mm:.2f} mm ({deg:.1f}°, {steps} pasos)")

        if not updated:
            if show_dialog:
                QMessageBox.warning(
                    self, "Aviso",
                    "Ningún eje ha avanzado desde el origen 0. Mueve los carros antes de fijar los límites."
                )
            return

        self._sync_limit_spinboxes_from_config()
        self.config_mgr.save()
        self._sync_pitch_to_firmware()
        self._sync_limits_to_firmware()
        self._refresh_saved_limits_label()
        self.settings_applied.emit()

        if show_dialog:
            QMessageBox.information(
                self, "Límites Físicos Calibrados",
                "Nuevos límites máximos de carrera guardados:\n" + "\n".join(updated) +
                "\n\nGuardados en config.json y actualizados en el controlador."
            )

    def _apply_standard_area_50x60(self, show_dialog: bool = True):
        cfg = self.config_mgr.config
        if hasattr(self, 'spin_screw_pitch'):
            cfg.screw_pitch_mm = self.spin_screw_pitch.value()
        spm = self._get_steps_per_mm()

        x_mm, y_mm = 50.0, 60.0
        x_steps = round(x_mm * spm)
        y_steps = round(y_mm * spm)

        cfg.axis_limits = AxisLimits(
            x_max_mm=x_mm,
            x_max_steps=x_steps,
            x_max_deg=round((x_steps / STEPS_PER_REV) * 360.0, 2),
            y_max_mm=y_mm,
            y_max_steps=y_steps,
            y_max_deg=round((y_steps / STEPS_PER_REV) * 360.0, 2),
        )
        cfg.work_width_mm = x_mm
        cfg.work_height_mm = y_mm

        self._sync_limit_spinboxes_from_config()
        self.config_mgr.save()
        self._sync_pitch_to_firmware()
        self._sync_limits_to_firmware()
        self._refresh_saved_limits_label()
        self.settings_applied.emit()

        if show_dialog:
            QMessageBox.information(
                self,
                "Área Estándar 50×60 mm Aplicada",
                f"Se guardaron en config.json los límites estándar calibrados:\n"
                f"• X Máx: {x_mm:.2f} mm ({x_steps} pasos)\n"
                f"• Y Máx: {y_mm:.2f} mm ({y_steps} pasos)\n"
                f"• Paso tornillo: {cfg.screw_pitch_mm:.3f} mm/vuelta"
            )

    def _sync_pitch_to_firmware(self):
        if self.serial_mgr and self.serial_mgr.is_connected():
            spm = self._get_steps_per_mm()
            self.serial_mgr.send_line(f"CAL:SCALE,{spm:.2f}")

    def _sync_limits_to_firmware(self):
        if self.serial_mgr and self.serial_mgr.is_connected():
            limits = self.config_mgr.config.axis_limits
            self.serial_mgr.send_line(f"CAL:LIMITS,{limits.x_max_steps},{limits.y_max_steps}")

    def _sync_speed_to_firmware(self):
        if self.serial_mgr and self.serial_mgr.is_connected():
            delay_us = getattr(self.config_mgr.config, "step_delay_us", 2194)
            self.serial_mgr.send_line(f"CAL:SPEED,{delay_us}")

    def _format_saved_limits_text(self) -> str:
        cfg = self.config_mgr.config
        limits = cfg.axis_limits
        pitch = getattr(cfg, "screw_pitch_mm", DEFAULT_SCREW_PITCH_MM)
        return (
            f"Límites Físicos Guardados en config.json (Paso tornillo: {pitch:.3f} mm/vuelta):\n"
            f"  X Máx: {limits.x_max_mm:.2f} mm ({limits.x_max_deg:.1f}°, {limits.x_max_steps} pasos)  |  "
            f"Y Máx: {limits.y_max_mm:.2f} mm ({limits.y_max_deg:.1f}°, {limits.y_max_steps} pasos)"
        )

    def _refresh_saved_limits_label(self):
        if hasattr(self, 'lbl_saved_limits'):
            self.lbl_saved_limits.setText(self._format_saved_limits_text())

    # =========================================================================
    # GUARDAR Y SINCRONIZAR POSICIÓN REAL AL CERRAR
    # =========================================================================
    def _save_all_settings(self):
        cfg = self.config_mgr.config
        cfg.selected_tool = self.combo_tools.currentText()
        cfg.spin_up_dwell_sec = self.spin_spin_up_dwell.value()

        if hasattr(self, 'spin_screw_pitch'):
            cfg.screw_pitch_mm = self.spin_screw_pitch.value()

        if abs(self.spin_w.value() - cfg.work_width_mm) > 1e-4:
            cfg.work_width_mm = self.spin_w.value()
        if abs(self.spin_h.value() - cfg.work_height_mm) > 1e-4:
            cfg.work_height_mm = self.spin_h.value()

        if hasattr(self, 'slider_speed'):
            cfg.stepper_speed_percent = self.slider_speed.value()
            cfg.step_delay_us = speed_percent_to_delay_us(cfg.stepper_speed_percent)

        self.config_mgr.save()
        self._sync_pitch_to_firmware()
        self._sync_limits_to_firmware()
        self._sync_speed_to_firmware()
        self.settings_applied.emit()

    def _notify_parent_machine_position(self):
        """Sincroniza la posición física real de calibración con MainWindow (una sola vez al cerrar)."""
        if self._position_synced_on_close:
            return
        self._position_synced_on_close = True
        parent = self.parent()
        if parent is not None and hasattr(parent, "_sync_position_from_calibration"):
            parent._sync_position_from_calibration(
                self.calib_pos_mm['X'],
                self.calib_pos_mm['Y']
            )

    def _on_accept(self):
        self._save_all_settings()
        self._notify_parent_machine_position()
        super().accept()

    def reject(self):
        self._notify_parent_machine_position()
        super().reject()

    def closeEvent(self, event):
        if self.perimeter_thread is not None and self.perimeter_thread.isRunning():
            self.perimeter_thread.abort()
            self.perimeter_thread.wait(1000)
        self._notify_parent_machine_position()
        super().closeEvent(event)
