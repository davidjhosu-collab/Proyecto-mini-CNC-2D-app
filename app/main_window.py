"""
Ventana Principal de la Fresadora / Grabadora Mecánica CNC 2D (Ejes X/Y + Husillo DC L298N).
Arquitectura estricta en 3 zonas sin solapamientos:
1. Barra Superior compacta (~52 px): Conexión Serial, Configuración, Calibrar Límites y E-STOP prioritario.
2. Cuerpo Central (QSplitter Horizontal no colapsable):
   - Panel Izquierdo (360-440 px) con QTabWidget de 2 pestañas en QScrollArea:
     * Pestaña 1: 🕹️ Control & Husillo (Cruceta 3x3 uniforme, centro, origen de pieza, aparcado y husillo L298N).
     * Pestaña 2: 🖼️ Imagen & G-Code (Contorno Único / Línea Central, auto-escalado con margen seguro y resumen).
   - Panel Derecho (stretch=1, min 540 px):
     * Arriba/Centro: Plano Cartesiano 2D interactivo (PyQtGraph) + pestañas auxiliares de vista/consola.
     * Abajo: Barra horizontal fija de telemetría X/Y en vivo, progreso y botones de ejecución.
"""

import os
import sys
from typing import List, Optional
import serial.tools.list_ports

from PyQt6.QtWidgets import (
    QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QGroupBox, QPushButton, QComboBox, QLabel, QDoubleSpinBox,
    QSpinBox, QSlider, QCheckBox, QRadioButton, QButtonGroup,
    QProgressBar, QTextEdit, QFileDialog, QMessageBox, QTabWidget,
    QLineEdit, QSplitter, QFrame, QScrollArea, QSizePolicy
)
from PyQt6.QtCore import Qt, QTimer, QThread, pyqtSignal
from PyQt6.QtGui import QPixmap, QImage, QShortcut, QKeySequence, QIcon
from PIL import Image
import numpy as np
import pyqtgraph as pg

from app.serial_manager import SerialManager, JogQueueWorker
from app.config_manager import (
    ConfigManager, ToolPreset, DEFAULT_SCREW_PITCH_MM,
    steps_per_mm_from_pitch, speed_percent_to_delay_us, estimate_linear_speed_mm_min
)
from app.gcode_generator import (
    GCodeConfig, GCodeGenerator, parse_gcode_trajectories, validate_gcode_within_limits
)
from app.image_processor import (
    EdgeDetectionParams, SafeScalingResult,
    load_image_unicode, compute_safe_zone, extract_and_autoscale_image,
    find_best_rotation_angle
)
from app.streamer_thread import GCodeStreamerThread
from app.ui_styles import DARK_THEME_QSS
from app.settings_dialog import SettingsDialog


# =============================================================================
# HILO DE CONEXIÓN NO BLOQUEANTE
# =============================================================================
class ConnectWorker(QThread):
    connection_finished = pyqtSignal(bool, str, str)

    def __init__(self, serial_mgr: SerialManager, port: str, baudrate: int):
        super().__init__()
        self.serial_mgr = serial_mgr
        self.port = port
        self.baudrate = baudrate

    def run(self):
        success, msg = self.serial_mgr.connect(self.port, self.baudrate)
        self.connection_finished.emit(success, msg, self.port)


# =============================================================================
# VENTANA PRINCIPAL (MAIN WINDOW)
# =============================================================================
class MainWindow(QMainWindow):
    def __init__(self, config_path: str = "config.json"):
        super().__init__()
        self.setWindowTitle("Fresadora y Grabadora Mecánica CNC 2D - Spindle DC (L298N)")
        self.setMinimumSize(1024, 680)
        self.resize(1280, 760)

        # Gestores de configuración y hardware
        self.config_mgr = ConfigManager(config_path)
        self.serial_mgr = SerialManager()
        self.jog_worker = JogQueueWorker(self.serial_mgr, parent=self)
        self.jog_worker.log_emitted.connect(self._log)
        self.jog_worker.start()
        self.serial_mgr.position_updated.connect(self._on_realtime_position_received)
        self.serial_mgr.pause_state_changed.connect(self._on_serial_pause_state_changed)
        self.streamer_thread: Optional[GCodeStreamerThread] = None
        self.connect_worker: Optional[ConnectWorker] = None
        self.active_settings_dialog: Optional[SettingsDialog] = None

        # Estados operativos
        self.is_alarm_active: bool = False
        self.is_spindle_manual_on: bool = False
        self._closing_after_park: bool = False
        self.current_pil_img: Optional[Image.Image] = None
        self.processed_preview_img: Optional[Image.Image] = None
        self.cut_matrix: Optional[np.ndarray] = None
        self.vector_contours_px: List[np.ndarray] = []
        self.vector_contours_mm: List[np.ndarray] = []
        self.generated_gcode: List[str] = []
        self.aspect_ratio: float = 1.0
        self._last_scaling_result: Optional[SafeScalingResult] = None

        # Posición actual física de la máquina 2D (mm) y destino acumulado de jogging
        saved_pos = getattr(self.config_mgr.config, "last_machine_pos", [0.0, 0.0])
        limits = self.config_mgr.config.axis_limits
        self.machine_x: float = max(0.0, min(float(saved_pos[0]), limits.x_max_mm))
        self.machine_y: float = max(0.0, min(float(saved_pos[1]), limits.y_max_mm))
        self.current_tool_x: float = self.machine_x
        self.current_tool_y: float = self.machine_y
        self.target_x: float = self.machine_x
        self.target_y: float = self.machine_y

        # Punto de Inicio de Mecanizado (Work Origin / Work Zero) independiente de límites de máquina
        self.work_origin_x: float = max(0.0, min(float(getattr(self.config_mgr.config, "work_origin_x", 0.0)), limits.x_max_mm))
        self.work_origin_y: float = max(0.0, min(float(getattr(self.config_mgr.config, "work_origin_y", 0.0)), limits.y_max_mm))

        self.last_detected_ports: set[str] = set()

        self.setStyleSheet(DARK_THEME_QSS)

        # Asignar icono de la aplicación
        project_root = getattr(sys, "_MEIPASS", os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        icon_ico = os.path.join(project_root, "assets", "cnc_icon.ico")
        icon_png = os.path.join(project_root, "assets", "cnc_icon.png")
        icon_path = icon_ico if os.path.exists(icon_ico) else icon_png
        if os.path.exists(icon_path):
            self.setWindowIcon(QIcon(icon_path))

        self._init_ui()
        self._init_status_bar()
        self._setup_global_shortcuts()

        # Timer de debounce (~120 ms) para re-escalado fluido del logo al cambiar Zona Naranja
        self._preview_debounce_timer = QTimer(self)
        self._preview_debounce_timer.setSingleShot(True)
        self._preview_debounce_timer.setInterval(120)
        self._preview_debounce_timer.timeout.connect(self._on_zone_preview_debounce)

        # Cargar datos guardados de configuración en los controles
        self._load_config_into_ui()

        # Autodetección periódica inteligente de puertos COM
        self.port_scan_timer = QTimer(self)
        self.port_scan_timer.setInterval(1500)
        self.port_scan_timer.timeout.connect(self._check_ports_periodically)
        self.port_scan_timer.start()

        self._refresh_ports()
        self._update_cartesian_boundary()
        self._update_work_origin_marker()
        self._update_tool_position(self.machine_x, self.machine_y)

    # =========================================================================
    # CONSTRUCCIÓN DE LA INTERFAZ DE USUARIO (3 ZONAS ESTRICTAS)
    # =========================================================================
    def _init_ui(self):
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QVBoxLayout(central_widget)
        main_layout.setContentsMargins(10, 8, 10, 6)
        main_layout.setSpacing(8)

        # Inicializar widgets internos de configuración sincronizados con SettingsDialog
        self._create_hidden_config_widgets()

        # Banner de Alarma (visible únicamente al dispararse el E-STOP)
        self.alarm_banner = self._create_alarm_banner()
        main_layout.addWidget(self.alarm_banner)
        self.alarm_banner.hide()

        # ZONA 1: Barra Superior compacta (~52 px)
        self.top_bar = self._create_top_control_bar()
        main_layout.addWidget(self.top_bar)

        # ZONA 2: Cuerpo Central con QSplitter Horizontal no colapsable
        self.main_splitter = QSplitter(Qt.Orientation.Horizontal)
        self.main_splitter.setChildrenCollapsible(False)
        self.main_splitter.setHandleWidth(6)

        # Panel Izquierdo (360 px min, 380 px inicial, 440 px max) con QTabWidget de 2 pestañas
        self.left_panel = self._create_left_tabbed_panel()
        self.left_panel.setMinimumWidth(360)
        self.left_panel.setMaximumWidth(440)

        # Panel Derecho (stretch = 1, min 540 px): Plano Cartesiano 2D + Barra Inferior de Ejecución
        self.right_panel = self._create_right_workspace_panel()
        self.right_panel.setMinimumWidth(540)

        self.main_splitter.addWidget(self.left_panel)
        self.main_splitter.addWidget(self.right_panel)
        self.main_splitter.setStretchFactor(0, 0)
        self.main_splitter.setStretchFactor(1, 1)
        self.main_splitter.setSizes([380, 880])

        main_layout.addWidget(self.main_splitter, 1)

    def _init_status_bar(self):
        sb = self.statusBar()
        sb.showMessage("Listo. Selecciona el puerto COM de tu Fresadora CNC.")
        self.lbl_sb_pos = QLabel("Máq (0.00, 0.00) | Trab (0.00, 0.00) mm  ")
        self.lbl_sb_pos.setStyleSheet("color: #38bdf8; font-family: monospace; font-weight: bold;")
        sb.addPermanentWidget(self.lbl_sb_pos)

    def _setup_global_shortcuts(self):
        """Configura atajos de teclado globales para Paro de Emergencia (Espacio y Escape)."""
        self.shortcut_escape = QShortcut(QKeySequence(Qt.Key.Key_Escape), self)
        self.shortcut_escape.setContext(Qt.ShortcutContext.ApplicationShortcut)
        self.shortcut_escape.activated.connect(self._trigger_emergency_stop)

        self.shortcut_space = QShortcut(QKeySequence(Qt.Key.Key_Space), self)
        self.shortcut_space.setContext(Qt.ShortcutContext.ApplicationShortcut)
        self.shortcut_space.activated.connect(self._on_space_pressed)

    def _on_space_pressed(self):
        focus_w = self.focusWidget()
        if isinstance(focus_w, (QLineEdit, QTextEdit)):
            return
        self._trigger_emergency_stop()

    def keyPressEvent(self, event):
        if event.key() == Qt.Key.Key_Escape:
            self._trigger_emergency_stop()
            event.accept()
        elif event.key() == Qt.Key.Key_Space:
            if not isinstance(self.focusWidget(), (QLineEdit, QTextEdit)):
                self._trigger_emergency_stop()
                event.accept()
                return
            super().keyPressEvent(event)
        else:
            super().keyPressEvent(event)

    # =========================================================================
    # BANNER DE ESTADO DE ALARMA (E-STOP)
    # =========================================================================
    def _create_alarm_banner(self) -> QFrame:
        banner = QFrame()
        banner.setObjectName("alarm_banner")
        layout = QHBoxLayout(banner)
        layout.setContentsMargins(12, 6, 12, 6)
        layout.setSpacing(10)

        lbl_icon = QLabel("⚠️")
        lbl_icon.setStyleSheet("font-size: 20px;")

        lbl_text = QLabel("ESTADO DE ALARMA ACTIVO: PARO DE EMERGENCIA DISPARADO. Husillo (PWM=0) y motores desenergizados.")
        lbl_text.setStyleSheet("color: #fca5a5; font-weight: bold; font-size: 12.5px;")
        lbl_text.setWordWrap(True)

        self.btn_reset_alarm = QPushButton("🔓 Despejar Alarma / Reset")
        self.btn_reset_alarm.setObjectName("btn_reset_alarm")
        self.btn_reset_alarm.clicked.connect(self._clear_alarm)

        layout.addWidget(lbl_icon)
        layout.addWidget(lbl_text, 1)
        layout.addWidget(self.btn_reset_alarm)
        return banner

    # =========================================================================
    # ZONA 1: BARRA SUPERIOR COMPACTA (~52 px)
    # =========================================================================
    def _create_top_control_bar(self) -> QFrame:
        bar = QFrame()
        bar.setObjectName("top_control_bar")
        bar.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        bar.setMinimumHeight(48)
        bar.setMaximumHeight(56)

        layout = QHBoxLayout(bar)
        layout.setContentsMargins(10, 6, 10, 6)
        layout.setSpacing(6)

        lbl_port = QLabel("COM:")
        lbl_port.setStyleSheet("font-weight: 700; color: #38bdf8;")
        self.combo_ports = QComboBox()
        self.combo_ports.setMinimumWidth(120)
        self.combo_ports.setMaximumWidth(210)

        self.btn_refresh_ports = QPushButton("⟳")
        self.btn_refresh_ports.setToolTip("Escanear puertos serie conectados")
        self.btn_refresh_ports.setFixedWidth(32)
        self.btn_refresh_ports.clicked.connect(self._refresh_ports)

        self.combo_baud = QComboBox()
        self.combo_baud.addItems(["9600", "19200", "38400", "57600", "115200", "230400"])
        self.combo_baud.setCurrentText("115200")
        self.combo_baud.setMinimumWidth(78)
        self.combo_baud.setToolTip("Velocidad en baudios")

        self.btn_conectar = QPushButton("Conectar")
        self.btn_conectar.setObjectName("btn_primary")
        self.btn_conectar.setMinimumWidth(96)
        self.btn_conectar.clicked.connect(self._toggle_connection)
        self.btn_connect = self.btn_conectar

        self.lbl_status_badge = QLabel("● Desconectado")
        self.lbl_status_badge.setStyleSheet("color: #ef4444; font-weight: bold; margin-left: 4px;")

        # Accesos directos a Configuración y Calibración de Límites
        self.btn_settings = QPushButton("⚙ Configuración")
        self.btn_settings.setToolTip("Abre la biblioteca de brocas y configuración general")
        self.btn_settings.clicked.connect(lambda _=False: self._open_settings_dialog(0))

        self.btn_calib_limits = QPushButton("🧭 Calibrar Límites")
        self.btn_calib_limits.setObjectName("btn_warning")
        self.btn_calib_limits.setToolTip("Asistente de calibración y límites físicos seguros (28BYJ-48)")
        self.btn_calib_limits.clicked.connect(self._open_calibration_dialog)

        # Botón rojo destacado de Paro de Emergencia (E-STOP)
        self.btn_estop = QPushButton("🛑 PARO DE EMERGENCIA (E-STOP)")
        self.btn_estop.setObjectName("btn_estop")
        self.btn_estop.setToolTip("Parada instantánea total (Atajo: Tecla Espacio o Escape)")
        self.btn_estop.clicked.connect(self._trigger_emergency_stop)

        layout.addWidget(lbl_port)
        layout.addWidget(self.combo_ports)
        layout.addWidget(self.btn_refresh_ports)
        layout.addWidget(self.combo_baud)
        layout.addWidget(self.btn_conectar)
        layout.addWidget(self.lbl_status_badge)
        layout.addStretch(1)
        layout.addWidget(self.btn_settings)
        layout.addWidget(self.btn_calib_limits)
        layout.addWidget(self.btn_estop)

        return bar

    # =========================================================================
    # PANEL IZQUIERDO: QTabWidget CON 2 PESTAÑAS EN QScrollArea
    # =========================================================================
    @staticmethod
    def _wrap_in_scroll(content_widget: QWidget) -> QScrollArea:
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setWidget(content_widget)
        return scroll

    def _create_left_tabbed_panel(self) -> QTabWidget:
        self.left_tabs = QTabWidget()
        self.left_tabs.setObjectName("left_control_tabs")

        self.tab_control_page = self._create_tab_control_and_spindle()
        self.tab_image_page = self._create_tab_image_and_gcode()

        self.scroll_tab_control = self._wrap_in_scroll(self.tab_control_page)
        self.scroll_tab_image = self._wrap_in_scroll(self.tab_image_page)

        self.left_tabs.addTab(self.scroll_tab_control, "🕹️ Control && Husillo")
        self.left_tabs.addTab(self.scroll_tab_image, "🖼️ Imagen && G-Code")
        return self.left_tabs

    def _create_tab_control_and_spindle(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.setSpacing(10)

        # 1. Grupo: Control Manual (Jogging XY)
        grp_jog = QGroupBox("Control Manual (Jogging XY)")
        v_jog = QVBoxLayout(grp_jog)
        v_jog.setContentsMargins(10, 14, 10, 10)
        v_jog.setSpacing(8)

        lbl_dist = QLabel("Paso de desplazamiento:")
        lbl_dist.setStyleSheet("font-size: 11px; color: #a1a1aa;")
        v_jog.addWidget(lbl_dist)

        dist_layout = QHBoxLayout()
        dist_layout.setSpacing(6)
        self.btn_dist_group = QButtonGroup(self)
        self.rb_01 = QRadioButton("0.1 mm")
        self.rb_1 = QRadioButton("1 mm")
        self.rb_5 = QRadioButton("5 mm")
        self.rb_10 = QRadioButton("10 mm")
        self.rb_5.setChecked(True)

        for rb in [self.rb_01, self.rb_1, self.rb_5, self.rb_10]:
            self.btn_dist_group.addButton(rb)
            dist_layout.addWidget(rb)
        v_jog.addLayout(dist_layout)

        # Cruceta 3x3 uniforme sin solapamientos
        pad_wrap = QHBoxLayout()
        pad_wrap.addStretch(1)
        grid_pad = QGridLayout()
        grid_pad.setHorizontalSpacing(8)
        grid_pad.setVerticalSpacing(8)
        grid_pad.setContentsMargins(0, 4, 0, 4)

        btn_w, btn_h = 88, 38

        self.btn_jog_yp = QPushButton("▲ +Y")
        self.btn_jog_yp.setFixedSize(btn_w, btn_h)
        self.btn_jog_yp.setProperty("class", "jog_btn")
        self.btn_jog_yp.clicked.connect(lambda _=False: self._send_jog(0, 1))

        self.btn_jog_xm = QPushButton("◄ -X")
        self.btn_jog_xm.setFixedSize(btn_w, btn_h)
        self.btn_jog_xm.setProperty("class", "jog_btn")
        self.btn_jog_xm.clicked.connect(lambda _=False: self._send_jog(-1, 0))

        self.btn_jog_home = QPushButton("⌂")
        self.btn_jog_home.setFixedSize(btn_w, btn_h)
        self.btn_jog_home.setProperty("class", "jog_btn")
        self.btn_jog_home.setToolTip("Aparcar en Origen de Máquina (0, 0)")
        self.btn_jog_home.clicked.connect(self._go_home)

        self.btn_jog_xp = QPushButton("+X ►")
        self.btn_jog_xp.setFixedSize(btn_w, btn_h)
        self.btn_jog_xp.setProperty("class", "jog_btn")
        self.btn_jog_xp.clicked.connect(lambda _=False: self._send_jog(1, 0))

        self.btn_jog_ym = QPushButton("▼ -Y")
        self.btn_jog_ym.setFixedSize(btn_w, btn_h)
        self.btn_jog_ym.setProperty("class", "jog_btn")
        self.btn_jog_ym.clicked.connect(lambda _=False: self._send_jog(0, -1))

        grid_pad.addWidget(self.btn_jog_yp, 0, 1)
        grid_pad.addWidget(self.btn_jog_xm, 1, 0)
        grid_pad.addWidget(self.btn_jog_home, 1, 1)
        grid_pad.addWidget(self.btn_jog_xp, 1, 2)
        grid_pad.addWidget(self.btn_jog_ym, 2, 1)
        pad_wrap.addLayout(grid_pad)
        pad_wrap.addStretch(1)
        v_jog.addLayout(pad_wrap)

        # Ir a coordenada exacta + detener jog
        h_goto = QHBoxLayout()
        h_goto.setSpacing(6)
        self.spin_goto_x = QDoubleSpinBox()
        self.spin_goto_x.setDecimals(2)
        self.spin_goto_x.setPrefix("X ")
        self.spin_goto_x.setRange(0.0, self.config_mgr.config.axis_limits.x_max_mm)

        self.spin_goto_y = QDoubleSpinBox()
        self.spin_goto_y.setDecimals(2)
        self.spin_goto_y.setPrefix("Y ")
        self.spin_goto_y.setRange(0.0, self.config_mgr.config.axis_limits.y_max_mm)

        self.btn_goto_xy = QPushButton("➡ Ir")
        self.btn_goto_xy.setToolTip("Desplaza directamente a las coordenadas seguras (X, Y)")
        self.btn_goto_xy.clicked.connect(self._goto_xy_coords)

        h_goto.addWidget(self.spin_goto_x, 1)
        h_goto.addWidget(self.spin_goto_y, 1)
        h_goto.addWidget(self.btn_goto_xy)
        v_jog.addLayout(h_goto)

        self.btn_stop_jog = QPushButton("⏹ Detener Movimiento")
        self.btn_stop_jog.setObjectName("btn_warning")
        self.btn_stop_jog.clicked.connect(self._stop_manual_jog)
        v_jog.addWidget(self.btn_stop_jog)

        sep = QFrame()
        sep.setFrameShape(QFrame.Shape.HLine)
        sep.setStyleSheet("background-color: #27272a; max-height: 1px;")
        v_jog.addWidget(sep)

        # Botones rápidos debajo de la cruceta
        self.btn_go_center = QPushButton("⊕ Ir al Centro")
        self.btn_go_center.setToolTip("Desplaza el cabezal al centro exacto de la mesa calibrada (X_max/2, Y_max/2)")
        self.btn_go_center.clicked.connect(self._go_to_center)
        v_jog.addWidget(self.btn_go_center)

        self.btn_set_work_origin = QPushButton("🎯 Fijar Punto de Inicio")
        self.btn_set_work_origin.setObjectName("btn_primary")
        self.btn_set_work_origin.setToolTip("Guarda la posición actual como inicio del grabado (Work Origin) sin alterar límites")
        self.btn_set_work_origin.clicked.connect(self._set_work_origin_here)
        v_jog.addWidget(self.btn_set_work_origin)

        self.btn_park_origin = QPushButton("🏠 Aparcar en (0,0)")
        self.btn_park_origin.setToolTip("Apaga el husillo (M05), regresa a (0, 0) y libera bobinas (M18)")
        self.btn_park_origin.clicked.connect(self._park_at_origin)
        v_jog.addWidget(self.btn_park_origin)

        layout.addWidget(grp_jog)

        # 2. Grupo: Control de Husillo (L298N)
        grp_spindle = QGroupBox("Control de Husillo (L298N)")
        v_spindle = QVBoxLayout(grp_spindle)
        v_spindle.setContentsMargins(10, 14, 10, 10)
        v_spindle.setSpacing(8)

        h_pwm_top = QHBoxLayout()
        h_pwm_top.addWidget(QLabel("Velocidad PWM (0-255):"))
        self.spin_spindle_manual_pwm = QSpinBox()
        self.spin_spindle_manual_pwm.setRange(0, 255)
        self.spin_spindle_manual_pwm.setValue(255)
        self.spin_spindle_manual_pwm.valueChanged.connect(self._on_spindle_spinbox_changed)
        h_pwm_top.addWidget(self.spin_spindle_manual_pwm)
        v_spindle.addLayout(h_pwm_top)

        self.slider_spindle_pwm = QSlider(Qt.Orientation.Horizontal)
        self.slider_spindle_pwm.setRange(0, 255)
        self.slider_spindle_pwm.setValue(255)
        self.slider_spindle_pwm.valueChanged.connect(self._on_spindle_slider_changed)
        v_spindle.addWidget(self.slider_spindle_pwm)

        self.lbl_spindle_rpm_status = QLabel("Estado: DETENIDO | 0 RPM (0%)")
        self.lbl_spindle_rpm_status.setStyleSheet("color: #a1a1aa; font-family: monospace; font-size: 11px;")
        v_spindle.addWidget(self.lbl_spindle_rpm_status)

        self.btn_toggle_spindle = QPushButton("⚙ Girar Husillo (CW)")
        self.btn_toggle_spindle.setObjectName("btn_warning")
        self.btn_toggle_spindle.clicked.connect(self._toggle_spindle_manual)
        v_spindle.addWidget(self.btn_toggle_spindle)

        self.btn_set_safety_cap = QPushButton("🔒 Fijar Vel. Máxima de Corte")
        self.btn_set_safety_cap.setToolTip("Fija el valor actual del slider como techo máximo de PWM durante el grabado")
        self.btn_set_safety_cap.clicked.connect(self._set_spindle_safety_cap)
        v_spindle.addWidget(self.btn_set_safety_cap)

        cap_val = self.config_mgr.config.spindle_safety_max_pwm
        cap_text = "Sin límite de seguridad activo" if cap_val >= 255 else f"Límite de seguridad activo: PWM ≤ {cap_val}"
        self.lbl_safety_cap = QLabel(cap_text)
        self.lbl_safety_cap.setStyleSheet("color: #f59e0b; font-size: 11px; font-weight: 600;")
        v_spindle.addWidget(self.lbl_safety_cap)

        self.btn_motors_off = QPushButton("❄ Desenergizar Motores (M18)")
        self.btn_motors_off.setToolTip("Apaga las bobinas para enfriar los motores paso a paso")
        self.btn_motors_off.clicked.connect(self._motors_off)
        v_spindle.addWidget(self.btn_motors_off)

        layout.addWidget(grp_spindle)
        layout.addStretch(1)
        return page

    def _create_tab_image_and_gcode(self) -> QWidget:
        page = QWidget()
        page.setMinimumWidth(0)
        page.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        layout = QVBoxLayout(page)
        layout.setContentsMargins(8, 8, 12, 8)
        layout.setSpacing(8)

        # 1. Carga y Miniatura de Bordes Detectados
        grp_load = QGroupBox("Imagen y Vista Previa")
        grp_load.setMinimumWidth(0)
        grp_load.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Preferred)
        v_load = QVBoxLayout(grp_load)
        v_load.setContentsMargins(6, 10, 6, 6)
        v_load.setSpacing(6)

        self.btn_load_image = QPushButton("🖼 Cargar Imagen")
        self.btn_load_image.setObjectName("btn_primary")
        self.btn_load_image.setMinimumWidth(0)
        self.btn_load_image.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.btn_load_image.clicked.connect(self._load_image_dialog)
        v_load.addWidget(self.btn_load_image)

        self.lbl_edge_thumb = QLabel("Sin imagen\n(.png, .jpg, .bmp)")
        self.lbl_edge_thumb.setMinimumWidth(0)
        self.lbl_edge_thumb.setFixedHeight(120)
        self.lbl_edge_thumb.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.lbl_edge_thumb.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lbl_edge_thumb.setStyleSheet(
            "background-color: #0d1117; border: 1px solid #30363d; border-radius: 6px; color: #71717a; font-size: 11px;"
        )
        v_load.addWidget(self.lbl_edge_thumb)
        layout.addWidget(grp_load)

        # 2. Parámetros de Extracción de 1 Sola Línea y Auto-Escalado Seguro
        grp_params = QGroupBox("Parámetros y G-Code")
        grp_params.setMinimumWidth(0)
        grp_params.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Preferred)
        v_params = QVBoxLayout(grp_params)
        v_params.setContentsMargins(6, 10, 6, 6)
        v_params.setSpacing(6)

        v_params.addWidget(QLabel("Modo extracción:"))
        self.combo_edge_mode = QComboBox()
        self.combo_edge_mode.addItems([
            "Contorno Único / Logos (Predeterminado)",
            "Línea Central (Dibujos de contorno fino)"
        ])
        self.combo_edge_mode.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.combo_edge_mode.setMinimumContentsLength(6)
        self.combo_edge_mode.setMinimumWidth(0)
        self.combo_edge_mode.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.combo_edge_mode.currentIndexChanged.connect(lambda _: self._update_preview())
        v_params.addWidget(self.combo_edge_mode)

        # Umbralización automática Otsu o sensibilidad manual
        h_otsu = QHBoxLayout()
        h_otsu.setSpacing(6)
        self.chk_otsu = QCheckBox("Otsu auto")
        self.chk_otsu.setToolTip("Umbralización automática Otsu")
        self.chk_otsu.setMinimumWidth(0)
        self.chk_otsu.setChecked(True)
        self.chk_otsu.toggled.connect(self._on_otsu_toggled)
        self.chk_invert.setText("Invertir")
        self.chk_invert.setToolTip("Invertir polaridad figura/fondo")
        self.chk_invert.setMinimumWidth(0)
        h_otsu.addWidget(self.chk_otsu)
        h_otsu.addWidget(self.chk_invert)
        v_params.addLayout(h_otsu)

        v_thresh = QVBoxLayout()
        v_thresh.setSpacing(2)
        self.lbl_thresh_val = QLabel("Umbral (128):")
        self.lbl_thresh_val.setMinimumWidth(0)
        self.slider_thresh = QSlider(Qt.Orientation.Horizontal)
        self.slider_thresh.setRange(10, 245)
        self.slider_thresh.setValue(128)
        self.slider_thresh.setEnabled(False)
        self.slider_thresh.setMinimumWidth(0)
        self.slider_thresh.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.slider_thresh.valueChanged.connect(self._on_thresh_slider_changed)
        v_thresh.addWidget(self.lbl_thresh_val)
        v_thresh.addWidget(self.slider_thresh)
        v_params.addLayout(v_thresh)

        self.chk_include_holes = QCheckBox("Incluir huecos (O)")
        self.chk_include_holes.setToolTip("Incluir huecos internos gruesos (ej. centro de letra O)")
        self.chk_include_holes.setMinimumWidth(0)
        self.chk_include_holes.setChecked(False)
        self.chk_include_holes.toggled.connect(lambda _: self._update_preview())
        v_params.addWidget(self.chk_include_holes)

        # Cuadrícula compacta 2x2 (etiqueta arriba + SpinBox debajo en cada celda)
        limits = self.config_mgr.config.axis_limits
        max_margin_lim = max(0.0, min(limits.x_max_mm, limits.y_max_mm) / 2.0 - 2.5)

        grid_num = QGridLayout()
        grid_num.setHorizontalSpacing(6)
        grid_num.setVerticalSpacing(6)

        self.spin_safety_margin = QDoubleSpinBox()
        self.spin_safety_margin.setRange(0.0, max_margin_lim)
        self.spin_safety_margin.setSingleStep(0.5)
        self.spin_safety_margin.setDecimals(1)
        self.spin_safety_margin.setValue(min(max_margin_lim, max(0.0, getattr(self.config_mgr.config, "safety_margin_mm", 5.0))))
        self.spin_safety_margin.setSuffix(" mm")
        self.spin_safety_margin.setMinimumWidth(0)
        self.spin_safety_margin.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.spin_safety_margin.valueChanged.connect(self._on_safety_margin_changed)

        self.spin_scale_pct = QDoubleSpinBox()
        self.spin_scale_pct.setRange(20.0, 100.0)
        self.spin_scale_pct.setSingleStep(5.0)
        self.spin_scale_pct.setDecimals(0)
        self.spin_scale_pct.setValue(getattr(self.config_mgr.config, "scale_pct", 100.0))
        self.spin_scale_pct.setSuffix(" %")
        self.spin_scale_pct.setMinimumWidth(0)
        self.spin_scale_pct.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.spin_scale_pct.valueChanged.connect(self._on_scale_pct_changed)

        self.spin_approx_mm = QDoubleSpinBox()
        self.spin_approx_mm.setRange(0.10, 2.00)
        self.spin_approx_mm.setSingleStep(0.05)
        self.spin_approx_mm.setDecimals(2)
        self.spin_approx_mm.setValue(0.25)
        self.spin_approx_mm.setSuffix(" mm")
        self.spin_approx_mm.setMinimumWidth(0)
        self.spin_approx_mm.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.spin_approx_mm.valueChanged.connect(lambda _: self._update_preview())

        self.spin_min_len = QDoubleSpinBox()
        self.spin_min_len.setRange(4.0, 300.0)
        self.spin_min_len.setDecimals(0)
        self.spin_min_len.setValue(12.0)
        self.spin_min_len.setSuffix(" px")
        self.spin_min_len.setMinimumWidth(0)
        self.spin_min_len.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.spin_min_len.valueChanged.connect(lambda _: self._update_preview())

        # Controles directos de la Zona Naranja (Ancho Zona / Alto Zona)
        self.spin_zone_w = QDoubleSpinBox()
        self.spin_zone_w.setRange(min(5.0, limits.x_max_mm), max(5.0, limits.x_max_mm))
        self.spin_zone_w.setSingleStep(1.0)
        self.spin_zone_w.setDecimals(1)
        init_zw = getattr(self.config_mgr.config, "safe_zone_width_mm", max(5.0, limits.x_max_mm - 2.0 * self.spin_safety_margin.value()))
        self.spin_zone_w.setValue(max(min(5.0, limits.x_max_mm), min(limits.x_max_mm, init_zw)))
        self.spin_zone_w.setSuffix(" mm")
        self.spin_zone_w.setMinimumWidth(0)
        self.spin_zone_w.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.spin_zone_w.valueChanged.connect(self._on_zone_size_changed)

        self.spin_zone_h = QDoubleSpinBox()
        self.spin_zone_h.setRange(min(5.0, limits.y_max_mm), max(5.0, limits.y_max_mm))
        self.spin_zone_h.setSingleStep(1.0)
        self.spin_zone_h.setDecimals(1)
        init_zh = getattr(self.config_mgr.config, "safe_zone_height_mm", max(5.0, limits.y_max_mm - 2.0 * self.spin_safety_margin.value()))
        self.spin_zone_h.setValue(max(min(5.0, limits.y_max_mm), min(limits.y_max_mm, init_zh)))
        self.spin_zone_h.setSuffix(" mm")
        self.spin_zone_h.setMinimumWidth(0)
        self.spin_zone_h.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.spin_zone_h.valueChanged.connect(self._on_zone_size_changed)

        for row, col, title, spin_w in (
            (0, 0, "Margen:", self.spin_safety_margin),
            (0, 1, "Escala:", self.spin_scale_pct),
            (1, 0, "Ancho Zona:", self.spin_zone_w),
            (1, 1, "Alto Zona:", self.spin_zone_h),
            (2, 0, "Simplif.:", self.spin_approx_mm),
            (2, 1, "Ruido:", self.spin_min_len),
        ):
            cell_box = QVBoxLayout()
            cell_box.setSpacing(2)
            lbl_c = QLabel(title)
            lbl_c.setMinimumWidth(0)
            cell_box.addWidget(lbl_c)
            cell_box.addWidget(spin_w)
            grid_num.addLayout(cell_box, row, col)

        grid_num.setColumnStretch(0, 1)
        grid_num.setColumnStretch(1, 1)
        v_params.addLayout(grid_num)

        # Bloque compacto de Rotación de Figura (0° a 360° + Auto-Máx)
        h_rot_top = QHBoxLayout()
        h_rot_top.setSpacing(4)
        lbl_rot = QLabel("Rotación:")
        lbl_rot.setMinimumWidth(0)
        init_rot = float(getattr(self.config_mgr.config, "rotation_deg", 0.0)) % 360.0

        self.slider_rotation = QSlider(Qt.Orientation.Horizontal)
        self.slider_rotation.setRange(0, 360)
        self.slider_rotation.setValue(int(round(init_rot)))
        self.slider_rotation.setMinimumWidth(0)
        self.slider_rotation.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.slider_rotation.valueChanged.connect(self._on_rotation_slider_changed)

        self.spin_rotation = QDoubleSpinBox()
        self.spin_rotation.setRange(0.0, 360.0)
        self.spin_rotation.setSingleStep(1.0)
        self.spin_rotation.setDecimals(1)
        self.spin_rotation.setSuffix("°")
        self.spin_rotation.setValue(init_rot)
        self.spin_rotation.setMinimumWidth(0)
        self.spin_rotation.setMaximumWidth(74)
        self.spin_rotation.valueChanged.connect(self._on_rotation_spin_changed)

        h_rot_top.addWidget(lbl_rot)
        h_rot_top.addWidget(self.slider_rotation, 1)
        h_rot_top.addWidget(self.spin_rotation)
        v_params.addLayout(h_rot_top)

        h_rot_btns = QHBoxLayout()
        h_rot_btns.setSpacing(4)
        compact_btn_qss = "padding: 4px 4px; font-size: 11px;"

        self.btn_rot_0 = QPushButton("0°")
        self.btn_rot_0.setMinimumWidth(0)
        self.btn_rot_0.setStyleSheet(compact_btn_qss)
        self.btn_rot_0.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.btn_rot_0.clicked.connect(lambda _=False: self._set_rotation_angle(0.0))

        self.btn_rot_45 = QPushButton("45°")
        self.btn_rot_45.setMinimumWidth(0)
        self.btn_rot_45.setStyleSheet(compact_btn_qss)
        self.btn_rot_45.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.btn_rot_45.clicked.connect(lambda _=False: self._set_rotation_angle(45.0))

        self.btn_rot_90 = QPushButton("90°")
        self.btn_rot_90.setMinimumWidth(0)
        self.btn_rot_90.setStyleSheet(compact_btn_qss)
        self.btn_rot_90.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.btn_rot_90.clicked.connect(lambda _=False: self._set_rotation_angle(90.0))

        self.btn_rot_auto = QPushButton("✨ Auto-Máx")
        self.btn_rot_auto.setObjectName("btn_warning")
        self.btn_rot_auto.setMinimumWidth(0)
        self.btn_rot_auto.setStyleSheet(compact_btn_qss)
        self.btn_rot_auto.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.btn_rot_auto.setToolTip("Calcula automáticamente el ángulo que logra el tamaño más grande dentro de la Zona Naranja")
        self.btn_rot_auto.clicked.connect(self._auto_maximize_rotation)

        h_rot_btns.addWidget(self.btn_rot_0, 1)
        h_rot_btns.addWidget(self.btn_rot_45, 1)
        h_rot_btns.addWidget(self.btn_rot_90, 1)
        h_rot_btns.addWidget(self.btn_rot_auto, 2)
        v_params.addLayout(h_rot_btns)

        v_params.addWidget(QLabel("Posición mesa:"))
        self.combo_anchor_mode = QComboBox()
        self.combo_anchor_mode.addItems([
            "Centrar en Zona Segura",
            "Anclar a Punto de Inicio (Work Origin)"
        ])
        self.combo_anchor_mode.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.combo_anchor_mode.setMinimumContentsLength(6)
        self.combo_anchor_mode.setMinimumWidth(0)
        self.combo_anchor_mode.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.combo_anchor_mode.currentIndexChanged.connect(lambda _: self._update_preview())
        v_params.addWidget(self.combo_anchor_mode)

        self.chk_pause_between_paths = QCheckBox("⏸ Pausar por trazo")
        self.chk_pause_between_paths.setToolTip("Pausar entre contornos separados para levantar la broca manualmente")
        self.chk_pause_between_paths.setMinimumWidth(0)
        self.chk_pause_between_paths.setChecked(getattr(self.config_mgr.config, "pause_between_paths", False))
        self.chk_pause_between_paths.toggled.connect(self._on_pause_between_paths_toggled)
        v_params.addWidget(self.chk_pause_between_paths)

        self.btn_gen_gcode = QPushButton("⚙ Generar G-Code")
        self.btn_gen_gcode.setObjectName("btn_primary")
        self.btn_gen_gcode.setMinimumWidth(0)
        self.btn_gen_gcode.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.btn_gen_gcode.clicked.connect(self._generate_gcode_action)
        v_params.addWidget(self.btn_gen_gcode)

        self.lbl_gcode_summary = QLabel(
            "Tamaño: -- × -- mm | Margen libre: ≥ 5.0 mm\nContornos: 0 | Líneas: 0"
        )
        self.lbl_gcode_summary.setMinimumWidth(0)
        self.lbl_gcode_summary.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Preferred)
        self.lbl_gcode_summary.setWordWrap(True)
        self.lbl_gcode_summary.setStyleSheet(
            "background-color: #141519; color: #93c5fd; font-family: monospace; font-size: 11px; "
            "padding: 6px; border-radius: 6px; border: 1px solid #27272a;"
        )
        v_params.addWidget(self.lbl_gcode_summary)

        layout.addWidget(grp_params)
        layout.addStretch(1)
        return page

    # =========================================================================
    # PANEL DERECHO: PLANO CARTESIANO 2D ARRIBA + BARRA DE EJECUCIÓN ABAJO
    # =========================================================================
    def _create_right_workspace_panel(self) -> QWidget:
        panel = QWidget()
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)

        # Arriba/Centro: Pestañas encabezadas por el Plano Cartesiano 2D (stretch = 1)
        self.tab_preview = QTabWidget()

        # Pestaña 0 (Principal): Plano Cartesiano Interactivo 2D
        self.plot_cartesian = pg.PlotWidget()
        self.plot_cartesian.setBackground("#181820")
        self.plot_cartesian.setAspectLocked(True)
        self.plot_cartesian.showGrid(x=True, y=True, alpha=0.3)
        self.plot_cartesian.setLabel("bottom", "Eje X", units="mm")
        self.plot_cartesian.setLabel("left", "Eje Y", units="mm")

        # Capas del Plano Cartesiano:
        self.curve_boundary = pg.PlotCurveItem(
            pen=pg.mkPen(color="#10b981", width=2.0, style=Qt.PenStyle.SolidLine)
        )
        self.plot_cartesian.addItem(self.curve_boundary)

        self.curve_safe_margin = pg.PlotCurveItem(
            pen=pg.mkPen(color="#f59e0b", width=1.5, style=Qt.PenStyle.DashLine)
        )
        self.plot_cartesian.addItem(self.curve_safe_margin)

        self.curve_rapid = pg.PlotCurveItem(
            pen=pg.mkPen(color=(161, 161, 170, 120), width=1.1, style=Qt.PenStyle.DashLine)
        )
        self.plot_cartesian.addItem(self.curve_rapid)

        self.curve_cut = pg.PlotCurveItem(
            pen=pg.mkPen(color="#00e5ff", width=2.1, style=Qt.PenStyle.SolidLine)
        )
        self.plot_cartesian.addItem(self.curve_cut)

        self.origin_marker = pg.ScatterPlotItem(
            size=14, symbol="+", pen=pg.mkPen(color="#a1a1aa", width=1.5)
        )
        self.origin_marker.setData([0], [0])
        self.plot_cartesian.addItem(self.origin_marker)

        self.work_origin_marker = pg.ScatterPlotItem(
            size=18, symbol="+", pen=pg.mkPen(color="#f59e0b", width=2.5)
        )
        self.work_origin_marker.setData([self.work_origin_x], [self.work_origin_y])
        self.plot_cartesian.addItem(self.work_origin_marker)

        self.tool_halo = pg.ScatterPlotItem(
            size=20, symbol="o",
            pen=pg.mkPen(color="#38bdf8", width=1.5, style=Qt.PenStyle.DashLine),
            brush=pg.mkBrush(56, 189, 248, 45)
        )
        self.plot_cartesian.addItem(self.tool_halo)

        self.tool_dot = pg.ScatterPlotItem(
            size=8, symbol="o",
            pen=pg.mkPen(color="#ffffff", width=1.0),
            brush=pg.mkBrush(239, 68, 68, 255)
        )
        self.plot_cartesian.addItem(self.tool_dot)

        self.tool_halo.setData([0], [0])
        self.tool_dot.setData([0], [0])

        self.tab_preview.addTab(self.plot_cartesian, "📐 Plano Cartesiano 2D")

        # Pestaña 1: Comparativa Imagen Original / Bordes Detectados
        img_compare_page = QWidget()
        h_imgs = QHBoxLayout(img_compare_page)
        h_imgs.setContentsMargins(8, 8, 8, 8)
        h_imgs.setSpacing(8)

        self.lbl_img_original = QLabel("Sin imagen cargada.")
        self.lbl_img_original.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lbl_img_original.setStyleSheet("background-color: #1a1b1e; border: 1px dashed #3f3f46; border-radius: 6px; color: #71717a;")

        self.lbl_img_processed = QLabel("Vista previa de trazo detectado.")
        self.lbl_img_processed.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lbl_img_processed.setStyleSheet("background-color: #1a1b1e; border: 1px dashed #3f3f46; border-radius: 6px; color: #71717a;")

        h_imgs.addWidget(self.lbl_img_original, 1)
        h_imgs.addWidget(self.lbl_img_processed, 1)
        self.tab_preview.addTab(img_compare_page, "🖼️ Imagen y Contornos")

        # Pestaña 2: Monitor Serie / Terminal Manual
        console_page = QWidget()
        v_console = QVBoxLayout(console_page)
        v_console.setContentsMargins(8, 8, 8, 8)
        v_console.setSpacing(6)

        self.txt_console = QTextEdit()
        self.txt_console.setReadOnly(True)
        v_console.addWidget(self.txt_console, 1)

        h_cmd = QHBoxLayout()
        self.input_cmd = QLineEdit()
        self.input_cmd.setPlaceholderText("Comando CNC manual (ej. G00 X10 Y10, M03 S255, M05, M114)...")
        self.input_cmd.returnPressed.connect(self._send_manual_command)
        btn_send_cmd = QPushButton("Enviar")
        btn_send_cmd.clicked.connect(self._send_manual_command)
        btn_clear = QPushButton("Limpiar")
        btn_clear.clicked.connect(self.txt_console.clear)
        h_cmd.addWidget(self.input_cmd, 1)
        h_cmd.addWidget(btn_send_cmd)
        h_cmd.addWidget(btn_clear)
        v_console.addLayout(h_cmd)

        self.tab_preview.addTab(console_page, "💻 Monitor Serial")

        layout.addWidget(self.tab_preview, 1)

        # Abajo: Barra Horizontal Compacta y Fija de Coordenadas, Progreso y Ejecución
        self.bottom_exec_bar = QFrame()
        self.bottom_exec_bar.setObjectName("bottom_exec_bar")
        self.bottom_exec_bar.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        v_exec = QVBoxLayout(self.bottom_exec_bar)
        v_exec.setContentsMargins(12, 8, 12, 8)
        v_exec.setSpacing(6)

        # Fila 1: Coordenadas en vivo X / Y + Estado / Líneas / ETA
        h_top_exec = QHBoxLayout()
        h_top_exec.setSpacing(10)

        self.lbl_head_pos = QLabel("Máq: X=0.00 Y=0.00  |  Trab: X=0.00 Y=0.00 mm")
        self.lbl_head_pos.setStyleSheet("color: #38bdf8; font-family: monospace; font-size: 12px; font-weight: bold;")

        self.lbl_stats = QLabel("Sin G-Code compilado.")
        self.lbl_stats.setStyleSheet("color: #a1a1aa; font-size: 11px;")

        self.lbl_progress_info = QLabel("Líneas: 0 / 0")
        self.lbl_progress_info.setStyleSheet("color: #93c5fd; font-weight: 600; font-size: 11px;")

        self.lbl_eta = QLabel("ETA: --:--")
        self.lbl_eta.setStyleSheet("color: #e4e4e7; font-size: 11px;")

        h_top_exec.addWidget(self.lbl_head_pos)
        h_top_exec.addStretch(1)
        h_top_exec.addWidget(self.lbl_stats)
        h_top_exec.addSpacing(8)
        h_top_exec.addWidget(self.lbl_progress_info)
        h_top_exec.addWidget(self.lbl_eta)
        v_exec.addLayout(h_top_exec)

        # Fila 2: Regulación de velocidad de trayectoria en vivo (altura compacta ~28 px)
        h_speed_row = QHBoxLayout()
        h_speed_row.setContentsMargins(0, 0, 0, 0)
        h_speed_row.setSpacing(8)

        lbl_traj_speed = QLabel("⚡ Vel. Trazado:")
        lbl_traj_speed.setStyleSheet("color: #f59e0b; font-weight: 700; font-size: 11.5px;")

        self.slider_traj_speed = QSlider(Qt.Orientation.Horizontal)
        self.slider_traj_speed.setRange(5, 100)
        self.slider_traj_speed.setFixedHeight(22)
        init_spd = max(5, min(100, int(getattr(self.config_mgr.config, "stepper_speed_percent", 60))))
        self.slider_traj_speed.setValue(init_spd)
        self.slider_traj_speed.setToolTip("Regula la velocidad de trayectoria (5% muy lento/preciso a 100% máx. seguro)")
        self.slider_traj_speed.valueChanged.connect(self._on_traj_speed_changed)
        self.slider_traj_speed.sliderReleased.connect(self._on_traj_speed_released)

        self.lbl_traj_speed_val = QLabel(self._format_traj_speed_label(init_spd))
        self.lbl_traj_speed_val.setStyleSheet("color: #38bdf8; font-family: monospace; font-size: 11.5px; font-weight: 600;")

        h_speed_row.addWidget(lbl_traj_speed)
        h_speed_row.addWidget(self.slider_traj_speed, 1)
        h_speed_row.addWidget(self.lbl_traj_speed_val)
        v_exec.addLayout(h_speed_row)

        # Fila 3: Barra de progreso + Botones de Ejecución
        h_bot_exec = QHBoxLayout()
        h_bot_exec.setSpacing(8)

        self.progress_bar = QProgressBar()
        self.progress_bar.setRange(0, 100)
        self.progress_bar.setValue(0)

        self.btn_start = QPushButton("▶ Iniciar Grabado")
        self.btn_start.setObjectName("btn_success")
        self.btn_start.setEnabled(False)
        self.btn_start.clicked.connect(self._start_machining)

        self.btn_pause = QPushButton("⏸ Pausar")
        self.btn_pause.setEnabled(False)
        self.btn_pause.clicked.connect(self._toggle_pause)

        self.btn_stop = QPushButton("⏹ Detener")
        self.btn_stop.setObjectName("btn_danger")
        self.btn_stop.setEnabled(False)
        self.btn_stop.clicked.connect(self._stop_machining)

        h_bot_exec.addWidget(self.progress_bar, 1)
        h_bot_exec.addWidget(self.btn_start)
        h_bot_exec.addWidget(self.btn_pause)
        h_bot_exec.addWidget(self.btn_stop)
        v_exec.addLayout(h_bot_exec)

        layout.addWidget(self.bottom_exec_bar)
        return panel

    def _create_hidden_config_widgets(self):
        """
        Inicializa widgets internos sincronizados con SettingsDialog y config.json.
        """
        self.combo_tools = QComboBox()
        self.combo_tools.addItems(["Broca 1.0 mm", "Broca 1.5 mm", "Broca 2.5 mm", "Personalizada"])
        self.combo_tools.currentIndexChanged.connect(self._on_tool_selected)

        self.btn_save_tool_preset = QPushButton("💾 Guardar Preset")
        self.btn_save_tool_preset.clicked.connect(self._save_current_tool_preset)

        self.spin_tool_dia = QDoubleSpinBox()
        self.spin_tool_dia.setDecimals(3)
        self.spin_tool_dia.setRange(0.1, 25.0)
        self.spin_tool_dia.setSingleStep(0.1)
        self.spin_tool_dia.setValue(1.0)

        self.spin_tool_pwm = QSpinBox()
        self.spin_tool_pwm.setRange(0, 255)
        self.spin_tool_pwm.setValue(255)

        self.spin_tool_feed = QDoubleSpinBox()
        self.spin_tool_feed.setRange(10.0, 3000.0)
        self.spin_tool_feed.setValue(70.0)

        self.spin_spin_up_dwell = QDoubleSpinBox()
        self.spin_spin_up_dwell.setRange(1.0, 5.0)
        self.spin_spin_up_dwell.setSingleStep(0.5)
        self.spin_spin_up_dwell.setValue(2.0)

        self.spin_w = QDoubleSpinBox()
        self.spin_w.setDecimals(4)
        self.spin_w.setRange(0.01, 2000.0)
        self.spin_w.setValue(50.0)
        self.spin_w.valueChanged.connect(self._on_width_changed)

        self.spin_h = QDoubleSpinBox()
        self.spin_h.setDecimals(4)
        self.spin_h.setRange(0.01, 2000.0)
        self.spin_h.setValue(60.0)
        self.spin_h.valueChanged.connect(self._on_height_changed)

        self.chk_aspect = QCheckBox("Bloquear proporción")
        self.chk_aspect.setChecked(True)

        self.chk_invert = QCheckBox("Invertir color")
        self.chk_invert.stateChanged.connect(self._update_preview)

        self.lbl_canny_min = QLabel("Canny Min (50):")
        self.slider_canny_min = QSlider(Qt.Orientation.Horizontal)
        self.slider_canny_min.setRange(5, 250)
        self.slider_canny_min.setValue(50)
        self.slider_canny_min.valueChanged.connect(self._on_canny_min_changed)

        self.lbl_canny_max = QLabel("Canny Max (150):")
        self.slider_canny_max = QSlider(Qt.Orientation.Horizontal)
        self.slider_canny_max.setRange(10, 255)
        self.slider_canny_max.setValue(150)
        self.slider_canny_max.valueChanged.connect(self._on_canny_max_changed)

    # =========================================================================
    # DIÁLOGO DE CONFIGURACIÓN Y CALIBRACIÓN
    # =========================================================================
    def _open_settings_dialog(self, initial_tab: int = 0):
        dlg = SettingsDialog(self.config_mgr, serial_mgr=self.serial_mgr, parent=self)
        self.active_settings_dialog = dlg
        dlg.set_active_tab(initial_tab)
        dlg.settings_applied.connect(self._on_settings_applied)
        try:
            dlg.exec()
        finally:
            self.active_settings_dialog = None

    def _open_calibration_dialog(self):
        self._open_settings_dialog(initial_tab=2)

    def _on_settings_applied(self):
        self._load_config_into_ui()
        self._update_cartesian_boundary()
        limits = self.config_mgr.config.axis_limits
        w = float(limits.x_max_mm)
        h = float(limits.y_max_mm)
        margin_x = max(2.0, w * 0.08)
        margin_y = max(2.0, h * 0.08)
        self.plot_cartesian.setXRange(-margin_x, w + margin_x, padding=0)
        self.plot_cartesian.setYRange(-margin_y, h + margin_y, padding=0)
        self._update_preview()
        self._log(f"Configuración y límites sincronizados: Área {w:.2f} × {h:.2f} mm.")

    def _set_spindle_safety_cap(self):
        val = self.spin_spindle_manual_pwm.value()
        self.config_mgr.config.spindle_safety_max_pwm = val
        self.config_mgr.save()
        if val >= 255:
            self.lbl_safety_cap.setText("Sin límite de seguridad activo")
        else:
            self.lbl_safety_cap.setText(f"Límite de seguridad activo: PWM ≤ {val}")
        self._log(f"Límite de seguridad de husillo fijado: PWM ≤ {val}")
        QMessageBox.information(
            self, "Límite de Seguridad Fijado",
            f"Se ha establecido el límite de corte en PWM {val}.\n"
            f"Ninguna broca superará esta velocidad durante el mecanizado."
        )

    # =========================================================================
    # LÓGICA DE CONFIGURACIÓN Y PRESETS (CONFIG.JSON)
    # =========================================================================
    def _load_config_into_ui(self):
        cfg = self.config_mgr.config

        idx = self.combo_tools.findText(cfg.selected_tool)
        if idx >= 0:
            self.combo_tools.setCurrentIndex(idx)
        self._apply_tool_to_ui(self.config_mgr.get_tool(cfg.selected_tool))

        self.spin_spin_up_dwell.setValue(cfg.spin_up_dwell_sec)

        limits = cfg.axis_limits
        self.spin_w.blockSignals(True)
        self.spin_w.setMaximum(max(0.01, limits.x_max_mm))
        self.spin_w.setValue(min(cfg.work_width_mm, limits.x_max_mm))
        self.spin_w.blockSignals(False)

        self.spin_h.blockSignals(True)
        self.spin_h.setMaximum(max(0.01, limits.y_max_mm))
        self.spin_h.setValue(min(cfg.work_height_mm, limits.y_max_mm))
        self.spin_h.blockSignals(False)

        if hasattr(self, "spin_goto_x"):
            self.spin_goto_x.setRange(0.0, max(0.01, limits.x_max_mm))
        if hasattr(self, "spin_goto_y"):
            self.spin_goto_y.setRange(0.0, max(0.01, limits.y_max_mm))

        # Sincronizar rangos y valores de Zona Naranja con los límites físicos calibrados
        max_margin_lim = max(0.0, min(limits.x_max_mm, limits.y_max_mm) / 2.0 - 2.5)
        cfg.safety_margin_mm = max(0.0, min(max_margin_lim, float(getattr(cfg, "safety_margin_mm", 5.0))))
        min_zw = min(5.0, limits.x_max_mm)
        min_zh = min(5.0, limits.y_max_mm)
        cfg.safe_zone_width_mm = max(min_zw, min(limits.x_max_mm, float(getattr(cfg, "safe_zone_width_mm", limits.x_max_mm - 2.0 * cfg.safety_margin_mm))))
        cfg.safe_zone_height_mm = max(min_zh, min(limits.y_max_mm, float(getattr(cfg, "safe_zone_height_mm", limits.y_max_mm - 2.0 * cfg.safety_margin_mm))))

        if hasattr(self, "spin_safety_margin"):
            self.spin_safety_margin.blockSignals(True)
            self.spin_safety_margin.setRange(0.0, max_margin_lim)
            self.spin_safety_margin.setValue(cfg.safety_margin_mm)
            self.spin_safety_margin.blockSignals(False)
        if hasattr(self, "spin_zone_w"):
            self.spin_zone_w.blockSignals(True)
            self.spin_zone_w.setRange(min_zw, max(min_zw, limits.x_max_mm))
            self.spin_zone_w.setValue(cfg.safe_zone_width_mm)
            self.spin_zone_w.blockSignals(False)
        if hasattr(self, "spin_zone_h"):
            self.spin_zone_h.blockSignals(True)
            self.spin_zone_h.setRange(min_zh, max(min_zh, limits.y_max_mm))
            self.spin_zone_h.setValue(cfg.safe_zone_height_mm)
            self.spin_zone_h.blockSignals(False)

        rot_val = float(getattr(cfg, "rotation_deg", 0.0)) % 360.0
        if hasattr(self, "slider_rotation"):
            self.slider_rotation.blockSignals(True)
            self.slider_rotation.setValue(int(round(rot_val)))
            self.slider_rotation.blockSignals(False)
        if hasattr(self, "spin_rotation"):
            self.spin_rotation.blockSignals(True)
            self.spin_rotation.setValue(rot_val)
            self.spin_rotation.blockSignals(False)

        if cfg.last_baud:
            b_idx = self.combo_baud.findText(str(cfg.last_baud))
            if b_idx >= 0:
                self.combo_baud.setCurrentIndex(b_idx)

        safety_max = getattr(cfg, "spindle_safety_max_pwm", 255)
        if hasattr(self, "lbl_safety_cap"):
            if safety_max >= 255:
                self.lbl_safety_cap.setText("Sin límite de seguridad activo")
            else:
                self.lbl_safety_cap.setText(f"Límite de seguridad activo: PWM ≤ {safety_max}")

        spd_pct = max(5, min(100, int(getattr(cfg, "stepper_speed_percent", 60))))
        if hasattr(self, "slider_traj_speed"):
            self.slider_traj_speed.blockSignals(True)
            self.slider_traj_speed.setValue(spd_pct)
            self.slider_traj_speed.blockSignals(False)
        if hasattr(self, "lbl_traj_speed_val"):
            self.lbl_traj_speed_val.setText(self._format_traj_speed_label(spd_pct))

    def _format_traj_speed_label(self, pct: int) -> str:
        delay_us = speed_percent_to_delay_us(pct)
        pitch = getattr(self.config_mgr.config, "screw_pitch_mm", DEFAULT_SCREW_PITCH_MM)
        spm = steps_per_mm_from_pitch(pitch)
        mm_min = estimate_linear_speed_mm_min(delay_us, spm)
        return f"{int(pct)}% (~{mm_min:.1f} mm/min)"

    def _on_traj_speed_changed(self, val: int):
        if hasattr(self, "lbl_traj_speed_val"):
            self.lbl_traj_speed_val.setText(self._format_traj_speed_label(val))
        if not self.slider_traj_speed.isSliderDown():
            self._apply_trajectory_speed(val)

    def _on_traj_speed_released(self):
        self._apply_trajectory_speed(self.slider_traj_speed.value())

    def _apply_trajectory_speed(self, pct: int):
        p = max(5, min(100, int(pct)))
        delay_us = speed_percent_to_delay_us(p)
        self.config_mgr.config.stepper_speed_percent = p
        self.config_mgr.config.step_delay_us = delay_us
        self.config_mgr.save()

        cmd = f"CAL:SPEED,{delay_us}"
        if self.streamer_thread and self.streamer_thread.isRunning():
            self.streamer_thread.enqueue_priority_command(cmd)
            self._log(f">> [VELOCIDAD EN VIVO] {cmd} ({self._format_traj_speed_label(p)})")
        elif self.serial_mgr.is_connected() and not self.is_alarm_active:
            self.serial_mgr.send_line(cmd)
            self._log(f">> {cmd} ({self._format_traj_speed_label(p)})")

    def _apply_tool_to_ui(self, tool: ToolPreset):
        self.spin_tool_dia.setValue(tool.diameter_mm)
        self.spin_tool_pwm.setValue(tool.spindle_pwm)
        self.spin_tool_feed.setValue(tool.feedrate_xy)

        self.spin_spindle_manual_pwm.setValue(tool.spindle_pwm)
        self.slider_spindle_pwm.setValue(tool.spindle_pwm)
        self._update_tool_marker_size(tool.diameter_mm)

    def _on_tool_selected(self, index: int):
        tool_name = self.combo_tools.currentText()
        tool = self.config_mgr.get_tool(tool_name)
        self._apply_tool_to_ui(tool)
        self.config_mgr.config.selected_tool = tool_name
        self.config_mgr.save()
        self._log(
            f"Herramienta seleccionada: {tool_name} (Diámetro: {tool.diameter_mm} mm, PWM: {tool.spindle_pwm}, Avance: {tool.feedrate_xy} mm/min)"
        )

    def _save_current_tool_preset(self, show_dialog: bool = True):
        tool_name = self.combo_tools.currentText()
        updated_tool = ToolPreset(
            name=tool_name,
            diameter_mm=self.spin_tool_dia.value(),
            spindle_pwm=self.spin_tool_pwm.value(),
            feedrate_xy=self.spin_tool_feed.value(),
        )
        self.config_mgr.set_tool(updated_tool)
        self._log(f"Preset '{tool_name}' guardado exitosamente en config.json.")
        if show_dialog:
            QMessageBox.information(
                self, "Preset Guardado",
                f"Los parámetros para '{tool_name}' se guardaron con éxito en config.json."
            )

    # =========================================================================
    # PARO DE EMERGENCIA (E-STOP) Y CONTROL DE ALARMA
    # =========================================================================
    def _trigger_emergency_stop(self):
        self.is_alarm_active = True

        if self.streamer_thread and self.streamer_thread.isRunning():
            self.streamer_thread.emergency_stop()

        self.serial_mgr.send_emergency_stop()

        self.is_spindle_manual_on = False
        self.btn_toggle_spindle.setText("⚙ Girar Husillo (CW)")
        self.btn_toggle_spindle.setObjectName("btn_warning")
        self.btn_toggle_spindle.setStyle(self.btn_toggle_spindle.style())
        self.lbl_spindle_rpm_status.setText("Estado: DETENIDO (E-STOP) | 0 RPM (0%)")
        self.lbl_spindle_rpm_status.setStyleSheet("color: #ef4444; font-family: monospace; font-size: 11px; font-weight: bold;")

        self.alarm_banner.show()
        self.lbl_status_badge.setText("● ALARMA E-STOP")
        self.lbl_status_badge.setStyleSheet("color: #ef4444; font-weight: bold; margin-left: 4px;")

        self._set_ui_controls_enabled(False)
        self.statusBar().showMessage("🛑 ¡PARO DE EMERGENCIA ACTIVADO! Sistema bloqueado.", 10000)
        self._log("🛑 PARO DE EMERGENCIA ACTIVADO. Husillo apagado y motores detenidos.", is_error=True)

    def _clear_alarm(self):
        if not self.serial_mgr.is_connected():
            self.is_alarm_active = False
            self.alarm_banner.hide()
            self._set_ui_controls_enabled(True)
            self.lbl_status_badge.setText("● Desconectado")
            self.lbl_status_badge.setStyleSheet("color: #ef4444; font-weight: bold; margin-left: 4px;")
            self._log("Alarma despejada sin conexión serial activa.")
            return

        self.serial_mgr.clear_alarm()
        self.is_alarm_active = False
        self.alarm_banner.hide()
        self._set_ui_controls_enabled(True)

        port = self.serial_mgr.current_port
        self.lbl_status_badge.setText(f"● Conectado ({port})")
        self.lbl_status_badge.setStyleSheet("color: #10b981; font-weight: bold; margin-left: 4px;")
        self.lbl_spindle_rpm_status.setText("Estado: DETENIDO | 0 RPM (0%)")
        self.lbl_spindle_rpm_status.setStyleSheet("color: #a1a1aa; font-family: monospace; font-size: 11px;")
        self.statusBar().showMessage("Alarma despejada. Fresadora CNC lista.", 5000)
        self._log("Alarma E-STOP despejada por el usuario. Sistema listo.")

    def _set_ui_controls_enabled(self, enabled: bool):
        self.btn_start.setEnabled(enabled and bool(self.generated_gcode))
        self.btn_pause.setEnabled(False)
        self.btn_stop.setEnabled(False)
        self.btn_toggle_spindle.setEnabled(enabled)
        self.slider_spindle_pwm.setEnabled(enabled)
        self.spin_spindle_manual_pwm.setEnabled(enabled)
        self.btn_jog_xp.setEnabled(enabled)
        self.btn_jog_xm.setEnabled(enabled)
        self.btn_jog_yp.setEnabled(enabled)
        self.btn_jog_ym.setEnabled(enabled)
        self.btn_jog_home.setEnabled(enabled)
        self.btn_go_center.setEnabled(enabled)
        self.btn_set_work_origin.setEnabled(enabled)
        self.btn_park_origin.setEnabled(enabled)
        self.btn_motors_off.setEnabled(enabled)
        self.input_cmd.setEnabled(enabled)
        if hasattr(self, "btn_calib_limits"):
            self.btn_calib_limits.setEnabled(enabled)

    # =========================================================================
    # CONTROL MANUAL DE HUSILLO (SPINDLE L298N)
    # =========================================================================
    def _on_spindle_slider_changed(self, val: int):
        self.spin_spindle_manual_pwm.blockSignals(True)
        self.spin_spindle_manual_pwm.setValue(val)
        self.spin_spindle_manual_pwm.blockSignals(False)
        self._update_spindle_rpm_label(val)
        if self.is_spindle_manual_on and self._confirm_serial_active():
            self.serial_mgr.send_line(f"M03 S{val}")

    def _on_spindle_spinbox_changed(self, val: int):
        self.slider_spindle_pwm.blockSignals(True)
        self.slider_spindle_pwm.setValue(val)
        self.slider_spindle_pwm.blockSignals(False)
        self._update_spindle_rpm_label(val)
        if self.is_spindle_manual_on and self._confirm_serial_active():
            self.serial_mgr.send_line(f"M03 S{val}")

    def _update_spindle_rpm_label(self, pwm: int):
        percent = int((pwm / 255.0) * 100)
        est_rpm = int((pwm / 255.0) * 12000)
        status_text = "GIRANDO (CW)" if self.is_spindle_manual_on else "DETENIDO"
        color = "#10b981" if self.is_spindle_manual_on else "#a1a1aa"
        self.lbl_spindle_rpm_status.setText(f"Estado: {status_text} | ~{est_rpm:,} RPM ({percent}%) | PWM={pwm}")
        self.lbl_spindle_rpm_status.setStyleSheet(f"color: {color}; font-family: monospace; font-size: 11px; font-weight: 600;")

    def _toggle_spindle_manual(self):
        if not self._confirm_serial_active():
            return

        if self.is_spindle_manual_on:
            self.serial_mgr.send_line("M05")
            self.is_spindle_manual_on = False
            self.btn_toggle_spindle.setText("⚙ Girar Husillo (CW)")
            self.btn_toggle_spindle.setObjectName("btn_warning")
            self.btn_toggle_spindle.setStyle(self.btn_toggle_spindle.style())
            self._update_spindle_rpm_label(self.spin_spindle_manual_pwm.value())
            self._log(">> M05 (Husillo detenido)")
        else:
            pwm = self.spin_spindle_manual_pwm.value()
            self.serial_mgr.send_line(f"M03 S{pwm}")
            self.is_spindle_manual_on = True
            self.btn_toggle_spindle.setText("⏹ Detener Husillo")
            self.btn_toggle_spindle.setObjectName("btn_danger")
            self.btn_toggle_spindle.setStyle(self.btn_toggle_spindle.style())
            self._update_spindle_rpm_label(pwm)
            self._log(f">> M03 S{pwm} (Husillo encendido en sentido horario CW)")

    # =========================================================================
    # GESTIÓN DE CONEXIÓN SERIAL REACTIVA
    # =========================================================================
    def _check_ports_periodically(self):
        ports = serial.tools.list_ports.comports()
        current_devices = {p.device.upper() for p in ports}

        if current_devices != self.last_detected_ports:
            self.last_detected_ports = current_devices
            self._update_ports_combo(ports)

        if self.serial_mgr.is_connected():
            connected_port = self.serial_mgr.current_port.upper()
            if connected_port and connected_port not in current_devices:
                if self.streamer_thread and self.streamer_thread.isRunning():
                    self.streamer_thread.stop()

                self.serial_mgr.disconnect()
                self.btn_conectar.setEnabled(True)
                self.btn_conectar.setText("Conectar")
                self.btn_conectar.setObjectName("btn_primary")
                self.btn_conectar.setStyle(self.btn_conectar.style())

                self.lbl_status_badge.setText("● Desconectado")
                self.lbl_status_badge.setStyleSheet("color: #ef4444; font-weight: bold; margin-left: 4px;")

                self._set_ui_machining_state(False)
                msg_alert = f"⚠️ ALERTA: Dispositivo en {connected_port} desconectado físicamente."
                self.statusBar().showMessage(msg_alert, 9000)
                self._log(msg_alert, is_error=True)

    def _update_ports_combo(self, ports):
        previous_selection = self.combo_ports.currentData()
        self.combo_ports.blockSignals(True)
        self.combo_ports.clear()

        if not ports:
            self.combo_ports.addItem("Sin puertos COM", userData="")
            if not self.serial_mgr.is_connected():
                self.btn_conectar.setEnabled(False)
            self.combo_ports.blockSignals(False)
            return

        target_index = 0
        for idx, p in enumerate(ports):
            desc = p.description or "Dispositivo Serie"
            label = f"{p.device} ({desc})"
            self.combo_ports.addItem(label, userData=p.device)
            if previous_selection and p.device.upper() == previous_selection.upper():
                target_index = idx

        self.combo_ports.setCurrentIndex(target_index)
        self.combo_ports.blockSignals(False)

        if not self.serial_mgr.is_connected() and not self.is_alarm_active:
            self.btn_conectar.setEnabled(True)

    def _refresh_ports(self):
        ports = serial.tools.list_ports.comports()
        self.last_detected_ports = {p.device.upper() for p in ports}
        self._update_ports_combo(ports)

    def _finish_disconnect(self):
        self.serial_mgr.disconnect()
        self.btn_conectar.setEnabled(True)
        self.btn_conectar.setText("Conectar")
        self.btn_conectar.setObjectName("btn_primary")
        self.btn_conectar.setStyle(self.btn_conectar.style())

        self.lbl_status_badge.setText("● Desconectado")
        self.lbl_status_badge.setStyleSheet("color: #ef4444; font-weight: bold; margin-left: 4px;")
        if not self.is_alarm_active:
            self._set_ui_controls_enabled(True)
        self.statusBar().showMessage("Conexión serial cerrada.", 4000)
        self._log("Conexión serial cerrada.")

    def _toggle_connection(self):
        if self.serial_mgr.is_connected():
            self._ensure_parked_at_origin_before_exit(self._finish_disconnect)
        else:
            dev = self.combo_ports.currentData()
            if not dev:
                QMessageBox.warning(self, "Aviso", "Selecciona un puerto COM válido.")
                return

            baud = int(self.combo_baud.currentText())

            self.btn_conectar.setEnabled(False)
            self.btn_conectar.setText("⏳ Conectando...")
            self.lbl_status_badge.setText("● Conectando...")
            self.lbl_status_badge.setStyleSheet("color: #f59e0b; font-weight: bold; margin-left: 4px;")
            self.statusBar().showMessage(f"Conectando a {dev}... Reiniciando placa...", 4000)

            self.connect_worker = ConnectWorker(self.serial_mgr, dev, baud)
            self.connect_worker.connection_finished.connect(self._on_connection_finished)
            self.connect_worker.start()

    def _on_connection_finished(self, success: bool, msg: str, port: str):
        self.btn_conectar.setEnabled(True)

        if success:
            self.btn_conectar.setText("🔌 Desconectar")
            self.btn_conectar.setObjectName("btn_danger")
            self.btn_conectar.setStyle(self.btn_conectar.style())

            self.lbl_status_badge.setText(f"● Conectado ({port})")
            self.lbl_status_badge.setStyleSheet("color: #10b981; font-weight: bold; margin-left: 4px;")
            self.statusBar().showMessage(f"Conectado exitosamente a {port}.", 5000)
            self._log(msg)
            self.config_mgr.config.last_port = port
            self.config_mgr.config.last_baud = int(self.combo_baud.currentText())
            self.config_mgr.save()

            pitch = getattr(self.config_mgr.config, "screw_pitch_mm", DEFAULT_SCREW_PITCH_MM)
            spm = steps_per_mm_from_pitch(pitch)
            self.serial_mgr.send_line(f"CAL:SCALE,{spm:.2f}")

            limits = self.config_mgr.config.axis_limits
            self.serial_mgr.send_line(f"CAL:LIMITS,{limits.x_max_steps},{limits.y_max_steps}")

            delay_us = getattr(self.config_mgr.config, "step_delay_us", 2194)
            self.serial_mgr.send_line(f"CAL:SPEED,{delay_us}")

            self.jog_worker.enqueue(["M114"], wait_for_ok=True)
        else:
            self.btn_conectar.setText("Conectar")
            self.btn_conectar.setObjectName("btn_primary")
            self.btn_conectar.setStyle(self.btn_conectar.style())

            self.lbl_status_badge.setText("● Desconectado")
            self.lbl_status_badge.setStyleSheet("color: #ef4444; font-weight: bold; margin-left: 4px;")
            self.statusBar().showMessage(f"Error: {msg}", 6000)
            self._log(msg, is_error=True)
            QMessageBox.critical(self, "Error de Conexión", msg)

    # =========================================================================
    # PLANO CARTESIANO 2D Y BROCA EN VIVO
    # =========================================================================
    def _get_orange_zone_bounds(self):
        """
        Fuente única de verdad para el recuadro naranja punteado.
        Retorna: (eff_margin, ox0, ox1, oy0, oy1, zw, zh) garantizando siempre
        0.0 <= ox0 < ox1 <= x_max_mm y 0.0 <= oy0 < oy1 <= y_max_mm.
        """
        limits = self.config_mgr.config.axis_limits
        w = float(limits.x_max_mm)
        h = float(limits.y_max_mm)
        margin_req = (
            self.spin_safety_margin.value()
            if hasattr(self, "spin_safety_margin")
            else getattr(self.config_mgr.config, "safety_margin_mm", 5.0)
        )
        zw_req = (
            self.spin_zone_w.value()
            if hasattr(self, "spin_zone_w")
            else getattr(self.config_mgr.config, "safe_zone_width_mm", None)
        )
        zh_req = (
            self.spin_zone_h.value()
            if hasattr(self, "spin_zone_h")
            else getattr(self.config_mgr.config, "safe_zone_height_mm", None)
        )
        return compute_safe_zone(w, h, margin_req, zone_width_mm=zw_req, zone_height_mm=zh_req)

    def _update_cartesian_boundary(self):
        limits = self.config_mgr.config.axis_limits
        w = float(limits.x_max_mm)
        h = float(limits.y_max_mm)
        bx = np.array([0.0, w, w, 0.0, 0.0], dtype=np.float32)
        by = np.array([0.0, 0.0, h, h, 0.0], dtype=np.float32)
        self.curve_boundary.setData(bx, by)

        _, sx0, sx1, sy0, sy1, _, _ = self._get_orange_zone_bounds()
        if hasattr(self, "curve_safe_margin"):
            sx = np.array([sx0, sx1, sx1, sx0, sx0], dtype=np.float32)
            sy = np.array([sy0, sy0, sy1, sy1, sy0], dtype=np.float32)
            self.curve_safe_margin.setData(sx, sy)

    def _update_tool_marker_size(self, dia_mm: float):
        pixel_size = max(12, int(dia_mm * 12.0))
        self.tool_halo.setSize(pixel_size)

    def _render_gcode_on_cartesian(self, gcode_lines: List[str]):
        (rx, ry), (cx, cy) = parse_gcode_trajectories(gcode_lines)
        self.curve_rapid.setData(rx, ry)
        self.curve_cut.setData(cx, cy)
        self._update_cartesian_boundary()

        limits = self.config_mgr.config.axis_limits
        w = float(limits.x_max_mm)
        h = float(limits.y_max_mm)
        margin_x = max(2.0, w * 0.08)
        margin_y = max(2.0, h * 0.08)
        self.plot_cartesian.setXRange(-margin_x, w + margin_x, padding=0)
        self.plot_cartesian.setYRange(-margin_y, h + margin_y, padding=0)

    def _update_work_origin_marker(self):
        if hasattr(self, "work_origin_marker"):
            self.work_origin_marker.setData([self.work_origin_x], [self.work_origin_y])

    def _on_realtime_position_received(self, x: float, y: float):
        limits = self.config_mgr.config.axis_limits
        clamped_x = max(0.0, min(float(x), limits.x_max_mm))
        clamped_y = max(0.0, min(float(y), limits.y_max_mm))
        self._update_tool_position(clamped_x, clamped_y, sync_target=False)

    def _update_tool_position(self, x: float, y: float, sync_target: bool = True):
        limits = self.config_mgr.config.axis_limits
        x = max(0.0, min(float(x), limits.x_max_mm))
        y = max(0.0, min(float(y), limits.y_max_mm))

        self.machine_x = x
        self.machine_y = y
        self.current_tool_x = x
        self.current_tool_y = y
        if sync_target:
            self.target_x = x
            self.target_y = y

        self.tool_halo.setData([x], [y])
        self.tool_dot.setData([x], [y])

        wx = x - self.work_origin_x
        wy = y - self.work_origin_y
        pos_str = f"Máq: X={x:.2f} Y={y:.2f}  |  Trab: X={wx:.2f} Y={wy:.2f} mm"
        self.lbl_head_pos.setText(pos_str)
        self.lbl_sb_pos.setText(f"Máq ({x:.2f}, {y:.2f}) | Trab ({wx:.2f}, {wy:.2f}) mm  ")

    # =========================================================================
    # PROCESAMIENTO DE IMAGEN DE TRAZO ÚNICO Y COMPILACIÓN G-CODE 2D
    # =========================================================================
    def _on_otsu_toggled(self, checked: bool):
        if hasattr(self, "slider_thresh"):
            self.slider_thresh.setEnabled(not checked)
        self._update_preview()

    def _on_thresh_slider_changed(self, val: int):
        if hasattr(self, "lbl_thresh_val"):
            self.lbl_thresh_val.setText(f"Umbral ({val}):")
        self._update_preview()

    def _on_canny_min_changed(self, val: int):
        self.lbl_canny_min.setText(f"Canny Min ({val}):")
        if val > self.slider_canny_max.value():
            self.slider_canny_max.setValue(val)
        self._update_preview()

    def _on_canny_max_changed(self, val: int):
        self.lbl_canny_max.setText(f"Canny Max ({val}):")
        if val < self.slider_canny_min.value():
            self.slider_canny_min.setValue(val)
        self._update_preview()

    def _on_safety_margin_changed(self, val: float):
        limits = self.config_mgr.config.axis_limits
        x_max = float(limits.x_max_mm)
        y_max = float(limits.y_max_mm)
        max_m = max(0.0, min(x_max, y_max) / 2.0 - 2.5)
        m = max(0.0, min(max_m, float(val)))

        zw = max(min(5.0, x_max), min(x_max, x_max - 2.0 * m))
        zh = max(min(5.0, y_max), min(y_max, y_max - 2.0 * m))

        if hasattr(self, "spin_zone_w"):
            self.spin_zone_w.blockSignals(True)
            self.spin_zone_w.setValue(zw)
            self.spin_zone_w.blockSignals(False)
        if hasattr(self, "spin_zone_h"):
            self.spin_zone_h.blockSignals(True)
            self.spin_zone_h.setValue(zh)
            self.spin_zone_h.blockSignals(False)

        self.config_mgr.config.safety_margin_mm = m
        self.config_mgr.config.safe_zone_width_mm = zw
        self.config_mgr.config.safe_zone_height_mm = zh
        self.config_mgr.save()

        self._update_cartesian_boundary()
        self._schedule_zone_preview_update()

    def _on_zone_size_changed(self, _=None):
        limits = self.config_mgr.config.axis_limits
        x_max = float(limits.x_max_mm)
        y_max = float(limits.y_max_mm)
        min_w = min(5.0, x_max)
        min_h = min(5.0, y_max)

        zw = max(min_w, min(x_max, float(self.spin_zone_w.value())))
        zh = max(min_h, min(y_max, float(self.spin_zone_h.value())))
        eff_margin = max(0.0, round(min((x_max - zw) / 2.0, (y_max - zh) / 2.0), 2))

        if hasattr(self, "spin_safety_margin"):
            self.spin_safety_margin.blockSignals(True)
            self.spin_safety_margin.setValue(eff_margin)
            self.spin_safety_margin.blockSignals(False)

        self.config_mgr.config.safe_zone_width_mm = zw
        self.config_mgr.config.safe_zone_height_mm = zh
        self.config_mgr.config.safety_margin_mm = eff_margin
        self.config_mgr.save()

        self._update_cartesian_boundary()
        self._schedule_zone_preview_update()

    def _set_rotation_angle(self, deg: float):
        angle = round(float(deg) % 360.0, 1)
        if hasattr(self, "slider_rotation"):
            self.slider_rotation.blockSignals(True)
            self.slider_rotation.setValue(int(round(angle)))
            self.slider_rotation.blockSignals(False)
        if hasattr(self, "spin_rotation"):
            self.spin_rotation.blockSignals(True)
            self.spin_rotation.setValue(angle)
            self.spin_rotation.blockSignals(False)
        self.config_mgr.config.rotation_deg = angle
        self.config_mgr.save()
        self._schedule_zone_preview_update()

    def _on_rotation_slider_changed(self, val: int):
        angle = float(val % 360)
        if hasattr(self, "spin_rotation"):
            self.spin_rotation.blockSignals(True)
            self.spin_rotation.setValue(angle)
            self.spin_rotation.blockSignals(False)
        self.config_mgr.config.rotation_deg = angle
        self.config_mgr.save()
        self._schedule_zone_preview_update()

    def _on_rotation_spin_changed(self, val: float):
        angle = round(float(val) % 360.0, 1)
        if hasattr(self, "slider_rotation"):
            self.slider_rotation.blockSignals(True)
            self.slider_rotation.setValue(int(round(angle)))
            self.slider_rotation.blockSignals(False)
        self.config_mgr.config.rotation_deg = angle
        self.config_mgr.save()
        self._schedule_zone_preview_update()

    def _auto_maximize_rotation(self) -> float:
        """Encuentra el ángulo óptimo que maximiza el tamaño de la figura dentro de la Zona Naranja."""
        if self.current_pil_img is None:
            return 0.0
        limits = self.config_mgr.config.axis_limits
        eff_m, _, _, _, _, zw, zh = self._get_orange_zone_bounds()
        base_res = extract_and_autoscale_image(
            pil_image=self.current_pil_img,
            params=self._build_edge_params(),
            x_max_mm=limits.x_max_mm,
            y_max_mm=limits.y_max_mm,
            safety_margin_mm=eff_m,
            scale_pct=100.0,
            zone_width_mm=zw,
            zone_height_mm=zh,
            rotation_deg=0.0,
        )
        if not base_res.contours_mm:
            return 0.0
        best_deg, _ = find_best_rotation_angle(base_res.contours_mm, zw, zh)
        self._set_rotation_angle(best_deg)
        self._on_zone_preview_debounce()
        self.statusBar().showMessage(f"✨ Rotación óptima aplicada: {best_deg:.1f}° para máximo tamaño en Zona Naranja.", 5000)
        return best_deg

    def _schedule_zone_preview_update(self):
        if self.current_pil_img is None:
            return
        if hasattr(self, "_preview_debounce_timer"):
            self._preview_debounce_timer.start(120)
        else:
            self._on_zone_preview_debounce()

    def _on_zone_preview_debounce(self):
        if self.current_pil_img is None:
            return
        self._update_preview()
        if self.generated_gcode and self.vector_contours_mm:
            config = self._build_config()
            generator = GCodeGenerator(config)
            self.generated_gcode, est_sec = generator.generate_vector_gcode(
                self.vector_contours_mm, apply_origin_offset=False
            )
            self._render_gcode_on_cartesian(self.generated_gcode)
            if self._last_scaling_result is not None and hasattr(self, "lbl_gcode_summary"):
                res = self._last_scaling_result
                _, _, _, _, _, zw, zh = self._get_orange_zone_bounds()
                rot_val = self.spin_rotation.value() if hasattr(self, "spin_rotation") else 0.0
                self.lbl_gcode_summary.setText(
                    f"Tamaño: {res.design_width_mm:.1f} × {res.design_height_mm:.1f} mm | Rotación: {rot_val:.0f}° | Zona naranja: {zw:.1f} × {zh:.1f} mm\n"
                    f"Margen libre: ≥ {res.real_min_margin_mm:.1f} mm | Contornos: {len(res.contours_mm)} | Líneas: {len(self.generated_gcode)}"
                )

    def _on_scale_pct_changed(self, val: float):
        self.config_mgr.config.scale_pct = val
        self.config_mgr.save()
        self._update_preview()

    def _on_pause_between_paths_toggled(self, checked: bool):
        self.config_mgr.config.pause_between_paths = checked
        self.config_mgr.save()

    def _build_edge_params(self) -> EdgeDetectionParams:
        is_centerline = hasattr(self, "combo_edge_mode") and self.combo_edge_mode.currentIndex() == 1
        use_otsu = self.chk_otsu.isChecked() if hasattr(self, "chk_otsu") else True
        thresh_val = self.slider_thresh.value() if hasattr(self, "slider_thresh") else 128
        inc_holes = self.chk_include_holes.isChecked() if hasattr(self, "chk_include_holes") else False

        return EdgeDetectionParams(
            mode="centerline" if is_centerline else "contour",
            threshold_val=thresh_val,
            use_otsu=use_otsu,
            invert=self.chk_invert.isChecked(),
            include_holes=inc_holes,
            min_contour_length_px=self.spin_min_len.value() if hasattr(self, "spin_min_len") else 12.0,
            approx_tol_mm=self.spin_approx_mm.value() if hasattr(self, "spin_approx_mm") else 0.25,
        )

    def _build_config(self) -> GCodeConfig:
        preset_pwm = self.spin_tool_pwm.value()
        safety_max = getattr(self.config_mgr.config, "spindle_safety_max_pwm", 255)
        effective_pwm = min(preset_pwm, safety_max)
        margin_val = (
            self.spin_safety_margin.value()
            if hasattr(self, "spin_safety_margin")
            else getattr(self.config_mgr.config, "safety_margin_mm", 5.0)
        )
        pause_paths = (
            self.chk_pause_between_paths.isChecked()
            if hasattr(self, "chk_pause_between_paths")
            else getattr(self.config_mgr.config, "pause_between_paths", False)
        )

        eff_margin, ox0, ox1, oy0, oy1, _, _ = self._get_orange_zone_bounds()
        limits = self.config_mgr.config.axis_limits

        return GCodeConfig(
            width_mm=self.spin_w.value(),
            height_mm=self.spin_h.value(),
            feedrate=self.spin_tool_feed.value(),
            rapid_feedrate=500.0,
            spindle_pwm=effective_pwm,
            spindle_safety_max_pwm=safety_max,
            brightness=1.0,
            contrast=1.2,
            invert=self.chk_invert.isChecked(),
            mode="vector",
            vector_method="otsu",
            passes=1,
            tool_name=self.combo_tools.currentText(),
            tool_diameter_mm=self.spin_tool_dia.value(),
            spin_up_dwell=self.spin_spin_up_dwell.value(),
            origin_x=self.work_origin_x,
            origin_y=self.work_origin_y,
            pause_between_paths=pause_paths,
            safety_margin_mm=eff_margin,
            safe_bounds_mm=(ox0, ox1, oy0, oy1),
            machine_limits_mm=(float(limits.x_max_mm), float(limits.y_max_mm)),
        )

    def _run_safe_vision_pipeline(self) -> Optional[SafeScalingResult]:
        if self.current_pil_img is None:
            return None
        limits = self.config_mgr.config.axis_limits
        anchor = (
            "work_origin"
            if (hasattr(self, "combo_anchor_mode") and self.combo_anchor_mode.currentIndex() == 1)
            else "center"
        )
        margin_val = self.spin_safety_margin.value() if hasattr(self, "spin_safety_margin") else 5.0
        scale_pct = self.spin_scale_pct.value() if hasattr(self, "spin_scale_pct") else 100.0
        zw_val = self.spin_zone_w.value() if hasattr(self, "spin_zone_w") else None
        zh_val = self.spin_zone_h.value() if hasattr(self, "spin_zone_h") else None
        rot_val = self.spin_rotation.value() if hasattr(self, "spin_rotation") else 0.0

        return extract_and_autoscale_image(
            pil_image=self.current_pil_img,
            params=self._build_edge_params(),
            x_max_mm=limits.x_max_mm,
            y_max_mm=limits.y_max_mm,
            safety_margin_mm=margin_val,
            scale_pct=scale_pct,
            anchor_mode=anchor,
            work_origin=(self.work_origin_x, self.work_origin_y),
            zone_width_mm=zw_val,
            zone_height_mm=zh_val,
            rotation_deg=rot_val,
        )

    def _update_preview(self):
        self._update_cartesian_boundary()
        if self.current_pil_img is None:
            return

        res = self._run_safe_vision_pipeline()
        if res is None:
            return

        preview_pil = Image.fromarray(res.preview_rgb)
        self.processed_preview_img = preview_pil
        self.vector_contours_mm = res.contours_mm
        self._last_scaling_result = res

        qimg = self._pil_to_qimage(preview_pil)
        pix_full = QPixmap.fromImage(qimg).scaled(
            360, 320, Qt.AspectRatioMode.KeepAspectRatio, Qt.TransformationMode.SmoothTransformation
        )
        self.lbl_img_processed.setPixmap(pix_full)

        if hasattr(self, "lbl_edge_thumb"):
            max_tw = max(160, min(250, self.lbl_edge_thumb.width() - 8))
            pix_thumb = QPixmap.fromImage(qimg).scaled(
                max_tw, 114, Qt.AspectRatioMode.KeepAspectRatio, Qt.TransformationMode.SmoothTransformation
            )
            self.lbl_edge_thumb.setPixmap(pix_thumb)

        cut_pts_x: List[float] = []
        cut_pts_y: List[float] = []
        rapid_pts_x: List[float] = []
        rapid_pts_y: List[float] = []

        curr_x = self.machine_x
        curr_y = self.machine_y

        for poly in self.vector_contours_mm:
            if len(poly) < 2:
                continue
            rapid_pts_x.extend([curr_x, poly[0, 0], np.nan])
            rapid_pts_y.extend([curr_y, poly[0, 1], np.nan])

            for i in range(len(poly) - 1):
                cut_pts_x.extend([poly[i, 0], poly[i + 1, 0], np.nan])
                cut_pts_y.extend([poly[i, 1], poly[i + 1, 1], np.nan])

            curr_x = poly[-1, 0]
            curr_y = poly[-1, 1]

        self.curve_rapid.setData(np.array(rapid_pts_x, dtype=np.float32), np.array(rapid_pts_y, dtype=np.float32))
        self.curve_cut.setData(np.array(cut_pts_x, dtype=np.float32), np.array(cut_pts_y, dtype=np.float32))

        if hasattr(self, "lbl_gcode_summary"):
            _, _, _, _, _, zw, zh = self._get_orange_zone_bounds()
            rot_val = self.spin_rotation.value() if hasattr(self, "spin_rotation") else 0.0
            self.lbl_gcode_summary.setText(
                f"Tamaño: {res.design_width_mm:.1f} × {res.design_height_mm:.1f} mm | Rotación: {rot_val:.0f}° | Zona naranja: {zw:.1f} × {zh:.1f} mm\n"
                f"Margen libre: ≥ {res.real_min_margin_mm:.1f} mm | Contornos: {len(res.contours_mm)} | Líneas: {len(self.generated_gcode)}"
            )

    def _generate_gcode_action(self):
        if self.current_pil_img is None:
            QMessageBox.warning(self, "Aviso", "Primero carga una imagen o diseño.")
            return

        res = self._run_safe_vision_pipeline()
        if res is None or not res.contours_mm:
            QMessageBox.warning(self, "Sin contornos", "No se detectaron figuras con los parámetros actuales.")
            return

        self.vector_contours_mm = res.contours_mm
        self._last_scaling_result = res

        if res.origin_was_clamped:
            self.statusBar().showMessage(
                f"⚠ Posición ajustada automáticamente para respetar el margen de seguridad de {res.effective_margin_mm:.1f} mm.",
                6000
            )

        config = self._build_config()
        generator = GCodeGenerator(config)
        self.generated_gcode, est_sec = generator.generate_vector_gcode(
            self.vector_contours_mm, apply_origin_offset=False
        )
        mins, secs = divmod(int(est_sec), 60)
        total_lines = len(self.generated_gcode)

        self.lbl_stats.setText(
            f"Broca: {config.tool_name} | {res.design_width_mm:.1f}×{res.design_height_mm:.1f} mm | "
            f"Est: {mins}m {secs}s"
        )
        if hasattr(self, "lbl_gcode_summary"):
            _, _, _, _, _, zw, zh = self._get_orange_zone_bounds()
            rot_val = self.spin_rotation.value() if hasattr(self, "spin_rotation") else 0.0
            self.lbl_gcode_summary.setText(
                f"Tamaño: {res.design_width_mm:.1f} × {res.design_height_mm:.1f} mm | Rotación: {rot_val:.0f}° | Zona naranja: {zw:.1f} × {zh:.1f} mm\n"
                f"Margen libre: ≥ {res.real_min_margin_mm:.1f} mm | Contornos: {len(res.contours_mm)} | Líneas: {total_lines}"
            )
        self.btn_start.setEnabled(not self.is_alarm_active)

        self._render_gcode_on_cartesian(self.generated_gcode)
        self.tab_preview.setCurrentIndex(0)
        self._log(
            f"G-Code 2D de 1 pasada generado: {len(res.contours_mm)} contornos, "
            f"{res.design_width_mm:.1f}×{res.design_height_mm:.1f} mm (margen libre ≥ {res.real_min_margin_mm:.1f} mm)."
        )

    # =========================================================================
    # CARGA DE ARCHIVO UNICODE SEGURA Y GEOMETRÍA
    # =========================================================================
    def _load_image_dialog(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "Seleccionar Imagen / Figura", "",
            "Imágenes (*.png *.jpg *.jpeg *.bmp);;Todos los archivos (*.*)"
        )
        if not path:
            return
        self.load_image_from_path(path)

    def load_image_from_path(self, path: str) -> bool:
        try:
            self.current_pil_img = load_image_unicode(path)
            orig_w, orig_h = self.current_pil_img.size
            self.aspect_ratio = orig_w / float(max(1, orig_h))

            qimg = self._pil_to_qimage(self.current_pil_img)
            pix = QPixmap.fromImage(qimg).scaled(
                360, 320, Qt.AspectRatioMode.KeepAspectRatio, Qt.TransformationMode.SmoothTransformation
            )
            self.lbl_img_original.setPixmap(pix)

            self.generated_gcode = []
            self._update_preview()
            self._log(f"Diseño cargado: {os.path.basename(path)} ({orig_w}×{orig_h} px)")
            return True
        except Exception as e:
            QMessageBox.critical(self, "Error al Cargar", f"No se pudo cargar la imagen:\n{str(e)}")
            return False

    def _on_width_changed(self, val: float):
        if self.chk_aspect.isChecked() and self.current_pil_img is not None and self.aspect_ratio > 0:
            self.spin_h.blockSignals(True)
            self.spin_h.setValue(round(val / self.aspect_ratio, 2))
            self.spin_h.blockSignals(False)
        self._update_cartesian_boundary()
        self._update_preview()

    def _on_height_changed(self, val: float):
        if self.chk_aspect.isChecked() and self.current_pil_img is not None and self.aspect_ratio > 0:
            self.spin_w.blockSignals(True)
            self.spin_w.setValue(round(val * self.aspect_ratio, 2))
            self.spin_w.blockSignals(False)
        self._update_cartesian_boundary()
        self._update_preview()

    # =========================================================================
    # CONTROL MANUAL MONOEJE DETERMINISTA (JOGGING XY)
    # =========================================================================
    def _get_selected_dist(self) -> float:
        if self.rb_01.isChecked():
            return 0.1
        if self.rb_1.isChecked():
            return 1.0
        if self.rb_10.isChecked():
            return 10.0
        return 5.0

    def _send_jog(self, dx_sign: int, dy_sign: int) -> bool:
        if not self._confirm_serial_active():
            return False

        dist = abs(float(self._get_selected_dist()))
        limits = self.config_mgr.config.axis_limits

        nuevo_x = self.target_x
        nuevo_y = self.target_y

        if dx_sign != 0:
            raw_x = self.target_x + float(dx_sign) * dist
            nuevo_x = round(max(0.0, min(raw_x, limits.x_max_mm)), 3)
            actual_dx = abs(nuevo_x - self.target_x)
            if actual_dx < 0.001:
                edge = limits.x_max_mm if dx_sign > 0 else 0.0
                msg = f"🛑 Eje X ya está en el límite ({edge:.2f} mm)"
                self.statusBar().showMessage(msg, 4000)
                self._log(msg, is_error=True)
                return False
            if actual_dx < dist - 0.001:
                msg = f"⚠ Movimiento recortado al límite seguro X = {nuevo_x:.2f} mm"
                self.statusBar().showMessage(msg, 4500)
                self._log(msg)

        if dy_sign != 0:
            raw_y = self.target_y + float(dy_sign) * dist
            nuevo_y = round(max(0.0, min(raw_y, limits.y_max_mm)), 3)
            actual_dy = abs(nuevo_y - self.target_y)
            if actual_dy < 0.001:
                edge = limits.y_max_mm if dy_sign > 0 else 0.0
                msg = f"🛑 Eje Y ya está en el límite ({edge:.2f} mm)"
                self.statusBar().showMessage(msg, 4000)
                self._log(msg, is_error=True)
                return False
            if actual_dy < dist - 0.001:
                msg = f"⚠ Movimiento recortado al límite seguro Y = {nuevo_y:.2f} mm"
                self.statusBar().showMessage(msg, 4500)
                self._log(msg)

        self.target_x = nuevo_x
        self.target_y = nuevo_y

        parts = []
        if dx_sign != 0:
            parts.append(f"X{nuevo_x:.2f}")
        if dy_sign != 0:
            parts.append(f"Y{nuevo_y:.2f}")
        if not parts:
            return False

        cmds = ["G90", "G00 " + " ".join(parts)]
        self.jog_worker.enqueue(cmds, wait_for_ok=True)
        self._update_tool_position(nuevo_x, nuevo_y, sync_target=True)
        self._log(f">> JOG: {cmds[-1]} mm")
        return True

    def _goto_xy_coords(self) -> bool:
        if not self._confirm_serial_active():
            return False
        limits = self.config_mgr.config.axis_limits
        tx = round(max(0.0, min(self.spin_goto_x.value(), limits.x_max_mm)), 2)
        ty = round(max(0.0, min(self.spin_goto_y.value(), limits.y_max_mm)), 2)
        self.target_x = tx
        self.target_y = ty
        self.jog_worker.enqueue(["G90", f"G00 X{tx:.2f} Y{ty:.2f}"], wait_for_ok=True)
        self._update_tool_position(tx, ty, sync_target=True)
        self._log(f">> IR A: G00 X{tx:.2f} Y{ty:.2f} mm")
        return True

    def _stop_manual_jog(self):
        self.jog_worker.cancel_pending()
        if self.serial_mgr.is_connected():
            self.serial_mgr.send_line("!")
            self.serial_mgr.send_line("M999")
            self.jog_worker.enqueue(["M114"], wait_for_ok=True)
        self.target_x = self.machine_x
        self.target_y = self.machine_y
        self.statusBar().showMessage("⏹ Movimiento manual detenido.", 4000)
        self._log("⏹ Movimiento manual cancelado por el usuario.")

    def _set_work_origin_here(self):
        self.work_origin_x = round(self.machine_x, 2)
        self.work_origin_y = round(self.machine_y, 2)
        self.config_mgr.config.work_origin_x = self.work_origin_x
        self.config_mgr.config.work_origin_y = self.work_origin_y
        self.config_mgr.save()

        self._update_work_origin_marker()
        self._update_tool_position(self.machine_x, self.machine_y, sync_target=False)
        self._update_preview()
        msg = f"🎯 Punto de Inicio de Mecanizado fijado en ({self.work_origin_x:.2f}, {self.work_origin_y:.2f}) mm (límites intactos)."
        self.statusBar().showMessage(msg, 6000)
        self._log(msg)

    def _sync_position_from_calibration(self, x_mm: float, y_mm: float):
        self._update_tool_position(x_mm, y_mm, sync_target=True)
        if self.serial_mgr.is_connected():
            self.jog_worker.enqueue(["M114"], wait_for_ok=True)

    def _sync_zero_from_calibration(self, axis: Optional[str] = None):
        if axis is None:
            self._update_tool_position(0.0, 0.0, sync_target=True)
        elif axis == 'X':
            self._update_tool_position(0.0, self.machine_y, sync_target=True)
        elif axis == 'Y':
            self._update_tool_position(self.machine_x, 0.0, sync_target=True)

    def _go_to_center(self) -> bool:
        if not self._confirm_serial_active():
            return False
        limits = self.config_mgr.config.axis_limits
        cx = round(limits.x_max_mm / 2.0, 2)
        cy = round(limits.y_max_mm / 2.0, 2)
        self.target_x = cx
        self.target_y = cy
        self.jog_worker.enqueue(["M05", "G90", f"G00 X{cx:.2f} Y{cy:.2f}"], wait_for_ok=True)
        self.is_spindle_manual_on = False
        self._update_spindle_rpm_label(self.spin_spindle_manual_pwm.value())
        self._update_tool_position(cx, cy, sync_target=True)
        msg = f"⊕ Desplazando al centro de la mesa: ({cx:.2f}, {cy:.2f}) mm"
        self.statusBar().showMessage(msg, 5000)
        self._log(f">> G90 / G00 X{cx:.2f} Y{cy:.2f} (Centro de la mesa)")
        return True

    def _park_at_origin(self) -> bool:
        if not self._confirm_serial_active():
            return False
        cmds = ["M05", "G90", "G00 X0.00 Y0.00", "M18"]
        self.jog_worker.enqueue(cmds, wait_for_ok=True)
        self.is_spindle_manual_on = False
        self._update_spindle_rpm_label(self.spin_spindle_manual_pwm.value())
        self._update_tool_position(0.0, 0.0, sync_target=True)
        msg = "🅿️ Máquina aparcada en (0, 0) — Lista para próxima sesión"
        self.statusBar().showMessage(msg, 7000)
        self._log(msg)
        return True

    def _go_home(self):
        self._park_at_origin()

    def _motors_off(self):
        if self._confirm_serial_active():
            self.serial_mgr.send_line("M18")
            self._log(">> M18 (Bobinas desenergizadas - Protección térmica)")

    def _confirm_serial_active(self) -> bool:
        if self.is_alarm_active:
            QMessageBox.warning(
                self, "Alarma Activa",
                "El sistema está en ALARMA por Paro de Emergencia.\nHaz clic en 'Despejar Alarma' antes de continuar."
            )
            return False
        if not self.serial_mgr.is_connected():
            QMessageBox.warning(self, "Sin Conexión", "Conecta primero el puerto serie de la fresadora CNC.")
            return False
        return True

    # =========================================================================
    # LÓGICA DE STREAMING Y EJECUCIÓN (QTHREAD)
    # =========================================================================
    def _validate_gcode_for_limits(self, gcode_lines: List[str], show_dialog: bool = True) -> bool:
        limits = self.config_mgr.config.axis_limits
        is_valid, violations = validate_gcode_within_limits(
            gcode_lines, limits.x_max_mm, limits.y_max_mm
        )
        if not is_valid:
            preview = "\n".join(violations[:6])
            if len(violations) > 6:
                preview += f"\n... y {len(violations) - 6} infracciones más."
            self._log(f"🛑 Arranque bloqueado: G-Code fuera de límites ({violations[0]})", is_error=True)
            if show_dialog:
                QMessageBox.warning(
                    self,
                    "🛑 G-Code Fuera de Límites Operacionales",
                    f"El programa G-Code supera el área segura calibrada "
                    f"({limits.x_max_mm:.2f} × {limits.y_max_mm:.2f} mm):\n\n{preview}\n\n"
                    f"Ajusta el tamaño del diseño o recalibra los límites antes de iniciar."
                )
        return is_valid

    def _start_machining(self):
        if not self._confirm_serial_active():
            return
        if not self.generated_gcode:
            QMessageBox.warning(self, "Aviso", "Genera primero el programa G-Code.")
            return
        if not self._validate_gcode_for_limits(self.generated_gcode, show_dialog=True):
            return

        tool_name = self.combo_tools.currentText()
        preset_pwm = self.spin_tool_pwm.value()
        safety_max = getattr(self.config_mgr.config, "spindle_safety_max_pwm", 255)
        effective_pwm = min(preset_pwm, safety_max)

        pwm_note = (
            f"PWM {effective_pwm} (Limitado por seguridad, preset: {preset_pwm})"
            if effective_pwm < preset_pwm else f"PWM {effective_pwm}"
        )
        info_msg = (
            f"¿Deseas iniciar el grabado CNC 2D (1 sola pasada)?\n\n"
            f"- Herramienta: {tool_name} (Ø {self.spin_tool_dia.value()} mm)\n"
            f"- Velocidad Spindle (L298N): {pwm_note} (~{int(effective_pwm/255*12000):,} RPM)\n"
            f"- Avance de corte XY: {self.spin_tool_feed.value()} mm/min\n"
            f"- Punto de inicio (Work Origin): ({self.work_origin_x:.2f}, {self.work_origin_y:.2f}) mm\n"
            f"- Spin-up Dwell: {self.spin_spin_up_dwell.value()} s\n\n"
            f"⚠️ Ajusta manualmente la altura de la broca y asegura que el material esté firme."
        )
        reply = QMessageBox.question(
            self, "Confirmar Grabado CNC 2D", info_msg,
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No
        )
        if reply != QMessageBox.StandardButton.Yes:
            return

        self._set_ui_machining_state(True)
        self.tab_preview.setCurrentIndex(0)

        limits = self.config_mgr.config.axis_limits
        self.streamer_thread = GCodeStreamerThread(
            self.serial_mgr,
            self.generated_gcode,
            initial_pos=(self.machine_x, self.machine_y),
            spindle_pwm=effective_pwm,
            spin_up_dwell=self.spin_spin_up_dwell.value(),
            axis_limits=(limits.x_max_mm, limits.y_max_mm)
        )
        self.streamer_thread.progress_updated.connect(self._on_progress_update)
        self.streamer_thread.position_updated.connect(self._update_tool_position)
        self.streamer_thread.log_emitted.connect(self._log)
        self.streamer_thread.status_changed.connect(self._on_streamer_status)
        self.streamer_thread.tool_lift_pause_requested.connect(self._on_tool_lift_pause_requested)
        self.streamer_thread.finished_successfully.connect(self._on_streamer_finished)
        self.streamer_thread.stopped_or_failed.connect(self._on_streamer_stopped)
        self.streamer_thread.start()

    def _on_tool_lift_pause_requested(self, msg: str):
        self.btn_pause.setText("▶ Reanudar")
        self.btn_pause.setObjectName("btn_pause_active")
        self.btn_pause.setStyle(self.btn_pause.style())
        QMessageBox.information(self, "⏸ Levantar Broca entre Trazos", msg)

    def _on_serial_pause_state_changed(self, state: str):
        if state == "PAUSED":
            self.statusBar().showMessage("⏸ Mecanizado en PAUSA (motores y L298N detenidos)", 0)
        elif state == "RESUMING_SPINDLE":
            self.statusBar().showMessage("🔄 Acelerando broca L298N (2.5 s)...", 4000)
        elif state == "RESUMED":
            self.statusBar().showMessage("▶ Grabado reanudado", 5000)

    def _toggle_pause(self):
        if self.streamer_thread and self.streamer_thread.isRunning():
            if not self.streamer_thread._is_paused:
                self.streamer_thread.pause()
                self.btn_pause.setText("▶ Reanudar")
                self.btn_pause.setObjectName("btn_pause_active")
                self.btn_pause.setStyle(self.btn_pause.style())
                self.statusBar().showMessage("⏸ Mecanizado en PAUSA (motores y L298N detenidos)", 0)
            else:
                self.btn_pause.setText("⏸ Pausar")
                self.btn_pause.setObjectName("")
                self.btn_pause.setStyle(self.btn_pause.style())
                self.statusBar().showMessage("🔄 Acelerando broca L298N (2.5 s)...", 4000)
                self.streamer_thread.resume()

    def _stop_machining(self):
        if self.streamer_thread and self.streamer_thread.isRunning():
            self.streamer_thread.stop()
            self._log("Detención de mecanizado solicitada por el usuario...", is_error=True)

    def _on_progress_update(self, current: int, total: int, percent: float, eta_str: str):
        self.progress_bar.setValue(int(percent))
        self.lbl_progress_info.setText(f"Líneas: {current} / {total} ({percent:.1f}%)")
        self.lbl_eta.setText(f"ETA: {eta_str}")

    def _on_streamer_status(self, msg: str):
        self.lbl_stats.setText(msg)
        if any(k in msg for k in ("PAUSA", "Acelerando broca", "reanudado")):
            self.statusBar().showMessage(msg, 5000)

    def _on_streamer_finished(self):
        self._set_ui_machining_state(False)
        self.progress_bar.setValue(100)
        self.is_spindle_manual_on = False
        self._update_spindle_rpm_label(self.spin_spindle_manual_pwm.value())

        if self.serial_mgr.is_connected():
            self.serial_mgr.send_line("M05")

        msg_box = QMessageBox(self)
        msg_box.setIcon(QMessageBox.Icon.Information)
        msg_box.setWindowTitle("✅ Grabado Finalizado")
        msg_box.setText(
            "El grabado ha terminado y el husillo está apagado.\n\n"
            "Retira el material o levanta la broca y pulsa 'Aparcar en (0, 0)' "
            "para regresar al origen y conservar la calibración para tu próxima sesión."
        )
        btn_park = msg_box.addButton("🏠 Aparcar en (0, 0)", QMessageBox.ButtonRole.AcceptRole)
        msg_box.addButton("Dejar en posición actual", QMessageBox.ButtonRole.RejectRole)
        msg_box.setDefaultButton(btn_park)
        msg_box.exec()

        if msg_box.clickedButton() == btn_park:
            self._park_at_origin()

    def _on_streamer_stopped(self, reason: str):
        self._set_ui_machining_state(False)
        self.is_spindle_manual_on = False
        self._update_spindle_rpm_label(self.spin_spindle_manual_pwm.value())
        self._log(f"Proceso detenido: {reason}", is_error=True)

    def _set_ui_machining_state(self, is_machining: bool):
        self.btn_start.setEnabled(not is_machining and not self.is_alarm_active)
        self.btn_pause.setEnabled(is_machining and not self.is_alarm_active)
        self.btn_pause.setText("⏸ Pausar")
        self.btn_pause.setObjectName("")
        self.btn_pause.setStyle(self.btn_pause.style())
        self.btn_stop.setEnabled(is_machining and not self.is_alarm_active)
        self.btn_gen_gcode.setEnabled(not is_machining and not self.is_alarm_active)
        self.btn_toggle_spindle.setEnabled(not is_machining and not self.is_alarm_active)

    # =========================================================================
    # COMANDOS MANUALES Y REGISTRO (CONSOLA)
    # =========================================================================
    def _send_manual_command(self):
        cmd = self.input_cmd.text().strip()
        if not cmd:
            return
        if not self._confirm_serial_active():
            return

        self.serial_mgr.send_line(cmd)
        self._log(f">> {cmd}")
        self.input_cmd.clear()

        if not (self.streamer_thread and self.streamer_thread.isRunning()):
            QTimer.singleShot(150, self._read_direct_serial_response)

    def _read_direct_serial_response(self):
        resp = self.serial_mgr.read_line(timeout=0.2)
        if resp:
            self._log(f"<< {resp}")

    def _log(self, text: str, is_error: bool = False):
        color = "#ef4444" if is_error else ("#38bdf8" if text.startswith(">>") else "#10b981")
        self.txt_console.append(f"<span style='color: {color};'>{text}</span>")
        sb = self.txt_console.verticalScrollBar()
        sb.setValue(sb.maximum())

    @staticmethod
    def _pil_to_qimage(pil_img: Image.Image) -> QImage:
        if pil_img.mode != "RGB":
            pil_img = pil_img.convert("RGB")
        w, h = pil_img.size
        data = pil_img.tobytes("raw", "RGB")
        return QImage(data, w, h, w * 3, QImage.Format.Format_RGB888)

    def _ensure_parked_at_origin_before_exit(self, on_complete):
        """
        Flujo unificado de retorno automático al origen (0, 0) al desconectar o cerrar la app:
        1. Si no hay conexión serial o hay alarma E-STOP: ejecuta on_complete de inmediato.
        2. Si ya está en (0, 0) (<= 0.05 mm): NO envía ningún G00 (solo M05 y M18) y llama on_complete.
        3. Si NO está en (0, 0): detiene fresado si corre, envía M05 -> G90 -> G00 X0.00 Y0.00 -> M18
           y espera de forma no bloqueante (manteniendo E-STOP activo) antes de llamar on_complete.
        """
        if not self.serial_mgr.is_connected() or self.is_alarm_active:
            on_complete()
            return

        if abs(self.machine_x) <= 0.05 and abs(self.machine_y) <= 0.05:
            self.serial_mgr.send_line("M05")
            self.serial_mgr.send_line("M18")
            self.is_spindle_manual_on = False
            self._update_spindle_rpm_label(self.spin_spindle_manual_pwm.value())
            on_complete()
            return

        if self.streamer_thread and self.streamer_thread.isRunning():
            self.streamer_thread.stop()
            self.streamer_thread.wait(800)

        self.statusBar().showMessage("🏠 Retornando al origen (0, 0) antes de desconectar/cerrar...", 15000)
        self._log("🏠 Retornando automáticamente al origen (0, 0) antes de desconectar/cerrar...")
        cmds = ["M05", "G90", "G00 X0.00 Y0.00", "M18"]
        self.jog_worker.enqueue(cmds, wait_for_ok=True)
        self.is_spindle_manual_on = False
        self._update_spindle_rpm_label(self.spin_spindle_manual_pwm.value())
        self._update_tool_position(0.0, 0.0, sync_target=True)

        if getattr(self.serial_mgr, "serial_port", None) is None:
            on_complete()
            return

        self._set_ui_controls_enabled(False)
        self.btn_conectar.setEnabled(False)

        def _poll_park_done():
            if self.is_alarm_active or not self.serial_mgr.is_connected():
                on_complete()
                return
            if getattr(self.jog_worker, "_queue", None) is not None and self.jog_worker._queue.unfinished_tasks > 0:
                QTimer.singleShot(120, _poll_park_done)
                return
            on_complete()

        QTimer.singleShot(120, _poll_park_done)

    def _finish_close_after_park(self):
        self._closing_after_park = True
        self.close()

    def closeEvent(self, event):
        if (
            not self._closing_after_park
            and self.serial_mgr.is_connected()
            and not self.is_alarm_active
        ):
            if getattr(self.serial_mgr, "serial_port", None) is not None and (
                abs(self.machine_x) > 0.05 or abs(self.machine_y) > 0.05
            ):
                event.ignore()
                self._ensure_parked_at_origin_before_exit(self._finish_close_after_park)
                return
            else:
                self._ensure_parked_at_origin_before_exit(lambda: None)

        if hasattr(self, "port_scan_timer") and self.port_scan_timer.isActive():
            self.port_scan_timer.stop()

        if hasattr(self, "jog_worker") and self.jog_worker.isRunning():
            self.jog_worker.shutdown()

        if self.streamer_thread and self.streamer_thread.isRunning():
            self.streamer_thread.stop()
            self.streamer_thread.wait(1000)

        if self.connect_worker and self.connect_worker.isRunning():
            self.connect_worker.wait(500)

        try:
            self.config_mgr.config.last_machine_pos = [
                round(self.machine_x, 3),
                round(self.machine_y, 3),
            ]
            self.config_mgr.save()
        except Exception:
            pass

        self.serial_mgr.disconnect()
        event.accept()
