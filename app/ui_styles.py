"""
Estilos visuales modernos (Dark Theme QSS) para la Fresadora / Grabadora Mecánica CNC 2D.
Diseñado con arquitectura estable sin saltos de layout ni solapamientos.
"""

DARK_THEME_QSS = """
/* Ventana Principal y Fondos */
QMainWindow, QWidget {
    background-color: #121316;
    color: #e4e4e7;
    font-family: 'Segoe UI', 'Inter', -apple-system, sans-serif;
    font-size: 12.5px;
}

/* Barra Superior y Barra Inferior Fija de Ejecución */
QFrame#top_control_bar, QFrame#bottom_exec_bar {
    background-color: #18191d;
    border: 1px solid #27272a;
    border-radius: 8px;
}

/* Tarjetas y Grupos (QGroupBox) */
QGroupBox {
    background-color: #1a1b1e;
    border: 1px solid #27272a;
    border-radius: 8px;
    margin-top: 12px;
    padding: 6px;
    font-weight: 600;
    color: #93c5fd;
}

QGroupBox::title {
    subcontrol-origin: margin;
    subcontrol-position: top left;
    padding: 2px 8px;
    background-color: #27272a;
    border-radius: 4px;
    color: #38bdf8;
    font-size: 11px;
    text-transform: uppercase;
    letter-spacing: 0.4px;
}

/* Botones Generales (sin desplazamiento de padding en :pressed para evitar saltos de layout) */
QPushButton {
    background-color: #27272a;
    color: #f4f4f5;
    border: 1px solid #3f3f46;
    border-radius: 6px;
    padding: 6px 10px;
    font-weight: 500;
}

QPushButton:hover {
    background-color: #3f3f46;
    border-color: #52525b;
}

QPushButton:pressed {
    background-color: #18181b;
}

QPushButton:disabled {
    background-color: #18181b;
    color: #52525b;
    border-color: #27272a;
}

/* BOTÓN DE PARO DE EMERGENCIA (E-STOP) */
QPushButton#btn_estop {
    background-color: #b91c1c;
    color: #ffffff;
    border: 2px solid #ef4444;
    border-radius: 7px;
    font-size: 12.5px;
    font-weight: 800;
    letter-spacing: 0.5px;
    padding: 6px 12px;
}

QPushButton#btn_estop:hover {
    background-color: #dc2626;
    border-color: #f87171;
}

QPushButton#btn_estop:pressed {
    background-color: #991b1b;
    border-color: #fca5a5;
}

/* BOTÓN DE DESPEJAR ALARMA */
QPushButton#btn_reset_alarm {
    background-color: #d97706;
    color: #ffffff;
    border: 1px solid #f59e0b;
    border-radius: 6px;
    font-weight: 700;
    padding: 6px 12px;
}

QPushButton#btn_reset_alarm:hover {
    background-color: #b45309;
}

/* BANNER DE ALARMA */
QFrame#alarm_banner {
    background-color: #450a0a;
    border: 2px solid #ef4444;
    border-radius: 8px;
}

/* Botones de Acción Primaria */
QPushButton#btn_primary {
    background-color: #0284c7;
    color: #ffffff;
    border: 1px solid #0369a1;
    font-weight: 600;
}

QPushButton#btn_primary:hover {
    background-color: #0369a1;
    border-color: #075985;
}

QPushButton#btn_primary:pressed {
    background-color: #075985;
}

/* Botones de Éxito / Inicio */
QPushButton#btn_success {
    background-color: #059669;
    color: #ffffff;
    border: 1px solid #047857;
    font-weight: 700;
}

QPushButton#btn_success:hover {
    background-color: #047857;
    border-color: #065f46;
}

QPushButton#btn_success:pressed {
    background-color: #064e3b;
}

QPushButton#btn_success:disabled {
    background-color: #052e1e;
    color: #4b5563;
    border-color: #064e3b;
}

/* Botones de Peligro / Parada */
QPushButton#btn_danger {
    background-color: #dc2626;
    color: #ffffff;
    border: 1px solid #b91c1c;
    font-weight: 600;
}

QPushButton#btn_danger:hover {
    background-color: #b91c1c;
    border-color: #991b1b;
}

QPushButton#btn_danger:pressed {
    background-color: #7f1d1d;
}

QPushButton#btn_danger:disabled {
    background-color: #3b0808;
    color: #4b5563;
    border-color: #7f1d1d;
}

/* Estado de Pausa Activa (botón ámbar) */
QPushButton#btn_pause_active {
    background-color: #d97706;
    color: #ffffff;
    border: 1px solid #b45309;
    font-weight: 700;
}

QPushButton#btn_pause_active:hover {
    background-color: #b45309;
    border-color: #92400e;
}

QPushButton#btn_pause_active:pressed {
    background-color: #78350f;
}

/* Botón de Advertencia / Spindle Spin */
QPushButton#btn_warning {
    background-color: #d97706;
    color: #ffffff;
    border: 1px solid #b45309;
    font-weight: 600;
}

QPushButton#btn_warning:hover {
    background-color: #b45309;
}

QPushButton#btn_warning:pressed {
    background-color: #78350f;
}

QPushButton#btn_warning:disabled {
    background-color: #3b1f00;
    color: #4b5563;
    border-color: #78350f;
}

/* Botones de la Cruceta XY (tamaño uniforme sin desplazamientos) */
QPushButton.jog_btn {
    background-color: #222328;
    color: #38bdf8;
    font-size: 13.5px;
    font-weight: bold;
    border: 1px solid #32353e;
    border-radius: 6px;
    padding: 0px 4px;
    margin: 0px;
}

QPushButton.jog_btn:hover {
    background-color: #0284c7;
    color: #ffffff;
    border-color: #38bdf8;
}

QPushButton.jog_btn:pressed {
    background-color: #0369a1;
    color: #ffffff;
}

/* ScrollArea limpio para pestañas laterales */
QScrollArea {
    background-color: transparent;
    border: none;
}

QScrollArea > QWidget > QWidget {
    background-color: transparent;
}

/* Divisor Central QSplitter */
QSplitter::handle {
    background-color: #27272a;
    border-radius: 2px;
}

QSplitter::handle:hover {
    background-color: #38bdf8;
}

/* Controles de Entrada (ComboBox, SpinBox, LineEdit) */
QComboBox, QSpinBox, QDoubleSpinBox, QLineEdit {
    background-color: #1e1f24;
    color: #f4f4f5;
    border: 1px solid #2e3038;
    border-radius: 6px;
    padding: 5px 8px;
    selection-background-color: #0284c7;
}

QComboBox:hover, QSpinBox:hover, QDoubleSpinBox:hover, QLineEdit:hover {
    border-color: #38bdf8;
}

QComboBox::drop-down {
    subcontrol-origin: padding;
    subcontrol-position: top right;
    width: 20px;
    border-left: 1px solid #2e3038;
}

QComboBox QAbstractItemView {
    background-color: #1a1b1e;
    color: #f4f4f5;
    selection-background-color: #0284c7;
    border: 1px solid #3f3f46;
}

/* Sliders Horizontales */
QSlider::groove:horizontal {
    border: 1px solid #27272a;
    height: 6px;
    background: #1e1f24;
    border-radius: 3px;
}

QSlider::sub-page:horizontal {
    background: #0284c7;
    border-radius: 3px;
}

QSlider::handle:horizontal {
    background: #38bdf8;
    border: 1px solid #0284c7;
    width: 15px;
    margin-top: -5px;
    margin-bottom: -5px;
    border-radius: 7px;
}

QSlider::handle:horizontal:hover {
    background: #7dd3fc;
}

/* Pestañas (QTabWidget) */
QTabWidget::pane {
    border: 1px solid #27272a;
    background-color: #16171a;
    border-radius: 6px;
}

QTabBar::tab {
    background-color: #1e1f24;
    color: #a1a1aa;
    padding: 7px 12px;
    margin-right: 3px;
    border-top-left-radius: 6px;
    border-top-right-radius: 6px;
    border: 1px solid #27272a;
    border-bottom: none;
    font-weight: 600;
}

QTabBar::tab:selected {
    background-color: #16171a;
    color: #38bdf8;
    border-color: #27272a;
    border-bottom: 2px solid #38bdf8;
}

/* Barra de Progreso */
QProgressBar {
    border: 1px solid #27272a;
    border-radius: 6px;
    text-align: center;
    background-color: #121316;
    color: #ffffff;
    font-weight: bold;
    min-height: 20px;
    max-height: 22px;
}

QProgressBar::chunk {
    background-color: #0284c7;
    border-radius: 5px;
}

/* Monitor Serie / Terminal */
QTextEdit {
    background-color: #0d0e11;
    color: #10b981;
    font-family: 'Consolas', 'Fira Code', 'Courier New', monospace;
    font-size: 11.5px;
    border: 1px solid #27272a;
    border-radius: 6px;
    padding: 8px;
}

/* CheckBox y RadioButton */
QCheckBox, QRadioButton {
    spacing: 6px;
    color: #e4e4e7;
}

QCheckBox::indicator, QRadioButton::indicator {
    width: 15px;
    height: 15px;
    background-color: #1e1f24;
    border: 1px solid #3f3f46;
    border-radius: 3px;
}

QRadioButton::indicator {
    border-radius: 8px;
}

QCheckBox::indicator:checked, QRadioButton::indicator:checked {
    background-color: #0284c7;
    border-color: #38bdf8;
}

/* Barra de Estado */
QStatusBar {
    background-color: #121316;
    color: #a1a1aa;
    border-top: 1px solid #27272a;
}
"""
# Fin de DARK_THEME_QSS

