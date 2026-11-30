# Mini Grabadora / Fresadora CNC 2D (XY + Husillo DC)

Aplicación de escritorio en **Python (PyQt6 + PyQtGraph + OpenCV)** y firmware dedicado para **Arduino Nano** diseñada para controlar una **Mini Grabadora CNC 2D** con área útil de **50 × 60 mm**, dos motores paso a paso **28BYJ-48** con drivers **ULN2003** alimentados a **6 V**, transmisión por **tornillos M5** calibrados empíricamente a **1517 pasos/mm** (`1.35 mm/vuelta`) y husillo DC controlado por PWM mediante driver **L298N**.

![Interfaz Principal del Controlador CNC](docs/images/Programa_cnc_controler.png)

---

## Características Principales

- **Extracción de Contornos de Una Sola Pasada (OpenCV):**
  - Detección automática de polaridad figura/fondo sin el doble trazo de Canny.
  - Dos modos de vectorización: **Contorno Único / Figuras y Logos** (con descarte automático de contornos concéntricos duplicados en dibujos de línea fina) y **Línea Central** mediante esqueletización Zhang-Suen.
  - Generación de G-Code 2D puro (`G21`, `G90`, `M03`/`M05`, `G04`, `G00`/`G01`, `M18`) sin comandos de Eje Z y con deduplicación de segmentos.
- **Zona Naranja Ajustable y Candado de Límites Físicos:**
  - Control directo de **Margen (`0.0 mm` en adelante)**, **Ancho Zona** y **Alto Zona** dentro de los límites calibrados (`50 × 60 mm`), con actualización inmediata en el plano cartesiano 2D y re-escalado en vivo del diseño.
- **Rotación Vectorial Libre (`0°–360°`) + `✨ Auto-Máx`:**
  - Rotación geométrica previa al escalado para conservar rectas exactas y búsqueda automática del ángulo que maximiza el tamaño de la figura dentro de la Zona Naranja.
- **Telemetría en Vivo y Control Seguro:**
  - Lectura en tiempo real de posición (`POS:x,y`) y trazado de broca en el plano cartesiano `PyQtGraph`.
  - **Pausa y Reanudación Real (`@` / `~`):** frena al instante motores y husillo L298N incluso a mitad de un segmento `G01`, y al reanudar reactiva el husillo durante `2.5 s` antes de continuar desde el paso exacto.
  - **Regulación de Velocidad de Trayectoria (`5%–100%` → `7500–1150 µs`):** ajustable en reposo o inyectada en caliente durante el grabado (`CAL:SPEED`).
  - **Retorno Automático al Origen `(0, 0)`:** al desconectar el puerto COM o cerrar la aplicación, aparca automáticamente en `(0, 0)` y libera bobinas (`M18`) para conservar la calibración entre sesiones.
  - **Paro de Emergencia (`E-STOP`):** botón prioritario y atajos globales (`Esc` / `Espacio`).

---

## Mapa de Pines y Conexiones (Arduino Nano)

> **Importante:** Conectar una **tierra común (`GND`)** entre el Arduino Nano, la fuente externa de **6 V** de los ULN2003 y la alimentación del **L298N**. Además, **retirar el jumper negro del pin `ENA`** del módulo L298N para habilitar el control PWM desde `D11`.

| Componente / Eje | Pin en Driver | Pin Arduino Nano | Notas |
| :--- | :--- | :--- | :--- |
| **Eje X** (28BYJ-48 + ULN2003) | `IN1`, `IN2`, `IN3`, `IN4` | `D2`, `D3`, `D4`, `D5` | Alimentación ULN2003 a **6 V** externos |
| **Eje Y** (28BYJ-48 + ULN2003) | `IN1`, `IN2`, `IN3`, `IN4` | `D6`, `D7`, `D8`, `D9` | Alimentación ULN2003 a **6 V** externos |
| **Husillo DC** (Driver L298N) | `ENA` (Velocidad PWM) | `D11` | **Quitar jumper negro** en `ENA` |
| **Husillo DC** (Driver L298N) | `IN1` (Giro Horario CW) | `D12` | Nivel `HIGH` al activar `M03` |
| **Husillo DC** (Driver L298N) | `IN2` (Referencia) | `D13` | Nivel `LOW` fijo |
| **Referencia Eléctrica** | `GND` (ULN2003 + L298N + Fuentes) | `GND` | **GND común obligatorio** |

![Esquema de Conexiones Eléctricas CNC](docs/images/conexiones-cnc.png)

---

## Galería de Módulos y Funcionamiento

### Calibración de Ejes y Límites
Asistente dedicado para calibrar la carrera física `X`/`Y`, el paso del tornillo (`1517 pasos/mm`), la velocidad base de los 28BYJ-48 y ejecutar la prueba de límites en 1 ciclo.

![Dashboard de Calibración CNC](docs/images/dashboard_calibracion_cnc.png)

### Biblioteca de Brocas y Husillo
Permite gestionar presets de herramientas (`1.0 mm`, `1.5 mm`, `2.5 mm` o personalizada) con su diámetro, PWM máximo del husillo L298N y avance `XY`.

![Biblioteca de Brocas](docs/images/Biblioteca_brocas.png)

### Extracción de Contornos con OpenCV
Vectorización de una sola pasada con detección automática de fondo, selección entre Contorno Único o Línea Central, rotación vectorial y ajuste de Zona Naranja.

![Extracción de Contornos de Imágenes](docs/images/extraccion_contornos_imagenes.png)

### Generación y Vista Previa de Código G
Compila trazos `G21`/`G90`/`G00`/`G01` en 2D puro dentro de la zona segura naranja y muestra en el plano cartesiano 2D los cortes cian y traslados rápidos.

![Generación de Código G 2D](docs/images/generacion_codigo_G.png)

### Monitor Serial y Telemetría
Consola en vivo para inspeccionar comandos enviados, respuestas `ok`, telemetría de posición `POS:x,y` y envío directo de instrucciones manuales al Arduino Nano.

![Monitor Serial CNC](docs/images/monitor_serial_cnc.png)

---

## Estructura del Repositorio

```text
.
├── main.py                              # Punto de entrada de la aplicación PyQt6
├── crear_acceso_directo.py              # Crea acceso directo silencioso en el Escritorio (Windows)
├── config.json                          # Configuración persistente (brocas, límites, zona naranja, velocidad)
├── requirements.txt                     # Dependencias Python exactas
├── test_cnc_system.py                   # Suite de pruebas unitarias y de interfaz
├── app/
│   ├── main_window.py                   # Ventana principal 2D, plano cartesiano y controles
│   ├── settings_dialog.py               # Diálogo de brocas, calibración angular y prueba de límites
│   ├── image_processor.py               # Visión OpenCV (trazo único, rotación vectorial, auto-escalado)
│   ├── gcode_generator.py               # Generador G-Code 2D de 1 sola pasada y validador de límites
│   ├── serial_manager.py                # Comunicación serial, cola de jogging, E-STOP y pausa (@/~)
│   ├── streamer_thread.py               # Hilo QThread de envío G-Code con inyección prioritaria
│   ├── config_manager.py                # Gestor de persistencia en config.json
│   └── ui_styles.py                     # Hoja de estilos QSS (tema oscuro industrial)
├── assets/
│   ├── cnc_icon.ico                     # Icono nativo Windows
│   └── cnc_icon.png                     # Icono PNG de la aplicación
├── docs/
│   └── images/                          # Capturas de la interfaz y esquema de conexiones
└── cnc_fresado_controller/
    └── cnc_fresado_controller.ino       # Firmware completo para Arduino Nano (115200 baudios)
```

---

## Instalación y Ejecución en Windows

1. **Clonar el repositorio:**
   ```powershell
   git clone <URL_DEL_REPOSITORIO>
   cd "Proyecto LASER app"
   ```

2. **Crear y activar un entorno virtual (`.venv`):**
   ```powershell
   python -m venv .venv
   .\.venv\Scripts\Activate.ps1
   ```

3. **Instalar las dependencias:**
   ```powershell
   pip install -r requirements.txt
   ```

4. **Cargar el firmware en el Arduino Nano:**
   - Abre `cnc_fresado_controller/cnc_fresado_controller.ino` en **Arduino IDE**.
   - Selecciona la placa **Arduino Nano** (ATmega328P / Old Bootloader según tu placa) y el puerto COM correspondiente.
   - Haz clic en **Subir (Upload)**.

5. **Ejecutar la aplicación:**
   ```powershell
   python main.py
   ```
   Opcionalmente, para generar un acceso directo en el Escritorio de Windows sin ventana de consola negra:
   ```powershell
   python crear_acceso_directo.py
   ```

6. **Ejecutar las pruebas automatizadas (opcional):**
   ```powershell
   python test_cnc_system.py -v
   ```
