"""
Generador de G-Code 2D de Pasada Única (XY + Husillo DC L298N) para Fresadora / Grabadora Mecánica CNC.
Emite únicamente instrucciones 2D (X, Y, M03/M05, G04, M18) en 1 sola pasada estricta, sin comandos Z,
con deduplicación geométrica de segmentos repetidos y filtro de puntos consecutivos (< 0.15 mm).
"""

from dataclasses import dataclass
from typing import List, Optional, Set, Tuple
import re
from PIL import Image, ImageEnhance
import numpy as np
import cv2

from app.image_processor import binarize_foreground_mask


@dataclass
class GCodeConfig:
    width_mm: float = 50.0             # Ancho deseado en mm
    height_mm: float = 60.0            # Alto deseado en mm
    pixel_pitch_mm: float = 0.15       # Paso por píxel para raster (0.10 a 0.25 mm)
    feedrate: float = 70.0             # Velocidad de avance de corte XY (mm/min)
    rapid_feedrate: float = 500.0      # Velocidad de traslado rápido G00 (mm/min)
    spindle_pwm: int = 255             # Velocidad de rotación PWM L298N (0-255)
    brightness: float = 1.0            # Factor de brillo
    contrast: float = 1.2              # Factor de contraste
    invert: bool = False               # Invertir colores
    dither_method: str = "Floyd-Steinberg"

    # Parámetros para vectorizado OpenCV (sin doble trazo Canny)
    mode: str = "vector"               # "vector" o "raster"
    vector_method: str = "otsu"        # "otsu" o "fixed"
    threshold_value: int = 128         # Umbral fijo (0-255)
    canny_min: int = 50                # Mantenido por compatibilidad
    canny_max: int = 150               # Mantenido por compatibilidad
    gaussian_ksize: int = 3            # Filtro Gaussiano
    epsilon: float = 1.2               # Parámetro épsilon de simplificación
    min_contour_area: float = 6.0      # Área mínima en px

    # Parámetros de Fresado Mecánico CNC 2D (1 sola pasada fija)
    passes: int = 1                    # Forzado estrictamente a 1 sola pasada en 2D
    tool_name: str = "Broca 1.0 mm"
    tool_diameter_mm: float = 1.0      # Diámetro de la broca
    spin_up_dwell: float = 2.0         # Dwell de aceleración del husillo en segundos (1.0 a 5.0 s)
    origin_x: float = 0.0              # Desplazamiento Work Origin X en coordenadas de máquina (mm)
    origin_y: float = 0.0              # Desplazamiento Work Origin Y en coordenadas de máquina (mm)
    spindle_safety_max_pwm: int = 255  # Techo de seguridad PWM para M03 S...
    pause_between_paths: bool = False  # Insertar ;PAUSE_TOOL_LIFT entre contornos separados
    safety_margin_mm: float = 5.0      # Margen de seguridad verificado (mm)
    safe_bounds_mm: Optional[Tuple[float, float, float, float]] = None  # (ox0, ox1, oy0, oy1) Zona Naranja
    machine_limits_mm: Optional[Tuple[float, float]] = None             # (x_max_mm, y_max_mm) Límites físicos


def deduplicate_contour_chains(
    contours_mm: List[np.ndarray],
    offset_xy: Tuple[float, float] = (0.0, 0.0),
    min_pt_dist_mm: float = 0.15
) -> List[np.ndarray]:
    """
    Limpia puntos consecutivos a menos de min_pt_dist_mm y elimina segmentos repetidos
    (en igual sentido o sentido inverso) garantizando estrictamente 1 sola pasada por trazo.
    """
    ox, oy = float(offset_xy[0]), float(offset_xy[1])
    seen_segments: Set[Tuple[Tuple[int, int], Tuple[int, int]]] = set()
    clean_chains: List[np.ndarray] = []

    def quant_pt(pt: np.ndarray) -> Tuple[int, int]:
        # Cuantización a centésima de milímetro (resolución del G-Code X0.00 Y0.00)
        return (int(round(float(pt[0]) * 100.0)), int(round(float(pt[1]) * 100.0)))

    def seg_key(a: np.ndarray, b: np.ndarray):
        qa, qb = quant_pt(a), quant_pt(b)
        return (qa, qb) if qa <= qb else (qb, qa)

    for raw in contours_mm:
        if raw is None or len(raw) < 2:
            continue

        pts = np.empty((len(raw), 2), dtype=np.float64)
        pts[:, 0] = raw[:, 0] + ox
        pts[:, 1] = raw[:, 1] + oy

        # 1. Filtrar puntos consecutivos a menos de min_pt_dist_mm
        filtered = [pts[0]]
        for p in pts[1:]:
            if float(np.hypot(p[0] - filtered[-1][0], p[1] - filtered[-1][1])) >= min_pt_dist_mm:
                filtered.append(p)

        if len(filtered) < 2:
            continue

        # Evitar ida y vuelta de un segmento simple de 2 vértices [A, B, A]
        if len(filtered) == 3 and float(np.hypot(filtered[0][0] - filtered[2][0], filtered[0][1] - filtered[2][1])) < min_pt_dist_mm:
            filtered = filtered[:2]

        # 2. Dividir/podar cualquier segmento ya grabado anteriormente
        current_chain = [filtered[0]]
        for nxt in filtered[1:]:
            sk = seg_key(current_chain[-1], nxt)
            if sk[0] == sk[1]:
                continue
            if sk in seen_segments:
                if len(current_chain) >= 2:
                    clean_chains.append(np.array(current_chain, dtype=np.float64))
                current_chain = [nxt]
            else:
                seen_segments.add(sk)
                current_chain.append(nxt)

        if len(current_chain) >= 2:
            clean_chains.append(np.array(current_chain, dtype=np.float64))

    return clean_chains


class GCodeGenerator:
    def __init__(self, config: GCodeConfig):
        self.config = config
        self.config.passes = 1  # Fuerza estrictamente 1 sola pasada

    # =========================================================================
    # MODO RASTER 2D (DITHERING / TRAMADO MECÁNICO XY)
    # =========================================================================
    def process_image(self, pil_image: Image.Image) -> Tuple[Image.Image, np.ndarray]:
        pitch = max(0.05, self.config.pixel_pitch_mm)
        target_w_px = max(10, int(round(self.config.width_mm / pitch)))
        target_h_px = max(10, int(round(self.config.height_mm / pitch)))

        resized = pil_image.resize((target_w_px, target_h_px), Image.Resampling.LANCZOS)
        gray = resized.convert("L")

        if abs(self.config.brightness - 1.0) > 0.01:
            gray = ImageEnhance.Brightness(gray).enhance(self.config.brightness)

        if abs(self.config.contrast - 1.0) > 0.01:
            gray = ImageEnhance.Contrast(gray).enhance(self.config.contrast)

        if self.config.dither_method == "Floyd-Steinberg":
            dithered = gray.convert("1", dither=Image.Dither.FLOYDSTEINBERG)
        else:
            threshold = 128
            dithered = gray.point(lambda x: 255 if x > threshold else 0, mode="1")

        arr = np.array(dithered)
        cut_matrix = (arr == 0)
        if self.config.invert:
            cut_matrix = ~cut_matrix

        return dithered, cut_matrix

    def generate_gcode(self, cut_matrix: np.ndarray) -> Tuple[List[str], float]:
        """Genera G-Code raster 2D (XY) en una sola pasada sin comandos de Eje Z."""
        h_px, w_px = cut_matrix.shape
        pitch_x = self.config.width_mm / w_px
        pitch_y = self.config.height_mm / h_px
        ox = float(self.config.origin_x)
        oy = float(self.config.origin_y)
        pwm_seguro = max(0, min(255, int(min(self.config.spindle_pwm, self.config.spindle_safety_max_pwm))))

        gcode: List[str] = [
            "; --- PROGRAMA G-CODE RASTER 2D (XY) PARA FRESADORA CNC ---",
            f"; Herramienta: {self.config.tool_name} (Diametro: {self.config.tool_diameter_mm:.1f} mm)",
            f"; Dimensiones: {self.config.width_mm:.2f} x {self.config.height_mm:.2f} mm | Origen: ({ox:.2f}, {oy:.2f})",
            f"; Velocidad Husillo (PWM L298N): {pwm_seguro} (0-255) | Pasadas: 1",
            f"; Avance XY F: {self.config.feedrate:.0f} mm/min",
            "G21 ; Unidades en milimetros",
            "G90 ; Coordenadas absolutas",
            "M05 ; Asegurar husillo apagado al inicio",
            f"G00 X{ox:.3f} Y{oy:.3f} F{self.config.rapid_feedrate:.0f} ; Ir a punto de inicio",
            f"M03 S{pwm_seguro} ; Encender husillo DC (Sentido Horario CW)",
            f"G04 P{self.config.spin_up_dwell:.1f} ; Dwell de aceleracion del husillo (Spin-up)",
        ]

        total_cut_distance = 0.0
        total_rapid_distance = 0.0
        last_x = ox
        last_y = oy

        for row in range(h_px):
            y_mm = (h_px - 1 - row) * pitch_y + oy
            row_data = cut_matrix[row]
            if not np.any(row_data):
                continue

            go_right = (row % 2 == 0)
            segments: List[Tuple[float, float]] = []
            in_segment = False
            seg_start = 0

            indices = range(w_px) if go_right else range(w_px - 1, -1, -1)
            for col in indices:
                is_black = row_data[col]
                if is_black and not in_segment:
                    in_segment = True
                    seg_start = col
                elif not is_black and in_segment:
                    in_segment = False
                    seg_end = col - 1 if go_right else col + 1
                    segments.append((seg_start * pitch_x + ox, ((seg_end + 1) if go_right else seg_end) * pitch_x + ox))

            if in_segment:
                seg_end = w_px - 1 if go_right else 0
                segments.append((seg_start * pitch_x + ox, ((seg_end + 1) if go_right else seg_end) * pitch_x + ox))

            for x_start, x_end in segments:
                if abs(last_x - x_start) > 0.005 or abs(last_y - y_mm) > 0.005:
                    total_rapid_distance += np.hypot(x_start - last_x, y_mm - last_y)
                    gcode.append(f"G00 X{x_start:.3f} Y{y_mm:.3f} F{self.config.rapid_feedrate:.0f}")

                total_cut_distance += abs(x_end - x_start)
                gcode.append(f"G01 X{x_end:.3f} Y{y_mm:.3f} F{self.config.feedrate:.0f}")
                last_x = x_end
                last_y = y_mm

        gcode.append("M05 ; Apagar husillo DC (PWM = 0)")
        gcode.append(f"G00 X{ox:.3f} Y{oy:.3f} ; Retorno a punto de inicio")
        gcode.append("M18 ; Desenergizar bobinas (enfriamiento)")
        gcode.append("; --- FIN DE TRABAJO ---")

        t_cut = (total_cut_distance / (self.config.feedrate / 60.0)) if self.config.feedrate > 0 else 0
        t_rapid = (total_rapid_distance / (self.config.rapid_feedrate / 60.0)) if self.config.rapid_feedrate > 0 else 0
        return gcode, t_cut + t_rapid + self.config.spin_up_dwell

    # =========================================================================
    # MODO VECTORIAL 2D DE CONTORNO ÚNICO (SIN DOBLE TRAZO CANNY)
    # =========================================================================
    def process_vector_image(self, pil_image: Image.Image) -> Tuple[Image.Image, List[np.ndarray], Tuple[int, int]]:
        if pil_image.mode in ("RGBA", "LA") or (pil_image.mode == "P" and "transparency" in pil_image.info):
            bg = Image.new("RGBA", pil_image.size, (255, 255, 255, 255))
            blended = Image.alpha_composite(bg, pil_image.convert("RGBA"))
            rgb_arr = np.array(blended.convert("RGB"))
        else:
            rgb_arr = np.array(pil_image.convert("RGB"))

        h_px, w_px = rgb_arr.shape[:2]
        gray = cv2.cvtColor(rgb_arr, cv2.COLOR_RGB2GRAY)

        alpha = float(self.config.contrast)
        beta = float((self.config.brightness - 1.0) * 100.0)
        adjusted = cv2.convertScaleAbs(gray, alpha=alpha, beta=beta)

        use_otsu = "fixed" not in self.config.vector_method.lower()
        binary_img = binarize_foreground_mask(
            gray=adjusted,
            use_otsu=use_otsu,
            threshold_val=int(self.config.threshold_value),
            invert=self.config.invert
        )

        # Extracción limpia de contorno exterior único (nunca sobre cv2.Canny)
        contours, _ = cv2.findContours(binary_img, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        simplified_px: List[np.ndarray] = []
        eps = max(0.2, float(self.config.epsilon))
        for c in contours:
            area = cv2.contourArea(c)
            arc_len = cv2.arcLength(c, closed=True)
            if area < self.config.min_contour_area or arc_len < 6.0:
                continue
            poly = cv2.approxPolyDP(c, epsilon=eps, closed=True)
            pts = poly.reshape(-1, 2)
            if len(pts) >= 3:
                pts = np.vstack([pts, pts[0:1]])
                simplified_px.append(pts)

        return Image.fromarray(binary_img), simplified_px, (w_px, h_px)

    def optimize_and_scale_contours(
        self,
        contours_px: List[np.ndarray],
        img_size_px: Tuple[int, int],
        start_pos: Tuple[float, float] = (0.0, 0.0)
    ) -> List[np.ndarray]:
        w_px, h_px = img_size_px
        if w_px <= 0 or h_px <= 0 or not contours_px:
            return []

        scale_x = self.config.width_mm / float(w_px)
        scale_y = self.config.height_mm / float(h_px)
        ox = float(self.config.origin_x)
        oy = float(self.config.origin_y)

        mm_contours: List[np.ndarray] = []
        for poly_px in contours_px:
            pts_mm = np.empty_like(poly_px, dtype=np.float64)
            pts_mm[:, 0] = np.clip(poly_px[:, 0] * scale_x, 0.0, self.config.width_mm) + ox
            pts_mm[:, 1] = np.clip((h_px - poly_px[:, 1]) * scale_y, 0.0, self.config.height_mm) + oy
            mm_contours.append(pts_mm)

        return mm_contours

    def generate_vector_gcode(
        self,
        ordered_contours_mm: List[np.ndarray],
        apply_origin_offset: bool = True
    ) -> Tuple[List[str], float]:
        """
        Genera programa G-Code vectorial 100% 2D puro en UNA SOLA PASADA (sin comandos Z):
        - Filtra puntos consecutivos < 0.15 mm y descarta cualquier segmento repetido.
        - Cabecera: G21, G90, M05.
        - Por cada contorno: G00 al inicio -> M03 S{pwm_seguro} + G04 -> G01 punto a punto -> M05.
        - Opcional ;PAUSE_TOOL_LIFT entre trazos separados.
        """
        ox = float(self.config.origin_x)
        oy = float(self.config.origin_y)
        off_x = ox if apply_origin_offset else 0.0
        off_y = oy if apply_origin_offset else 0.0
        pwm_seguro = max(0, min(255, int(min(self.config.spindle_pwm, self.config.spindle_safety_max_pwm))))

        valid_contours = deduplicate_contour_chains(
            ordered_contours_mm,
            offset_xy=(off_x, off_y),
            min_pt_dist_mm=0.15
        )

        # Clamping estricto dentro de la Zona Naranja y los Límites Físicos Calibrados
        if self.config.safe_bounds_mm is not None or self.config.machine_limits_mm is not None:
            bx0, bx1, by0, by1 = (
                self.config.safe_bounds_mm
                if self.config.safe_bounds_mm is not None
                else (0.0, float("inf"), 0.0, float("inf"))
            )
            if self.config.machine_limits_mm is not None:
                mx_lim, my_lim = float(self.config.machine_limits_mm[0]), float(self.config.machine_limits_mm[1])
                bx0 = max(0.0, min(bx0, mx_lim))
                bx1 = max(bx0, min(bx1, mx_lim))
                by0 = max(0.0, min(by0, my_lim))
                by1 = max(by0, min(by1, my_lim))
            clamped_contours: List[np.ndarray] = []
            for c in valid_contours:
                cc = c.copy()
                cc[:, 0] = np.clip(cc[:, 0], bx0, bx1)
                cc[:, 1] = np.clip(cc[:, 1], by0, by1)
                clamped_contours.append(cc)
            valid_contours = clamped_contours

        gcode: List[str] = [
            "; --- PROGRAMA G-CODE VECTORIAL 2D (XY) DE PASADA UNICA ---",
            f"; Herramienta: {self.config.tool_name} (Diametro: {self.config.tool_diameter_mm:.1f} mm)",
            f"; Total trazos: {len(valid_contours)} | Pasadas: 1 | Velocidad Husillo Segura: S{pwm_seguro} | Avance: F{self.config.feedrate:.0f} mm/min",
            "G21 ; Unidades en milimetros",
            "G90 ; Modo de coordenadas absolutas",
            "M05 ; Husillo apagado por seguridad",
        ]

        total_cut_distance = 0.0
        total_rapid_distance = 0.0
        last_x = ox
        last_y = oy
        min_x, max_x = float("inf"), float("-inf")
        min_y, max_y = float("inf"), float("-inf")

        # Exactamente 1 sola pasada (sin bucles de múltiples pasadas ni profundidades Z)
        for c_idx, contour in enumerate(valid_contours):
            if c_idx > 0 and self.config.pause_between_paths:
                gcode.append(";PAUSE_TOOL_LIFT")

            x0, y0 = float(contour[0, 0]), float(contour[0, 1])
            min_x, max_x = min(min_x, x0), max(max_x, x0)
            min_y, max_y = min(min_y, y0), max(max_y, y0)

            total_rapid_distance += np.hypot(x0 - last_x, y0 - last_y)
            gcode.append(f"G00 X{x0:.2f} Y{y0:.2f}")
            gcode.append(f"M03 S{pwm_seguro}")
            gcode.append(f"G04 P{self.config.spin_up_dwell:.1f}")

            prev_x, prev_y = x0, y0
            for pt in contour[1:]:
                px, py = float(pt[0]), float(pt[1])
                dist = float(np.hypot(px - prev_x, py - prev_y))
                if dist < 0.15:
                    continue
                min_x, max_x = min(min_x, px), max(max_x, px)
                min_y, max_y = min(min_y, py), max(max_y, py)
                total_cut_distance += dist
                gcode.append(f"G01 X{px:.2f} Y{py:.2f} F{self.config.feedrate:.0f}")
                prev_x, prev_y = px, py

            gcode.append("M05")
            last_x, last_y = prev_x, prev_y

        span_w = (max_x - min_x) if valid_contours else 0.0
        span_h = (max_y - min_y) if valid_contours else 0.0

        gcode.append("M05 ; Husillo apagado al finalizar")
        gcode.append(
            f"; RESUMEN: Trazos={len(valid_contours)} | Pasadas=1 | Tamano={span_w:.2f}x{span_h:.2f} mm | Margen config={self.config.safety_margin_mm:.2f} mm"
        )

        t_cut = (total_cut_distance / (self.config.feedrate / 60.0)) if self.config.feedrate > 0 else 0
        t_rapid = (total_rapid_distance / (self.config.rapid_feedrate / 60.0)) if self.config.rapid_feedrate > 0 else 0
        dwell_total = len(valid_contours) * float(self.config.spin_up_dwell)
        return gcode, t_cut + t_rapid + dwell_total


def parse_gcode_trajectories(gcode_lines: List[str]) -> Tuple[Tuple[np.ndarray, np.ndarray], Tuple[np.ndarray, np.ndarray]]:
    """Extrae trayectorias 2D (G00 rápidos vs G01 cortes) para el plano cartesiano."""
    re_x = re.compile(r'[xX]([-+]?[0-9]*\.?[0-9]+)')
    re_y = re.compile(r'[yY]([-+]?[0-9]*\.?[0-9]+)')

    rapid_x: List[float] = []
    rapid_y: List[float] = []
    cut_x: List[float] = []
    cut_y: List[float] = []

    curr_x, curr_y = 0.0, 0.0
    for raw in gcode_lines:
        cmd = raw.split(";")[0].strip().upper()
        if not cmd:
            continue
        tokens = cmd.replace(",", " ").split()
        first = tokens[0] if tokens else ""
        if first not in ("G0", "G00", "G1", "G01"):
            continue

        mx = re_x.search(cmd)
        my = re_y.search(cmd)
        nx = float(mx.group(1)) if mx else curr_x
        ny = float(my.group(1)) if my else curr_y

        if first in ("G0", "G00"):
            rapid_x.extend([curr_x, nx, np.nan])
            rapid_y.extend([curr_y, ny, np.nan])
        else:
            cut_x.extend([curr_x, nx, np.nan])
            cut_y.extend([curr_y, ny, np.nan])

        curr_x, curr_y = nx, ny

    return (
        (np.array(rapid_x, dtype=np.float32), np.array(rapid_y, dtype=np.float32)),
        (np.array(cut_x, dtype=np.float32), np.array(cut_y, dtype=np.float32))
    )


def validate_gcode_within_limits(
    gcode_lines: List[str],
    x_max_mm: float,
    y_max_mm: float,
    tol: float = 1e-3
) -> Tuple[bool, List[str]]:
    """
    Valida que todas las coordenadas X/Y de un programa G-Code permanezcan dentro
    del área operacional segura [0, x_max_mm] × [0, y_max_mm].
    """
    re_x = re.compile(r'[xX]([-+]?[0-9]*\.?[0-9]+)')
    re_y = re.compile(r'[yY]([-+]?[0-9]*\.?[0-9]+)')

    relative_mode = False
    curr_x, curr_y = 0.0, 0.0
    violations: List[str] = []

    for line_no, raw in enumerate(gcode_lines, 1):
        cmd = raw.split(";")[0].strip().upper()
        if not cmd:
            continue
        if cmd == "G91" or cmd.startswith("G91 "):
            relative_mode = True
            continue
        if cmd == "G90" or cmd.startswith("G90 "):
            relative_mode = False
            continue

        tokens = cmd.replace(",", " ").split()
        first = tokens[0] if tokens else ""
        if first not in ("G0", "G00", "G1", "G01"):
            continue

        mx = re_x.search(cmd)
        my = re_y.search(cmd)

        if mx:
            val = float(mx.group(1))
            curr_x = (curr_x + val) if relative_mode else val
            if curr_x < -tol or curr_x > x_max_mm + tol:
                violations.append(
                    f"Línea {line_no}: Eje X ({curr_x:.2f} mm) fuera del límite seguro [0.00, {x_max_mm:.2f} mm]"
                )
        if my:
            val = float(my.group(1))
            curr_y = (curr_y + val) if relative_mode else val
            if curr_y < -tol or curr_y > y_max_mm + tol:
                violations.append(
                    f"Línea {line_no}: Eje Y ({curr_y:.2f} mm) fuera del límite seguro [0.00, {y_max_mm:.2f} mm]"
                )

    return (len(violations) == 0), violations
