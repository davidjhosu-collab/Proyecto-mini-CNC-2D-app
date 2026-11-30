"""
Módulo de Visión por Computador (OpenCV) de Trazo Único y Auto-Escalado Seguro 2D para Fresadora CNC.
Diseñado para grabado 2D puro (X/Y + Husillo L298N, 1 sola pasada sin Eje Z):
1. Carga de imágenes compatible con rutas Unicode/tildes/espacios en Windows (np.fromfile + cv2.imdecode).
2. Detección automática de polaridad figura/fondo muestreando esquinas (fondo -> 0 negro, figura -> 255 blanco)
   con umbralización binaria limpia (Otsu o manual) + cierre morfológico leve (MORPH_CLOSE), evitando el doble
   trazo de cv2.Canny.
3. Dos modos limpios de extracción de una sola línea:
   - "contour" (Contorno Único / Figuras y Logos): cv2.RETR_EXTERNAL (o RETR_TREE si se incluyen huecos internos)
     con descarte automático de contornos interiores concéntricos duplicados en dibujos de trazo fino.
   - "centerline" (Línea Central / Dibujos de contorno fino): esqueletización Zhang-Suen a 1 píxel con poda de
     espolones y trazado de grafo visitando cada segmento una única vez.
4. Auto-escalado estricto preservando relación de aspecto dentro de [safety_margin_mm, max_mm - safety_margin_mm],
   inversión vertical del eje Y y simplificación geométrica fiel (approxPolyDP + limpieza de micro-chaflanes y
   vértices colineales para obtener rectas exactas y curvas suaves).
"""

from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Set, Tuple
import cv2
import numpy as np
from PIL import Image


@dataclass
class EdgeDetectionParams:
    mode: str = "contour"               # "contour" (Contorno Único / Logos) o "centerline" (Línea Central)
    threshold_val: int = 128            # Umbral manual / sensibilidad (0-255)
    use_otsu: bool = True               # Umbralización automática Otsu por defecto
    invert: bool = False                # Invertir manualmente polaridad figura/fondo
    include_holes: bool = False         # Incluir huecos internos reales (ej. centro de letra O gruesa)
    min_contour_length_px: float = 12.0
    min_contour_area_px: float = 6.0
    approx_tol_mm: float = 0.25         # Simplificación approxPolyDP en mm (0.10 a 2.00 mm)
    concentric_min_gap_mm: float = 1.8  # Descartar hueco interior concéntrico si el grosor de pared es menor

    # Campos opcionales de compatibilidad hacia atrás
    canny_low: int = 50
    canny_high: int = 150
    binary_thresh: int = 128
    extraction_mode: str = "single"     # "single", "outer" (solo 1 silueta mayor), "holes" / "all"


@dataclass
class SafeScalingResult:
    contours_mm: List[np.ndarray]
    preview_rgb: np.ndarray
    effective_margin_mm: float
    safe_bounds_mm: Tuple[float, float, float, float]   # (safe_x_min, safe_x_max, safe_y_min, safe_y_max)
    design_width_mm: float
    design_height_mm: float
    real_min_margin_mm: float
    origin_was_clamped: bool
    rotation_deg: float = 0.0
    scale_factor: float = 1.0


def load_image_unicode(path: str) -> Image.Image:
    """
    Carga una imagen desde cualquier ruta en Windows (incluyendo tildes, eñes y espacios)
    usando np.fromfile + cv2.imdecode y componiendo transparencia sobre fondo blanco.
    """
    raw_bytes = np.fromfile(path, dtype=np.uint8)
    if raw_bytes.size == 0:
        raise ValueError(f"El archivo de imagen está vacío o no se pudo leer: {path}")

    decoded = cv2.imdecode(raw_bytes, cv2.IMREAD_UNCHANGED)
    if decoded is None:
        raise ValueError(f"Formato de imagen no soportado o archivo corrupto: {path}")

    if decoded.ndim == 2:
        rgb = cv2.cvtColor(decoded, cv2.COLOR_GRAY2RGB)
    elif decoded.shape[2] == 4:
        b, g, r, a = cv2.split(decoded)
        alpha = a.astype(np.float32) / 255.0
        white = np.full_like(b, 255, dtype=np.float32)
        r_out = (r.astype(np.float32) * alpha + white * (1.0 - alpha)).astype(np.uint8)
        g_out = (g.astype(np.float32) * alpha + white * (1.0 - alpha)).astype(np.uint8)
        b_out = (b.astype(np.float32) * alpha + white * (1.0 - alpha)).astype(np.uint8)
        rgb = cv2.merge([r_out, g_out, b_out])
    else:
        rgb = cv2.cvtColor(decoded[:, :, :3], cv2.COLOR_BGR2RGB)

    return Image.fromarray(rgb)


def compute_safe_zone(
    x_max_mm: float,
    y_max_mm: float,
    safety_margin_mm: float,
    zone_width_mm: Optional[float] = None,
    zone_height_mm: Optional[float] = None
) -> Tuple[float, float, float, float, float, float, float]:
    """
    Calcula el rectángulo interior seguro (Zona Naranja) estrictamente dentro de [0, x_max_mm] × [0, y_max_mm]:
    - Si se pasan zone_width_mm / zone_height_mm, centra la zona naranja respetando el candado absoluto
      5.0 <= zone_w <= x_max_mm y 5.0 <= zone_h <= y_max_mm.
    - En caso contrario, usa safety_margin_mm (>= 0.0 mm) garantizando área útil >= 5.0 × 5.0 mm.
    Retorna: (effective_margin, safe_x_min, safe_x_max, safe_y_min, safe_y_max, safe_w, safe_h)
    """
    x_max = max(5.0, float(x_max_mm))
    y_max = max(5.0, float(y_max_mm))
    max_allowed_margin = max(0.0, min((x_max - 5.0) / 2.0, (y_max - 5.0) / 2.0))
    eff_margin = max(0.0, min(float(safety_margin_mm), max_allowed_margin))

    if zone_width_mm is not None or zone_height_mm is not None:
        min_w = min(5.0, x_max)
        min_h = min(5.0, y_max)
        safe_w = max(min_w, min(x_max, float(zone_width_mm))) if zone_width_mm is not None else max(min_w, x_max - 2.0 * eff_margin)
        safe_h = max(min_h, min(y_max, float(zone_height_mm))) if zone_height_mm is not None else max(min_h, y_max - 2.0 * eff_margin)
        safe_x_min = max(0.0, (x_max - safe_w) / 2.0)
        safe_x_max = min(x_max, safe_x_min + safe_w)
        safe_y_min = max(0.0, (y_max - safe_h) / 2.0)
        safe_y_max = min(y_max, safe_y_min + safe_h)
        real_margin = min(safe_x_min, x_max - safe_x_max, safe_y_min, y_max - safe_y_max)
        return max(0.0, real_margin), safe_x_min, safe_x_max, safe_y_min, safe_y_max, (safe_x_max - safe_x_min), (safe_y_max - safe_y_min)

    safe_x_min = eff_margin
    safe_x_max = x_max - eff_margin
    safe_y_min = eff_margin
    safe_y_max = y_max - eff_margin
    safe_w = safe_x_max - safe_x_min
    safe_h = safe_y_max - safe_y_min
    return eff_margin, safe_x_min, safe_x_max, safe_y_min, safe_y_max, safe_w, safe_h


def binarize_foreground_mask(
    gray: np.ndarray,
    use_otsu: bool = True,
    threshold_val: int = 128,
    invert: bool = False
) -> np.ndarray:
    """
    Convierte una imagen en escala de grises en una máscara binaria limpia donde:
    - Fondo = 0 (negro)
    - Figura / Logo = 255 (blanco)
    Detecta automáticamente el color de fondo muestreando las 4 esquinas y el perímetro,
    aplica umbralización binaria y un cierre morfológico leve (MORPH_CLOSE 3x3).
    """
    blurred = cv2.GaussianBlur(gray, (3, 3), 0)
    h, w = blurred.shape[:2]
    patch_h = max(2, min(12, h // 12))
    patch_w = max(2, min(12, w // 12))

    corners = np.concatenate([
        blurred[:patch_h, :patch_w].ravel(),
        blurred[:patch_h, w - patch_w:].ravel(),
        blurred[h - patch_h:, :patch_w].ravel(),
        blurred[h - patch_h:, w - patch_w:].ravel(),
    ])
    bg_level = float(np.median(corners))
    dark_background = bg_level < 127.0

    if dark_background:
        thresh_type = cv2.THRESH_BINARY_INV if invert else cv2.THRESH_BINARY
    else:
        thresh_type = cv2.THRESH_BINARY if invert else cv2.THRESH_BINARY_INV

    if use_otsu:
        _, mask = cv2.threshold(blurred, 0, 255, thresh_type + cv2.THRESH_OTSU)
    else:
        t_val = max(1, min(254, int(threshold_val)))
        _, mask = cv2.threshold(blurred, t_val, 255, thresh_type)

    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask


# =============================================================================
# ESQUELETIZACIÓN ZHANG-SUEN Y TRAZADO DE LÍNEA CENTRAL (1 SOLA VISITA)
# =============================================================================
def _zhang_suen_thinning(mask_uint8: np.ndarray, max_iters: int = 80) -> np.ndarray:
    """Adelgaza una máscara binaria (0/255) a trazos de 1 píxel de grosor usando Zhang-Suen vectorizado."""
    img = (mask_uint8 > 0).astype(np.uint8)
    padded = np.pad(img, 1, mode="constant", constant_values=0)

    for _ in range(max_iters):
        changed = False
        for step in (1, 2):
            P1 = padded[1:-1, 1:-1]
            P2 = padded[:-2, 1:-1]
            P3 = padded[:-2, 2:]
            P4 = padded[1:-1, 2:]
            P5 = padded[2:, 2:]
            P6 = padded[2:, 1:-1]
            P7 = padded[2:, :-2]
            P8 = padded[1:-1, :-2]
            P9 = padded[:-2, :-2]

            B = P2 + P3 + P4 + P5 + P6 + P7 + P8 + P9
            A = (
                ((P2 == 0) & (P3 == 1)).astype(np.uint8)
                + ((P3 == 0) & (P4 == 1)).astype(np.uint8)
                + ((P4 == 0) & (P5 == 1)).astype(np.uint8)
                + ((P5 == 0) & (P6 == 1)).astype(np.uint8)
                + ((P6 == 0) & (P7 == 1)).astype(np.uint8)
                + ((P7 == 0) & (P8 == 1)).astype(np.uint8)
                + ((P8 == 0) & (P9 == 1)).astype(np.uint8)
                + ((P9 == 0) & (P2 == 1)).astype(np.uint8)
            )

            cond = (P1 == 1) & (B >= 2) & (B <= 6) & (A == 1)
            if step == 1:
                cond &= ((P2 * P4 * P6) == 0) & ((P4 * P6 * P8) == 0)
            else:
                cond &= ((P2 * P4 * P8) == 0) & ((P2 * P6 * P8) == 0)

            if np.any(cond):
                P1[cond] = 0
                changed = True

        if not changed:
            break

    return (padded[1:-1, 1:-1] * 255).astype(np.uint8)


def _build_skeleton_adjacency(skel: np.ndarray) -> Dict[Tuple[int, int], List[Tuple[int, int]]]:
    """Construye grafo de píxeles 8-conectado suprimiendo diagonales redundantes en esquinas en L."""
    ys, xs = np.where(skel > 0)
    pts_set: Set[Tuple[int, int]] = {(int(x), int(y)) for x, y in zip(xs, ys)}
    adj: Dict[Tuple[int, int], List[Tuple[int, int]]] = {}

    ortho_dirs = [(1, 0), (-1, 0), (0, 1), (0, -1)]
    diag_dirs = [(1, 1), (1, -1), (-1, 1), (-1, -1)]

    for x, y in pts_set:
        nbrs: List[Tuple[int, int]] = []
        for dx, dy in ortho_dirs:
            nb = (x + dx, y + dy)
            if nb in pts_set:
                nbrs.append(nb)
        for dx, dy in diag_dirs:
            nb = (x + dx, y + dy)
            if nb in pts_set:
                # Evitar micro-triángulos si existe conexión ortogonal intermedia
                if (x + dx, y) in pts_set or (x, y + dy) in pts_set:
                    continue
                nbrs.append(nb)
        adj[(x, y)] = nbrs
    return adj


def _prune_skeleton_spurs(skel: np.ndarray, spur_len_px: int = 8) -> np.ndarray:
    """Elimina espolones cortos (ramas parásitas en esquinas de trazos gruesos) que nacen en cruces."""
    cleaned = skel.copy()
    for _ in range(2):
        adj = _build_skeleton_adjacency(cleaned)
        endpoints = [p for p, nbs in adj.items() if len(nbs) == 1]
        removed_any = False
        for ep in endpoints:
            path = [ep]
            curr = ep
            prev = None
            hit_junction = False
            while len(path) <= spur_len_px:
                nbs = [n for n in adj.get(curr, []) if n != prev]
                if not nbs:
                    break
                nxt = nbs[0]
                deg_nxt = len(adj.get(nxt, []))
                if deg_nxt >= 3:
                    hit_junction = True
                    break
                path.append(nxt)
                prev, curr = curr, nxt
                if deg_nxt == 1:
                    break
            if hit_junction and len(path) <= spur_len_px:
                for px, py in path:
                    cleaned[py, px] = 0
                removed_any = True
        if not removed_any:
            break
    return cleaned


def _extract_centerline_polylines(mask: np.ndarray, min_len_px: float) -> Tuple[List[np.ndarray], np.ndarray]:
    """
    Esqueletiza la máscara a 1 píxel y extrae polilíneas simples recorriendo cada arista
    como máximo una sola vez (cero segmentos repetidos o de ida y vuelta).
    """
    h, w = mask.shape[:2]
    max_dim = max(h, w)
    down_scale = 1.0
    work_mask = mask
    if max_dim > 520:
        down_scale = 520.0 / float(max_dim)
        nw = max(16, int(round(w * down_scale)))
        nh = max(16, int(round(h * down_scale)))
        work_mask = cv2.resize(mask, (nw, nh), interpolation=cv2.INTER_NEAREST)

    skel = _zhang_suen_thinning(work_mask)
    spur_px = max(4, int(round(6.0 * down_scale)))
    skel = _prune_skeleton_spurs(skel, spur_len_px=spur_px)
    adj = _build_skeleton_adjacency(skel)

    visited_edges: Set[Tuple[Tuple[int, int], Tuple[int, int]]] = set()

    def edge_key(a: Tuple[int, int], b: Tuple[int, int]):
        return (a, b) if a <= b else (b, a)

    polylines_px: List[np.ndarray] = []

    # 1. Trazar caminos abiertos desde extremos (grado 1) y cruces (grado != 2)
    starts = [p for p, nbs in adj.items() if len(nbs) != 2]
    starts.sort(key=lambda p: len(adj[p]))  # Priorizar extremos grado 1

    for st in starts:
        for nb in adj[st]:
            ek = edge_key(st, nb)
            if ek in visited_edges:
                continue
            visited_edges.add(ek)
            chain = [st, nb]
            prev, curr = st, nb
            while len(adj.get(curr, [])) == 2:
                nbs = adj[curr]
                nxt = nbs[0] if nbs[1] == prev else nbs[1]
                ek2 = edge_key(curr, nxt)
                if ek2 in visited_edges:
                    break
                visited_edges.add(ek2)
                chain.append(nxt)
                prev, curr = curr, nxt
                if curr == st:
                    break
            pts = np.array(chain, dtype=np.float64) / down_scale
            polylines_px.append(pts)

    # 2. Trazar bucles cerrados puros (todos los píxeles restantes de grado 2)
    remaining_nodes = [p for p, nbs in adj.items() if any(edge_key(p, n) not in visited_edges for n in nbs)]
    remaining_set = set(remaining_nodes)
    while remaining_set:
        seed = next(iter(remaining_set))
        # Recolectar componente conexa del bucle para iniciar desde su esquina más alejada del centroide
        comp = [seed]
        q = [seed]
        seen_c = {seed}
        while q:
            u = q.pop()
            for v in adj.get(u, []):
                if v not in seen_c and edge_key(u, v) not in visited_edges:
                    seen_c.add(v)
                    comp.append(v)
                    q.append(v)
        comp_arr = np.array(comp, dtype=np.float64)
        centroid = np.mean(comp_arr, axis=0)
        far_idx = int(np.argmax(np.hypot(comp_arr[:, 0] - centroid[0], comp_arr[:, 1] - centroid[1])))
        st = comp[far_idx]

        unvis_nbs = [n for n in adj[st] if edge_key(st, n) not in visited_edges]
        if not unvis_nbs:
            remaining_set -= seen_c
            continue

        nb = unvis_nbs[0]
        visited_edges.add(edge_key(st, nb))
        chain = [st, nb]
        prev, curr = st, nb
        while True:
            cands = [n for n in adj.get(curr, []) if n != prev and edge_key(curr, n) not in visited_edges]
            if not cands:
                # Cerrar bucle si st es vecino directo de curr
                if st in adj.get(curr, []) and len(chain) >= 3:
                    ek_close = edge_key(curr, st)
                    if ek_close not in visited_edges:
                        visited_edges.add(ek_close)
                        chain.append(st)
                break
            nxt = cands[0]
            visited_edges.add(edge_key(curr, nxt))
            chain.append(nxt)
            prev, curr = curr, nxt
            if curr == st:
                break

        for node in seen_c:
            if all(edge_key(node, n) in visited_edges for n in adj.get(node, [])):
                remaining_set.discard(node)
        remaining_set.discard(st)

        pts = np.array(chain, dtype=np.float64) / down_scale
        polylines_px.append(pts)

    # Filtrar ruido por longitud de polilínea
    filtered: List[np.ndarray] = []
    for pts in polylines_px:
        if len(pts) < 2:
            continue
        seg_lens = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
        if float(np.sum(seg_lens)) >= max(2.0, min_len_px):
            filtered.append(pts)

    if down_scale != 1.0:
        skel_vis = cv2.resize(skel, (w, h), interpolation=cv2.INTER_NEAREST)
    else:
        skel_vis = skel

    return filtered, skel_vis


# =============================================================================
# PODA DE CONTORNOS CONCÉNTRICOS DUPLICADOS Y SIMPLIFICACIÓN FIEL
# =============================================================================
def _filter_concentric_thin_duplicates(
    contours: List[np.ndarray],
    hierarchy: np.ndarray,
    mask: np.ndarray,
    est_scale_mm_per_px: float,
    min_gap_mm: float
) -> List[np.ndarray]:
    """
    En jerarquía RETR_TREE:
    - Profundidad par (0, 2, 4...): contornos exteriores de componentes/islas -> SIEMPRE candidatos válidos.
    - Profundidad impar (1, 3...): huecos interiores. Si el hueco está separado de su contorno padre
      por un trazo fino (ej. cuadrado dibujado con línea de 6 px -> grosor < min_gap_mm o área muy similar),
      se descarta automáticamente para no grabar dos veces la misma figura.
    """
    if hierarchy is None or len(contours) == 0:
        return list(contours)

    hier = hierarchy[0]
    n = len(contours)
    depths = [0] * n
    for i in range(n):
        d = 0
        p = int(hier[i][3])
        while p >= 0:
            d += 1
            p = int(hier[p][3])
        depths[i] = d

    dist_map = cv2.distanceTransform(mask, cv2.DIST_L2, 3)

    kept: List[np.ndarray] = []
    for i, c in enumerate(contours):
        if depths[i] % 2 == 0:
            kept.append(c)
            continue

        # Es un hueco interno (profundidad impar): evaluar grosor de pared respecto a su padre
        parent_idx = int(hier[i][3])
        parent_c = contours[parent_idx]
        area_parent = max(1.0, float(cv2.contourArea(parent_c)))
        area_child = float(cv2.contourArea(c))
        area_ratio = area_child / area_parent

        rx_p, ry_p, rw_p, rh_p = cv2.boundingRect(parent_c)
        rx_c, ry_c, rw_c, rh_c = cv2.boundingRect(c)
        gap_px = 0.25 * float((rx_c - rx_p) + ((rx_p + rw_p) - (rx_c + rw_c)) + (ry_c - ry_p) + ((ry_p + rh_p) - (ry_c + rh_c)))
        gap_mm = gap_px * est_scale_mm_per_px

        # Muestrear el mapa de distancia en la corona entre padre e hijo
        roi_d = dist_map[ry_p:ry_p + rh_p, rx_p:rx_p + rw_p]
        local_stroke_mm = float(np.percentile(roi_d[roi_d > 0], 90) * 2.0 * est_scale_mm_per_px) if np.any(roi_d > 0) else gap_mm

        is_thin_duplicate = (
            gap_mm < max(1.2, min_gap_mm)
            or local_stroke_mm < max(1.2, min_gap_mm)
            or (area_ratio > 0.68 and gap_mm < 3.2)
        )
        if not is_thin_duplicate:
            kept.append(c)

    return kept


def _point_to_segment_dist(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    ab = b - a
    len_sq = float(ab[0] * ab[0] + ab[1] * ab[1])
    if len_sq < 1e-12:
        return float(np.hypot(p[0] - a[0], p[1] - a[1]))
    t = max(0.0, min(1.0, float(((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1]) / len_sq)))
    proj = a + t * ab
    return float(np.hypot(p[0] - proj[0], p[1] - proj[1]))


def _simplify_and_clean_contour_mm(
    pts_mm: np.ndarray,
    tol_mm: float,
    is_closed: bool,
    min_pt_dist_mm: float = 0.15
) -> np.ndarray:
    """
    Simplifica un contorno o polilínea ya en milímetros:
    1. Si es cerrado, rota el inicio a la esquina más lejana del centroide para evitar vértices fantasma a mitad de recta.
    2. Ejecuta cv2.approxPolyDP con epsilon = tol_mm.
    3. Colapsa micro-chaflanes de esquina producidos por desenfoque Gaussiano entre lados rectos largos.
    4. Elimina vértices colineales (incluyendo la costura de cierre) y puntos consecutivos a < 0.15 mm.
    5. Devuelve polígono cerrado [V0, V1, ..., Vk, V0] (ej. 5 puntos = 4 segmentos rectos G01 para un cuadrado)
       o polilínea abierta limpia.
    """
    if len(pts_mm) < 2:
        return pts_mm

    work = pts_mm.copy()
    if is_closed and len(work) >= 3:
        if np.hypot(work[0, 0] - work[-1, 0], work[0, 1] - work[-1, 1]) < 1e-3:
            work = work[:-1]
        if len(work) >= 3:
            centroid = np.mean(work, axis=0)
            corner_idx = int(np.argmax(np.hypot(work[:, 0] - centroid[0], work[:, 1] - centroid[1])))
            if corner_idx > 0:
                work = np.roll(work, -corner_idx, axis=0)

    poly = cv2.approxPolyDP(
        work.astype(np.float32).reshape(-1, 1, 2),
        epsilon=float(tol_mm),
        closed=is_closed
    ).reshape(-1, 2).astype(np.float64)

    if is_closed:
        if len(poly) >= 2 and np.hypot(poly[0, 0] - poly[-1, 0], poly[0, 1] - poly[-1, 1]) < 1e-3:
            poly = poly[:-1]

        chamfer_max = max(2.8, tol_mm * 10.0)
        outer_changed = True
        while outer_changed and len(poly) > 3:
            outer_changed = False

            # A) Filtrar puntos consecutivos muy cercanos (< min_pt_dist_mm)
            dedup = [poly[0]]
            for pt in poly[1:]:
                if float(np.hypot(pt[0] - dedup[-1][0], pt[1] - dedup[-1][1])) >= min_pt_dist_mm:
                    dedup.append(pt)
            if len(dedup) >= 3 and float(np.hypot(dedup[0][0] - dedup[-1][0], dedup[0][1] - dedup[-1][1])) < min_pt_dist_mm:
                dedup.pop()
            if len(dedup) != len(poly):
                poly = np.array(dedup, dtype=np.float64)
                outer_changed = True
                if len(poly) <= 3:
                    break

            # B) Eliminar vértices colineales cíclicos (incluyendo costura inicio/fin)
            col_changed = True
            while col_changed and len(poly) > 3:
                col_changed = False
                m = len(poly)
                for i in range(m):
                    a = poly[(i - 1) % m]
                    b = poly[i]
                    c = poly[(i + 1) % m]
                    if _point_to_segment_dist(b, a, c) <= tol_mm * 1.1:
                        poly = np.delete(poly, i, axis=0)
                        col_changed = True
                        outer_changed = True
                        break

            if len(poly) <= 3:
                break

            # C) Colapsar cadenas cortas de 1 a 3 micro-segmentos en esquinas redondeadas
            # cuando están flanqueadas por dos rectas >= 4.0 veces más largas (preserva círculos intactos).
            m = len(poly)
            bevel_collapsed = False
            for k_segs in (1, 2, 3):
                if m - k_segs < 3:
                    continue
                for i in range(m):
                    p_prev = poly[(i - 1) % m]
                    b_start = poly[i]
                    b_end = poly[(i + k_segs) % m]
                    p_after = poly[(i + k_segs + 1) % m]

                    chain_len = 0.0
                    for s in range(k_segs):
                        u = poly[(i + s) % m]
                        v = poly[(i + s + 1) % m]
                        chain_len += float(np.hypot(v[0] - u[0], v[1] - u[1]))

                    len_before = float(np.hypot(b_start[0] - p_prev[0], b_start[1] - p_prev[1]))
                    len_after = float(np.hypot(p_after[0] - b_end[0], p_after[1] - b_end[1]))

                    if (
                        chain_len <= chamfer_max
                        and len_before >= 4.0 * max(0.08, chain_len)
                        and len_after >= 4.0 * max(0.08, chain_len)
                    ):
                        d1 = b_start - p_prev
                        d2 = b_end - p_after
                        cross = float(d1[0] * d2[1] - d1[1] * d2[0])
                        if abs(cross) > 1e-6:
                            t = float(((p_after[0] - p_prev[0]) * d2[1] - (p_after[1] - p_prev[1]) * d2[0]) / cross)
                            corner = p_prev + t * d1
                            if float(np.hypot(corner[0] - b_start[0], corner[1] - b_start[1])) > chamfer_max * 2.2:
                                corner = 0.5 * (b_start + b_end)
                        else:
                            corner = 0.5 * (b_start + b_end)

                        removed_indices = {(i + s) % m for s in range(1, k_segs + 1)}
                        new_pts = []
                        for idx in range(m):
                            if idx == i:
                                new_pts.append(corner)
                            elif idx in removed_indices:
                                continue
                            else:
                                new_pts.append(poly[idx])
                        poly = np.array(new_pts, dtype=np.float64)
                        outer_changed = True
                        bevel_collapsed = True
                        break
                if bevel_collapsed:
                    break

        if len(poly) >= 3:
            cleaned = list(poly)
            cleaned.append(cleaned[0].copy())
            return np.array(cleaned, dtype=np.float64)
        return np.empty((0, 2), dtype=np.float64)

    # Polilínea abierta
    cleaned_open = [poly[0]]
    for pt in poly[1:]:
        if float(np.hypot(pt[0] - cleaned_open[-1][0], pt[1] - cleaned_open[-1][1])) >= min_pt_dist_mm:
            cleaned_open.append(pt)

    changed = True
    while changed and len(cleaned_open) > 2:
        changed = False
        for i in range(1, len(cleaned_open) - 1):
            if _point_to_segment_dist(cleaned_open[i], cleaned_open[i - 1], cleaned_open[i + 1]) <= tol_mm:
                cleaned_open.pop(i)
                changed = True
                break

    if len(cleaned_open) < 2:
        return np.empty((0, 2), dtype=np.float64)
    return np.array(cleaned_open, dtype=np.float64)


def _order_contours_nearest_neighbor(
    contours_mm: List[np.ndarray],
    start_pos: Tuple[float, float] = (0.0, 0.0)
) -> List[np.ndarray]:
    if not contours_mm:
        return []
    remaining = list(contours_mm)
    ordered: List[np.ndarray] = []
    curr = np.array(start_pos, dtype=np.float64)

    while remaining:
        best_idx = 0
        best_dist = float("inf")
        best_rot = 0
        best_rev = False

        for i, poly in enumerate(remaining):
            is_closed = len(poly) >= 4 and float(np.hypot(poly[0, 0] - poly[-1, 0], poly[0, 1] - poly[-1, 1])) < 1e-3
            if is_closed:
                verts = poly[:-1]
                dists = np.hypot(verts[:, 0] - curr[0], verts[:, 1] - curr[1])
                min_v_idx = int(np.argmin(dists))
                d = float(dists[min_v_idx])
                if d < best_dist:
                    best_dist = d
                    best_idx = i
                    best_rot = min_v_idx
                    best_rev = False
            else:
                d_start = float(np.hypot(poly[0, 0] - curr[0], poly[0, 1] - curr[1]))
                d_end = float(np.hypot(poly[-1, 0] - curr[0], poly[-1, 1] - curr[1]))
                if d_start <= d_end and d_start < best_dist:
                    best_dist = d_start
                    best_idx = i
                    best_rot = 0
                    best_rev = False
                elif d_end < d_start and d_end < best_dist:
                    best_dist = d_end
                    best_idx = i
                    best_rot = 0
                    best_rev = True

        chosen = remaining.pop(best_idx)
        is_closed = len(chosen) >= 4 and float(np.hypot(chosen[0, 0] - chosen[-1, 0], chosen[0, 1] - chosen[-1, 1])) < 1e-3
        if is_closed and best_rot > 0:
            verts = np.roll(chosen[:-1], -best_rot, axis=0)
            chosen = np.vstack([verts, verts[0:1]])
        elif not is_closed and best_rev:
            chosen = chosen[::-1].copy()

        ordered.append(chosen)
        curr = chosen[-1]

    return ordered


# =============================================================================
# PIPELINE PRINCIPAL: IMAGEN -> CONTORNO ÚNICO / LÍNEA CENTRAL -> ESCALA SEGURA
# =============================================================================
def rotate_contours_2d(
    contours_xy: List[np.ndarray],
    rotation_deg: float
) -> List[np.ndarray]:
    """
    Aplica rotación vectorial 2D antihoraria alrededor del centroide global de los contornos
    ANTES de calcular el bounding box y escalar (sin efecto escalera por rotación de píxeles).
    """
    if not contours_xy:
        return []
    angle = float(rotation_deg) % 360.0
    if abs(angle) < 1e-6:
        return [pts.copy() for pts in contours_xy]

    all_pts = np.vstack(contours_xy)
    cx = float(np.mean(all_pts[:, 0]))
    cy = float(np.mean(all_pts[:, 1]))
    rad = math.radians(angle)
    cos_a = math.cos(rad)
    sin_a = math.sin(rad)

    rotated: List[np.ndarray] = []
    for pts in contours_xy:
        dx = pts[:, 0] - cx
        dy = pts[:, 1] - cy
        out = np.empty_like(pts, dtype=np.float64)
        out[:, 0] = dx * cos_a - dy * sin_a
        out[:, 1] = dx * sin_a + dy * cos_a
        rotated.append(out)
    return rotated


def find_best_rotation_angle(
    contours_xy: List[np.ndarray],
    zone_w_mm: float,
    zone_h_mm: float
) -> Tuple[float, float]:
    """
    Evalúa ángulos de 0° a 175° (paso 5°) con refinamiento a 1° alrededor del ganador
    para encontrar el ángulo que maximiza el factor de escala dentro de (zone_w_mm, zone_h_mm).
    Retorna: (best_angle_deg, best_scale_factor).
    """
    if not contours_xy or zone_w_mm <= 0.0 or zone_h_mm <= 0.0:
        return 0.0, 0.0

    all_pts = np.vstack(contours_xy)
    cx = float(np.mean(all_pts[:, 0]))
    cy = float(np.mean(all_pts[:, 1]))
    dx = all_pts[:, 0] - cx
    dy = all_pts[:, 1] - cy

    def _scale_for_angle(deg: float) -> float:
        rad = math.radians(deg)
        ca, sa = math.cos(rad), math.sin(rad)
        rx = dx * ca - dy * sa
        ry = dx * sa + dy * ca
        bw = max(1e-6, float(np.max(rx) - np.min(rx)))
        bh = max(1e-6, float(np.max(ry) - np.min(ry)))
        return min(float(zone_w_mm) / bw, float(zone_h_mm) / bh)

    scale_zero = _scale_for_angle(0.0)
    best_coarse_deg = 0
    best_coarse_scale = scale_zero

    for deg in range(5, 180, 5):
        sc = _scale_for_angle(float(deg))
        if sc > best_coarse_scale + 1e-6:
            best_coarse_scale = sc
            best_coarse_deg = deg

    best_deg = float(best_coarse_deg)
    best_scale = best_coarse_scale
    for offset in range(-4, 5):
        cand = float((best_coarse_deg + offset) % 180)
        sc = _scale_for_angle(cand)
        if sc > best_scale + 1e-6:
            best_scale = sc
            best_deg = cand

    # Si 0° logra prácticamente el mismo tamaño (ej. círculo o cuadrado en zona cuadrada), conservar 0°
    if best_scale <= scale_zero * 1.002:
        return 0.0, scale_zero

    return best_deg, best_scale


def extract_and_autoscale_image(
    pil_image: Image.Image,
    params: EdgeDetectionParams,
    x_max_mm: float,
    y_max_mm: float,
    safety_margin_mm: float = 5.0,
    scale_pct: float = 100.0,
    anchor_mode: str = "center",        # "center" o "work_origin"
    work_origin: Tuple[float, float] = (0.0, 0.0),
    zone_width_mm: Optional[float] = None,
    zone_height_mm: Optional[float] = None,
    rotation_deg: float = 0.0
) -> SafeScalingResult:
    """
    Pipeline limpio de UNA sola línea y UNA sola pasada:
    1. Convierte a escala de grises + desenfoque suave GaussianBlur(3,3) + detección de fondo por esquinas
       (fondo negro=0, figura blanca=255) + cierre morfológico MORPH_CLOSE.
    2. Extrae contornos sin usar Canny:
       - "centerline": esqueletización 1 px y recorrido único de aristas.
       - "contour" (default): RETR_EXTERNAL (o RETR_TREE con descarte de contornos concéntricos finos).
    3. Escala el bounding box real dentro de [safety_margin_mm, max_mm - safety_margin_mm] preservando
       Aspect Ratio e invirtiendo el eje Y.
    4. Simplifica con approxPolyDP en mm produciendo rectas exactas (4 G01 en cuadrados) y curvas suaves.
    """
    if pil_image.mode in ("RGBA", "LA") or (pil_image.mode == "P" and "transparency" in pil_image.info):
        bg = Image.new("RGBA", pil_image.size, (255, 255, 255, 255))
        rgb_arr = np.array(Image.alpha_composite(bg, pil_image.convert("RGBA")).convert("RGB"))
    else:
        rgb_arr = np.array(pil_image.convert("RGB"))

    gray = cv2.cvtColor(rgb_arr, cv2.COLOR_RGB2GRAY)
    thresh_val = params.threshold_val if params.threshold_val != 128 else params.binary_thresh
    mask = binarize_foreground_mask(
        gray=gray,
        use_otsu=params.use_otsu,
        threshold_val=thresh_val,
        invert=params.invert
    )

    eff_margin, safe_x_min, safe_x_max, safe_y_min, safe_y_max, safe_w, safe_h = compute_safe_zone(
        x_max_mm, y_max_mm, safety_margin_mm,
        zone_width_mm=zone_width_mm,
        zone_height_mm=zone_height_mm,
    )

    mode_norm = (params.mode or "contour").lower().strip()
    ext_norm = (params.extraction_mode or "single").lower().strip()
    is_single_largest_only = (ext_norm == "outer")
    want_holes = bool(params.include_holes) or (ext_norm in ("holes", "all_holes"))

    filtered_px: List[Tuple[np.ndarray, bool]] = []  # (pts_px, is_closed)
    min_len = max(4.0, float(params.min_contour_length_px))
    min_area = max(2.0, float(params.min_contour_area_px))

    if mode_norm == "centerline":
        polylines_px, vis_mask = _extract_centerline_polylines(mask, min_len_px=min_len)
        for pts in polylines_px:
            closed = len(pts) >= 4 and float(np.hypot(pts[0, 0] - pts[-1, 0], pts[0, 1] - pts[-1, 1])) < 2.0
            filtered_px.append((pts, closed))
    else:
        vis_mask = mask
        if want_holes and not is_single_largest_only:
            raw_contours, hierarchy = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
            if raw_contours:
                all_raw = np.vstack([c.reshape(-1, 2) for c in raw_contours])
                raw_bw = max(1.0, float(np.max(all_raw[:, 0]) - np.min(all_raw[:, 0])))
                raw_bh = max(1.0, float(np.max(all_raw[:, 1]) - np.min(all_raw[:, 1])))
                est_scale = min(safe_w / raw_bw, safe_h / raw_bh) * (max(20.0, min(100.0, float(scale_pct))) / 100.0)
                raw_contours = _filter_concentric_thin_duplicates(
                    raw_contours, hierarchy, mask, est_scale, params.concentric_min_gap_mm
                )
        else:
            raw_contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        for c in raw_contours:
            arc = cv2.arcLength(c, closed=True)
            area = cv2.contourArea(c)
            if arc < min_len or area < min_area:
                continue
            pts = c.reshape(-1, 2).astype(np.float64)
            if len(pts) >= 3:
                filtered_px.append((pts, True))

    if is_single_largest_only and len(filtered_px) > 1:
        filtered_px.sort(
            key=lambda item: cv2.arcLength(item[0].astype(np.float32).reshape(-1, 1, 2), item[1]),
            reverse=True
        )
        filtered_px = [filtered_px[0]]

    # Vista previa sobre lienzo industrial oscuro
    preview_rgb = np.full((mask.shape[0], mask.shape[1], 3), (18, 22, 31), dtype=np.uint8)
    preview_rgb[vis_mask > 0] = (40, 62, 85)
    line_thick = max(1, min(3, mask.shape[1] // 200 + 1))
    for pts, is_closed in filtered_px:
        cv2.polylines(
            preview_rgb,
            [pts.astype(np.int32).reshape(-1, 1, 2)],
            isClosed=is_closed,
            color=(0, 229, 255),
            thickness=line_thick
        )

    if not filtered_px:
        return SafeScalingResult(
            contours_mm=[],
            preview_rgb=preview_rgb,
            effective_margin_mm=eff_margin,
            safe_bounds_mm=(safe_x_min, safe_x_max, safe_y_min, safe_y_max),
            design_width_mm=0.0,
            design_height_mm=0.0,
            real_min_margin_mm=eff_margin,
            origin_was_clamped=False,
        )

    # 1) Convertir a plano cartesiano (inversión vertical del eje Y antes de rotar)
    all_raw_pts = np.vstack([item[0] for item in filtered_px])
    max_px_y_orig = float(np.max(all_raw_pts[:, 1]))

    cartesian_contours: List[np.ndarray] = []
    closed_flags: List[bool] = []
    for pts_px, is_closed in filtered_px:
        cart = np.empty_like(pts_px, dtype=np.float64)
        cart[:, 0] = pts_px[:, 0]
        cart[:, 1] = max_px_y_orig - pts_px[:, 1]
        cartesian_contours.append(cart)
        closed_flags.append(is_closed)

    # 2) Rotación vectorial 2D ANTES de calcular el bounding box y escalar
    rot_angle = float(rotation_deg) % 360.0
    rotated_contours = rotate_contours_2d(cartesian_contours, rot_angle)

    # 3) Recalcular bounding box ajustado sobre los contornos YA rotados
    all_rot_pts = np.vstack(rotated_contours)
    min_rx = float(np.min(all_rot_pts[:, 0]))
    max_rx = float(np.max(all_rot_pts[:, 0]))
    min_ry = float(np.min(all_rot_pts[:, 1]))
    max_ry = float(np.max(all_rot_pts[:, 1]))

    bw_rot = max(1e-3, max_rx - min_rx)
    bh_rot = max(1e-3, max_ry - min_ry)

    pct = max(20.0, min(100.0, float(scale_pct))) / 100.0
    scale = min(safe_w / bw_rot, safe_h / bh_rot) * pct

    design_w = bw_rot * scale
    design_h = bh_rot * scale

    origin_was_clamped = False
    if anchor_mode == "work_origin":
        req_x, req_y = float(work_origin[0]), float(work_origin[1])
        max_allowed_ox = max(safe_x_min, safe_x_max - design_w)
        max_allowed_oy = max(safe_y_min, safe_y_max - design_h)
        x_offset = max(safe_x_min, min(req_x, max_allowed_ox))
        y_offset = max(safe_y_min, min(req_y, max_allowed_oy))
        if abs(x_offset - req_x) > 1e-3 or abs(y_offset - req_y) > 1e-3:
            origin_was_clamped = True
    else:
        # Centrado estricto dentro del rectángulo de margen de seguridad (Zona Naranja)
        x_offset = safe_x_min + (safe_w - design_w) / 2.0
        y_offset = safe_y_min + (safe_h - design_h) / 2.0

    tol_mm = max(0.08, min(2.5, float(params.approx_tol_mm)))
    scaled_contours_mm: List[np.ndarray] = []

    for pts_rot, is_closed in zip(rotated_contours, closed_flags):
        pts_mm = np.empty_like(pts_rot, dtype=np.float64)
        pts_mm[:, 0] = x_offset + (pts_rot[:, 0] - min_rx) * scale
        pts_mm[:, 1] = y_offset + (pts_rot[:, 1] - min_ry) * scale

        pts_mm[:, 0] = np.clip(pts_mm[:, 0], safe_x_min, safe_x_max)
        pts_mm[:, 1] = np.clip(pts_mm[:, 1], safe_y_min, safe_y_max)

        clean_poly = _simplify_and_clean_contour_mm(
            pts_mm=pts_mm,
            tol_mm=tol_mm,
            is_closed=is_closed,
            min_pt_dist_mm=0.15
        )
        if len(clean_poly) >= 2:
            clean_poly[:, 0] = np.clip(clean_poly[:, 0], safe_x_min, safe_x_max)
            clean_poly[:, 1] = np.clip(clean_poly[:, 1], safe_y_min, safe_y_max)
            scaled_contours_mm.append(clean_poly)

    ordered_mm = _order_contours_nearest_neighbor(scaled_contours_mm, start_pos=(x_offset, y_offset))

    if ordered_mm:
        merged = np.vstack(ordered_mm)
        real_min_margin = float(min(
            np.min(merged[:, 0]),
            float(x_max_mm) - np.max(merged[:, 0]),
            np.min(merged[:, 1]),
            float(y_max_mm) - np.max(merged[:, 1]),
        ))
        final_w = float(np.max(merged[:, 0]) - np.min(merged[:, 0]))
        final_h = float(np.max(merged[:, 1]) - np.min(merged[:, 1]))
    else:
        real_min_margin = eff_margin
        final_w, final_h = 0.0, 0.0

    return SafeScalingResult(
        contours_mm=ordered_mm,
        preview_rgb=preview_rgb,
        effective_margin_mm=eff_margin,
        safe_bounds_mm=(safe_x_min, safe_x_max, safe_y_min, safe_y_max),
        design_width_mm=final_w,
        design_height_mm=final_h,
        real_min_margin_mm=max(0.0, real_min_margin),
        origin_was_clamped=origin_was_clamped,
        rotation_deg=rot_angle,
        scale_factor=scale,
    )
