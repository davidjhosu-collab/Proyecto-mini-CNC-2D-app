"""
Gestor de configuración y persistencia en config.json para la
Fresadora / Grabadora Mecánica CNC de 2 ejes (X e Y) + Husillo DC (L298N).
Tolerante a claves antiguas de Eje Z (las ignora sin error y guarda limpio solo XY).
"""

import json
import os
from dataclasses import dataclass, field, asdict
from typing import Dict, List


@dataclass
class ToolPreset:
    name: str
    diameter_mm: float
    spindle_pwm: int          # 0 a 255 (control PWM en driver L298N)
    feedrate_xy: float        # mm/min (Avance de corte XY)


DEFAULT_TOOLS: Dict[str, ToolPreset] = {
    "Broca 1.0 mm": ToolPreset(
        name="Broca 1.0 mm",
        diameter_mm=1.0,
        spindle_pwm=255,      # 100%
        feedrate_xy=70.0,     # 70 mm/min
    ),
    "Broca 1.5 mm": ToolPreset(
        name="Broca 1.5 mm",
        diameter_mm=1.5,
        spindle_pwm=245,      # ~96%
        feedrate_xy=100.0,    # 100 mm/min
    ),
    "Broca 2.5 mm": ToolPreset(
        name="Broca 2.5 mm",
        diameter_mm=2.5,
        spindle_pwm=220,      # ~86%
        feedrate_xy=130.0,    # 130 mm/min
    ),
    "Personalizada": ToolPreset(
        name="Personalizada",
        diameter_mm=1.0,
        spindle_pwm=255,
        feedrate_xy=80.0,
    ),
}


STEPS_PER_REV = 2048.0
DEFAULT_SCREW_PITCH_MM = 1.35  # Calibración empírica: 10 vueltas (20,480 pasos) = 13.5 mm -> ~1517.04 pasos/mm


def steps_per_mm_from_pitch(screw_pitch_mm: float) -> float:
    """Calcula pasos por milímetro a partir del paso del tornillo (mm/vuelta)."""
    pitch = max(0.05, float(screw_pitch_mm))
    return STEPS_PER_REV / pitch


def speed_percent_to_delay_us(percent: int) -> int:
    """Mapea porcentaje de velocidad (5% a 100%) a retardo en microsegundos (7500 µs a 1150 µs)."""
    p = max(5, min(100, int(percent)))
    return round(7500.0 - ((p - 5) * (7500.0 - 1150.0) / 95.0))


def delay_us_to_speed_percent(delay_us: int) -> int:
    """Mapea retardo en microsegundos (7500 µs a 1150 µs) a porcentaje de velocidad (5% a 100%)."""
    d = max(1150, min(7500, int(delay_us)))
    return round(5.0 + ((7500.0 - d) * 95.0 / (7500.0 - 1150.0)))


def estimate_linear_speed_mm_min(delay_us: int, steps_per_mm: float) -> float:
    """Estima la velocidad lineal de trayectoria (mm/min) según el retardo por paso y pasos/mm."""
    d_us = max(100.0, float(delay_us))
    spm = max(1.0, float(steps_per_mm))
    return (1_000_000.0 / d_us / spm) * 60.0


@dataclass
class AxisLimits:
    """Límites físicos calibrados de carrera para los ejes X e Y (grados, mm y pasos)."""
    x_max_deg: float = 13333.3
    x_max_mm: float = 50.0
    x_max_steps: int = 75852
    y_max_deg: float = 16000.0
    y_max_mm: float = 60.0
    y_max_steps: int = 91022


@dataclass
class MachineConfig:
    selected_tool: str = "Broca 1.0 mm"
    tools: Dict[str, ToolPreset] = field(default_factory=lambda: {k: ToolPreset(**asdict(v)) for k, v in DEFAULT_TOOLS.items()})
    spin_up_dwell_sec: float = 2.0      # Tiempo de aceleración husillo (1.0 a 5.0 s)
    work_width_mm: float = 50.0
    work_height_mm: float = 60.0
    screw_pitch_mm: float = DEFAULT_SCREW_PITCH_MM
    last_port: str = ""
    last_baud: int = 115200
    spindle_safety_max_pwm: int = 255   # Techo máximo de seguridad para el PWM del husillo
    axis_limits: AxisLimits = field(default_factory=AxisLimits)
    stepper_speed_percent: int = 60     # Velocidad motores paso a paso 28BYJ-48 (5% a 100%)
    step_delay_us: int = 3824           # Retardo entre pasos en microsegundos (7500 a 1150 µs)
    last_machine_pos: List[float] = field(default_factory=lambda: [0.0, 0.0])
    work_origin_x: float = 0.0          # Punto de Inicio de Mecanizado X (Work Zero, mm)
    work_origin_y: float = 0.0          # Punto de Inicio de Mecanizado Y (Work Zero, mm)
    safety_margin_mm: float = 5.0       # Margen interior de seguridad a los bordes físicos (0.0 a máx dinámico)
    safe_zone_width_mm: float = 40.0    # Ancho editable de la Zona Naranja (5.0 a x_max_mm)
    safe_zone_height_mm: float = 50.0   # Alto editable de la Zona Naranja (5.0 a y_max_mm)
    rotation_deg: float = 0.0           # Rotación vectorial de la figura (0.0 a 360.0 grados)
    scale_pct: float = 100.0            # Escala dentro de zona segura (20% a 100%)
    pause_between_paths: bool = False   # Pausar entre contornos separados para levantar broca manualmente


class ConfigManager:
    """Maneja la carga, guardado y validación de config.json (2D XY)."""

    def __init__(self, config_path: str = "config.json"):
        self.config_path = os.path.abspath(config_path)
        self.config: MachineConfig = self.load()

    def get_tool(self, name: str) -> ToolPreset:
        """Obtiene un preset de broca por nombre, o retorna el preset por defecto."""
        if name in self.config.tools:
            return self.config.tools[name]
        return DEFAULT_TOOLS.get(name, DEFAULT_TOOLS["Broca 1.0 mm"])

    def set_tool(self, tool: ToolPreset):
        """Actualiza o añade un preset de broca."""
        self.config.tools[tool.name] = tool
        self.save()

    def load(self) -> MachineConfig:
        """Carga config.json ignorando claves antiguas de Eje Z sin fallar."""
        if not os.path.exists(self.config_path):
            cfg = MachineConfig()
            self._save_to_disk(cfg)
            return cfg

        try:
            with open(self.config_path, "r", encoding="utf-8") as f:
                data = json.load(f)

            tools_data = data.get("tools", {})
            tools_dict: Dict[str, ToolPreset] = {}
            for name, def_t in DEFAULT_TOOLS.items():
                if name in tools_data:
                    t_info = tools_data[name]
                    tools_dict[name] = ToolPreset(
                        name=name,
                        diameter_mm=float(t_info.get("diameter_mm", def_t.diameter_mm)),
                        spindle_pwm=int(t_info.get("spindle_pwm", def_t.spindle_pwm)),
                        feedrate_xy=float(t_info.get("feedrate_xy", def_t.feedrate_xy)),
                    )
                else:
                    tools_dict[name] = ToolPreset(**asdict(def_t))

            for name, t_info in tools_data.items():
                if name not in tools_dict:
                    tools_dict[name] = ToolPreset(
                        name=name,
                        diameter_mm=float(t_info.get("diameter_mm", 1.0)),
                        spindle_pwm=int(t_info.get("spindle_pwm", 255)),
                        feedrate_xy=float(t_info.get("feedrate_xy", 80.0)),
                    )

            raw_limits = data.get("axis_limits", {})
            def_lim = AxisLimits()
            axis_limits = AxisLimits(
                x_max_deg=float(raw_limits.get("x_max_deg", def_lim.x_max_deg)),
                x_max_mm=float(raw_limits.get("x_max_mm", def_lim.x_max_mm)),
                x_max_steps=int(raw_limits.get("x_max_steps", def_lim.x_max_steps)),
                y_max_deg=float(raw_limits.get("y_max_deg", def_lim.y_max_deg)),
                y_max_mm=float(raw_limits.get("y_max_mm", def_lim.y_max_mm)),
                y_max_steps=int(raw_limits.get("y_max_steps", def_lim.y_max_steps)),
            )

            speed_pct = int(data.get("stepper_speed_percent", 60))
            step_del = int(data.get("step_delay_us", speed_percent_to_delay_us(speed_pct)))
            screw_pitch = max(0.05, float(data.get("screw_pitch_mm", DEFAULT_SCREW_PITCH_MM)))

            raw_pos = data.get("last_machine_pos", [0.0, 0.0])
            if isinstance(raw_pos, list) and len(raw_pos) >= 2:
                last_pos = [float(raw_pos[0]), float(raw_pos[1])]
            else:
                last_pos = [0.0, 0.0]

            max_margin_lim = max(0.0, min(axis_limits.x_max_mm, axis_limits.y_max_mm) / 2.0 - 2.5)
            eff_margin = max(0.0, min(max_margin_lim, float(data.get("safety_margin_mm", 5.0))))
            def_zw = max(min(5.0, axis_limits.x_max_mm), axis_limits.x_max_mm - 2.0 * eff_margin)
            def_zh = max(min(5.0, axis_limits.y_max_mm), axis_limits.y_max_mm - 2.0 * eff_margin)
            raw_zw = float(data.get("safe_zone_width_mm", def_zw))
            raw_zh = float(data.get("safe_zone_height_mm", def_zh))
            safe_zw = max(min(5.0, axis_limits.x_max_mm), min(axis_limits.x_max_mm, raw_zw))
            safe_zh = max(min(5.0, axis_limits.y_max_mm), min(axis_limits.y_max_mm, raw_zh))

            cfg = MachineConfig(
                selected_tool=str(data.get("selected_tool", "Broca 1.0 mm")),
                tools=tools_dict,
                spin_up_dwell_sec=max(1.0, min(5.0, float(data.get("spin_up_dwell_sec", 2.0)))),
                work_width_mm=float(data.get("work_width_mm", axis_limits.x_max_mm)),
                work_height_mm=float(data.get("work_height_mm", axis_limits.y_max_mm)),
                screw_pitch_mm=screw_pitch,
                last_port=str(data.get("last_port", "")),
                last_baud=int(data.get("last_baud", 115200)),
                spindle_safety_max_pwm=max(0, min(255, int(data.get("spindle_safety_max_pwm", 255)))),
                axis_limits=axis_limits,
                stepper_speed_percent=max(5, min(100, speed_pct)),
                step_delay_us=max(1150, min(8000, step_del)),
                last_machine_pos=last_pos,
                work_origin_x=max(0.0, float(data.get("work_origin_x", 0.0))),
                work_origin_y=max(0.0, float(data.get("work_origin_y", 0.0))),
                safety_margin_mm=eff_margin,
                safe_zone_width_mm=safe_zw,
                safe_zone_height_mm=safe_zh,
                rotation_deg=float(data.get("rotation_deg", 0.0)) % 360.0,
                scale_pct=max(20.0, min(100.0, float(data.get("scale_pct", 100.0)))),
                pause_between_paths=bool(data.get("pause_between_paths", False)),
            )
            return cfg
        except Exception:
            cfg = MachineConfig()
            self._save_to_disk(cfg)
            return cfg

    def save(self):
        """Persiste la configuración actual a disco (solo X e Y, sin claves Z)."""
        self._save_to_disk(self.config)

    def _save_to_disk(self, cfg: MachineConfig):
        raw_dict = {
            "selected_tool": cfg.selected_tool,
            "spin_up_dwell_sec": cfg.spin_up_dwell_sec,
            "work_width_mm": cfg.work_width_mm,
            "work_height_mm": cfg.work_height_mm,
            "screw_pitch_mm": cfg.screw_pitch_mm,
            "last_port": cfg.last_port,
            "last_baud": cfg.last_baud,
            "spindle_safety_max_pwm": cfg.spindle_safety_max_pwm,
            "stepper_speed_percent": cfg.stepper_speed_percent,
            "step_delay_us": cfg.step_delay_us,
            "last_machine_pos": [round(float(v), 3) for v in cfg.last_machine_pos[:2]],
            "work_origin_x": round(float(cfg.work_origin_x), 3),
            "work_origin_y": round(float(cfg.work_origin_y), 3),
            "safety_margin_mm": round(float(cfg.safety_margin_mm), 2),
            "safe_zone_width_mm": round(float(cfg.safe_zone_width_mm), 2),
            "safe_zone_height_mm": round(float(cfg.safe_zone_height_mm), 2),
            "rotation_deg": round(float(cfg.rotation_deg) % 360.0, 1),
            "scale_pct": round(float(cfg.scale_pct), 1),
            "pause_between_paths": bool(cfg.pause_between_paths),
            "axis_limits": asdict(cfg.axis_limits),
            "tools": {k: asdict(v) for k, v in cfg.tools.items()},
        }
        parent_dir = os.path.dirname(self.config_path)
        if parent_dir:
            os.makedirs(parent_dir, exist_ok=True)
        with open(self.config_path, "w", encoding="utf-8") as f:
            json.dump(raw_dict, f, indent=2, ensure_ascii=False)
            f.flush()
            try:
                os.fsync(f.fileno())
            except OSError:
                pass
