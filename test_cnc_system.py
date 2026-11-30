"""
Suite de pruebas unitarias y de integración para la Fresadora / Grabadora CNC 2D (XY + Husillo L298N).
"""

import json
import os
import re
import sys
import unittest
import cv2
import numpy as np
from PIL import Image

from PyQt6.QtWidgets import QApplication, QMessageBox
from PyQt6.QtCore import Qt, QEvent
from PyQt6.QtGui import QKeyEvent
app = QApplication.instance() or QApplication(sys.argv + ['-platform', 'offscreen'])

from app.config_manager import (
    ConfigManager, ToolPreset, AxisLimits,
    speed_percent_to_delay_us, delay_us_to_speed_percent
)
from app.gcode_generator import (
    GCodeConfig, GCodeGenerator, parse_gcode_trajectories, validate_gcode_within_limits
)
from app.image_processor import (
    EdgeDetectionParams, extract_and_autoscale_image, load_image_unicode,
    find_best_rotation_angle
)
from app.serial_manager import SerialManager
from app.streamer_thread import GCodeStreamerThread
from app.settings_dialog import SettingsDialog
from app.main_window import MainWindow


class TestCNCFresadoraSystem(unittest.TestCase):

    def setUp(self):
        self.test_cfg_path = "test_config.json"
        if os.path.exists(self.test_cfg_path):
            os.remove(self.test_cfg_path)
        self.cfg_mgr = ConfigManager(self.test_cfg_path)

    def tearDown(self):
        if os.path.exists(self.test_cfg_path):
            os.remove(self.test_cfg_path)

    def test_01_tool_presets_exact_parameters(self):
        """Verifica presets de brocas 2D (diámetro, PWM L298N y avance XY)."""
        t1 = self.cfg_mgr.get_tool("Broca 1.0 mm")
        self.assertEqual(t1.diameter_mm, 1.0)
        self.assertEqual(t1.spindle_pwm, 255)
        self.assertEqual(t1.feedrate_xy, 70.0)

        t2 = self.cfg_mgr.get_tool("Broca 1.5 mm")
        self.assertEqual(t2.diameter_mm, 1.5)
        self.assertEqual(t2.spindle_pwm, 245)
        self.assertEqual(t2.feedrate_xy, 100.0)

        t3 = self.cfg_mgr.get_tool("Broca 2.5 mm")
        self.assertEqual(t3.diameter_mm, 2.5)
        self.assertEqual(t3.spindle_pwm, 220)
        self.assertEqual(t3.feedrate_xy, 130.0)

    def test_02_config_persistence_and_legacy_z_tolerance(self):
        """Verifica persistencia y tolerancia a claves z_* antiguas en config.json."""
        legacy = {
            "selected_tool": "Broca 1.5 mm",
            "z_mode": "Modo A",
            "z_safe": 2.0,
            "z_cut": -0.3,
            "axis_limits": {
                "x_max_deg": 10000.0, "x_max_mm": 45.0, "x_max_steps": 68265,
                "y_max_deg": 12000.0, "y_max_mm": 55.0, "y_max_steps": 83435,
                "z_max_deg": 1800.0, "z_max_mm": 15.0, "z_max_steps": 22755
            }
        }
        with open(self.test_cfg_path, "w", encoding="utf-8") as f:
            json.dump(legacy, f)

        loaded = ConfigManager(self.test_cfg_path)
        self.assertEqual(loaded.config.axis_limits.x_max_mm, 45.0)
        self.assertEqual(loaded.config.axis_limits.y_max_mm, 55.0)
        self.assertFalse(hasattr(loaded.config.axis_limits, "z_max_mm"))

        loaded.save()
        with open(self.test_cfg_path, "r", encoding="utf-8") as f:
            saved_raw = json.load(f)
        self.assertNotIn("z_mode", saved_raw)
        self.assertNotIn("z_max_mm", saved_raw["axis_limits"])

    def test_03_gcode_generation_pure_2d_xy(self):
        """Verifica que el G-Code vectorial 2D incluya G21/M03/G04/G01/M05 y CERO comandos Z."""
        config = GCodeConfig(
            tool_name="Broca 1.0 mm",
            tool_diameter_mm=1.0,
            spindle_pwm=255,
            feedrate=70.0,
            spin_up_dwell=2.0
        )
        gen = GCodeGenerator(config)
        contour = np.array([[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0], [0.0, 0.0]])
        gcode, _ = gen.generate_vector_gcode([contour])
        gcode_text = "\n".join(gcode)

        self.assertIn("G21", gcode_text)
        self.assertIn("M03 S255", gcode_text)
        self.assertIn("G04 P2.0", gcode_text)
        self.assertIn("F70", gcode_text)
        self.assertIn("M05", gcode_text)
        for line in gcode:
            if line.startswith(";"):
                continue
            cmd = line.split(";")[0].strip().upper()
            self.assertNotIn("Z", cmd, f"Se emitió comando con Eje Z en modo 2D: {line}")

    def test_04_cartesian_trajectory_parser(self):
        sample_gcode = [
            "G90",
            "G00 X5.00 Y5.00",
            "M03 S255",
            "G04 P2.0",
            "G01 X15.00 Y5.00 F70",
            "G01 X15.00 Y15.00",
            "M05"
        ]
        (rx, ry), (cx, cy) = parse_gcode_trajectories(sample_gcode)
        self.assertGreater(len(rx), 0)
        self.assertGreater(len(cx), 0)

    def test_05_serial_emergency_stop_non_blocking(self):
        ser_mgr = SerialManager()
        self.assertFalse(ser_mgr.send_emergency_stop())

    def test_06_main_window_gui_and_estop(self):
        win = MainWindow(config_path=self.test_cfg_path)
        self.assertEqual(win.combo_tools.currentText(), "Broca 1.0 mm")
        self.assertEqual(win.spin_tool_pwm.value(), 255)
        self.assertEqual(win.spin_tool_feed.value(), 70.0)

        win.combo_tools.setCurrentText("Broca 2.5 mm")
        self.assertEqual(win.spin_tool_pwm.value(), 220)
        self.assertEqual(win.spin_tool_feed.value(), 130.0)

        win.show()
        self.assertFalse(win.is_alarm_active)
        win._trigger_emergency_stop()
        self.assertTrue(win.is_alarm_active)
        self.assertFalse(win.alarm_banner.isHidden())
        win._clear_alarm()
        self.assertFalse(win.is_alarm_active)
        self.assertTrue(win.alarm_banner.isHidden())
        win.close()

    def test_07_spindle_safety_cap(self):
        win = MainWindow(config_path=self.test_cfg_path)
        win.combo_tools.setCurrentText("Broca 1.0 mm")
        win.config_mgr.config.spindle_safety_max_pwm = 150
        win.config_mgr.save()
        self.assertEqual(win._build_config().spindle_pwm, 150)
        win.close()

    def test_08_pause_resume_behavior(self):
        ser_mgr = SerialManager()
        streamer = GCodeStreamerThread(
            ser_mgr, ["G00 X0 Y0", "G01 X10 Y10 F100"], spindle_pwm=200, spin_up_dwell=0.05
        )
        self.assertFalse(streamer._is_paused)
        streamer.pause()
        self.assertTrue(streamer._is_paused)
        streamer.resume()
        self.assertFalse(streamer._is_paused)

    def test_09_stepper_speed_helpers_and_persistence(self):
        self.assertEqual(speed_percent_to_delay_us(5), 7500)
        self.assertEqual(speed_percent_to_delay_us(100), 1150)
        self.assertEqual(speed_percent_to_delay_us(60), 3824)
        self.assertEqual(delay_us_to_speed_percent(7500), 5)
        self.assertEqual(delay_us_to_speed_percent(1150), 100)

        dlg = SettingsDialog(self.cfg_mgr)
        dlg.set_active_tab(2)
        dlg.slider_speed.setValue(85)
        self.assertIn("85%", dlg.lbl_speed_val.text())
        dlg._on_accept()
        self.assertEqual(ConfigManager(self.test_cfg_path).config.stepper_speed_percent, 85)

    def test_10_settings_dialog_no_z_widgets_and_size(self):
        win = MainWindow(config_path=self.test_cfg_path)
        dlg = SettingsDialog(win.config_mgr, serial_mgr=win.serial_mgr, parent=win)

        for z_attr in ("btn_jog_zp", "btn_jog_zm", "lbl_z_jog", "rb_mode_z_a", "rb_mode_z_b", "spin_z_safe", "spin_z_cut"):
            self.assertFalse(hasattr(win, z_attr), f"MainWindow todavía tiene atributo Z: {z_attr}")

        self.assertEqual(dlg.tabs.count(), 3)
        for z_attr in ("btn_z_neg", "btn_z_pos", "btn_zero_z", "btn_limit_z", "lbl_readout_z", "spin_lim_z_mm", "rb_mode_z_a"):
            self.assertFalse(hasattr(dlg, z_attr), f"SettingsDialog todavía tiene atributo Z: {z_attr}")

        self.assertGreaterEqual(dlg.minimumWidth(), 850)
        self.assertGreaterEqual(dlg.minimumHeight(), 700)
        self.assertGreaterEqual(dlg.width(), 900)
        self.assertGreaterEqual(dlg.height(), 760)
        dlg.close()
        win.close()

    def test_11_single_axis_jog_never_moves_other_axis(self):
        win = MainWindow(config_path=self.test_cfg_path)
        sent = []
        win.serial_mgr.is_connected = lambda: True
        win.serial_mgr.send_line = lambda line: sent.append(line)
        win.rb_5.setChecked(True)
        win._update_tool_position(20.0, 20.0, sync_target=True)

        win.btn_jog_xp.click()
        self.assertEqual(sent[-2:], ["G90", "G00 X25.00"])
        self.assertNotIn("Y", sent[-1])

        win.btn_jog_xm.click()
        self.assertEqual(sent[-2:], ["G90", "G00 X20.00"])
        self.assertNotIn("Y", sent[-1])

        win.btn_jog_yp.click()
        self.assertEqual(sent[-2:], ["G90", "G00 Y25.00"])
        self.assertNotIn("X", sent[-1])

        win.btn_jog_ym.click()
        self.assertEqual(sent[-2:], ["G90", "G00 Y20.00"])
        self.assertNotIn("X", sent[-1])

        sent.clear()
        win.btn_jog_home.click()
        self.assertIn("G00 X0.00 Y0.00", sent)
        win.close()

    def test_12_limits_test_single_cycle_ida_y_vuelta_xy(self):
        win = MainWindow(config_path=self.test_cfg_path)
        sent_cmds = []
        mock_serial = SerialManager()
        mock_serial.is_connected = lambda: True
        mock_serial.send_line = lambda line: sent_cmds.append(line)

        dlg = SettingsDialog(win.config_mgr, serial_mgr=mock_serial, parent=win)
        dlg.set_active_tab(2)
        dlg._apply_standard_area_50x60(show_dialog=False)
        sent_cmds.clear()

        started = dlg._start_perimeter_test(confirm_dialog=False)
        self.assertTrue(started)
        self.assertTrue(dlg.perimeter_thread.wait(5000))
        app.processEvents()

        expected_seq = [
            "M05",
            "G90",
            "G00 X0.00 Y0.00",
            "G00 X50.00",
            "G00 X0.00",
            "G00 Y60.00",
            "G00 Y0.00",
        ]
        m05_idx = sent_cmds.index("M05")
        self.assertEqual(sent_cmds[m05_idx:], expected_seq)
        self.assertEqual(sent_cmds.count("G00 X50.00"), 1)
        self.assertEqual(sent_cmds.count("G00 Y60.00"), 1)
        self.assertTrue(dlg.btn_test_limits.isEnabled())
        self.assertIn("ida y vuelta X e Y", dlg.lbl_perimeter_status.text())
        dlg.close()
        win.close()

    def test_13_post_calibration_immediate_position_sync(self):
        win = MainWindow(config_path=self.test_cfg_path)
        sent = []
        win.serial_mgr.is_connected = lambda: True
        win.serial_mgr.send_line = lambda line: sent.append(line)

        dlg = SettingsDialog(win.config_mgr, serial_mgr=win.serial_mgr, parent=win)
        dlg.set_active_tab(2)
        dlg.rb_step_custom.setChecked(True)
        dlg.spin_custom_deg.setValue(3600.0)
        dlg._jog_calib('X', +1)
        dlg._set_axis_max_limit('X', show_dialog=False)

        dlg.spin_custom_deg.setValue(7200.0)
        dlg._jog_calib('Y', +1)
        dlg._set_axis_max_limit('Y', show_dialog=False)

        expected_x = dlg.calib_pos_mm['X']
        expected_y = dlg.calib_pos_mm['Y']

        dlg._on_accept()
        self.assertAlmostEqual(win.machine_x, expected_x, places=2)
        self.assertAlmostEqual(win.machine_y, expected_y, places=2)
        self.assertAlmostEqual(win.target_x, expected_x, places=2)
        self.assertAlmostEqual(win.target_y, expected_y, places=2)

        xs, ys = win.tool_dot.getData()
        self.assertAlmostEqual(float(xs[0]), expected_x, places=2)
        self.assertAlmostEqual(float(ys[0]), expected_y, places=2)
        self.assertIn("M114", sent)
        win.close()

    def test_14_smart_partial_clamping_and_repeated_clicks(self):
        win = MainWindow(config_path=self.test_cfg_path)
        sent = []
        win.serial_mgr.is_connected = lambda: True
        win.serial_mgr.send_line = lambda line: sent.append(line)
        win.rb_10.setChecked(True)
        win._update_tool_position(46.0, 10.0, sync_target=True)

        self.assertTrue(win._send_jog(+1, 0))
        self.assertEqual(sent[-1], "G00 X50.00")
        self.assertAlmostEqual(win.machine_x, 50.0)

        sent.clear()
        self.assertFalse(win._send_jog(+1, 0))
        self.assertEqual(sent, [])

        win.rb_5.setChecked(True)
        for _ in range(5):
            win.btn_jog_xm.click()
        self.assertAlmostEqual(win.machine_x, 25.0)
        win.close()

    def test_15_pos_2d_telemetry_and_work_origin(self):
        win = MainWindow(config_path=self.test_cfg_path)
        win.serial_mgr.process_incoming_line("POS:15.00,20.00")
        app.processEvents()
        self.assertAlmostEqual(win.machine_x, 15.0)
        self.assertAlmostEqual(win.machine_y, 20.0)

        win._set_work_origin_here()
        self.assertEqual(win.config_mgr.config.axis_limits.x_max_mm, 50.0)
        self.assertEqual(win.config_mgr.config.axis_limits.y_max_mm, 60.0)

        gen = GCodeGenerator(GCodeConfig(width_mm=20.0, height_mm=20.0, origin_x=15.0, origin_y=20.0))
        sq = np.array([[0.0, 0.0], [20.0, 0.0], [20.0, 20.0], [0.0, 20.0], [0.0, 0.0]])
        gcode_ok, _ = gen.generate_vector_gcode([sq], apply_origin_offset=True)
        self.assertTrue(win._validate_gcode_for_limits(gcode_ok, show_dialog=False))

        big = np.array([[0.0, 0.0], [40.0, 0.0], [40.0, 40.0], [0.0, 40.0], [0.0, 0.0]])
        gcode_bad, _ = gen.generate_vector_gcode([big], apply_origin_offset=True)
        self.assertFalse(win._validate_gcode_for_limits(gcode_bad, show_dialog=False))
        win.close()

    def test_16_manual_panel_no_widget_overlaps(self):
        win = MainWindow(config_path=self.test_cfg_path)
        win.resize(1280, 850)
        win.show()
        app.processEvents()

        def rect_in_win(w):
            return w.rect().translated(w.mapTo(win, w.rect().topLeft()))

        r_yp = rect_in_win(win.btn_jog_yp)
        r_home = rect_in_win(win.btn_jog_home)
        r_ym = rect_in_win(win.btn_jog_ym)
        r_xm = rect_in_win(win.btn_jog_xm)
        r_xp = rect_in_win(win.btn_jog_xp)

        self.assertFalse(r_yp.intersects(r_home))
        self.assertFalse(r_home.intersects(r_ym))
        self.assertFalse(r_xm.intersects(r_home))
        self.assertFalse(r_xp.intersects(r_home))
        win.close()

    def test_17_settings_dialog_estop_and_escape(self):
        orig_critical = QMessageBox.critical
        QMessageBox.critical = lambda *args, **kwargs: None
        try:
            win = MainWindow(config_path=self.test_cfg_path)
            dlg = SettingsDialog(self.cfg_mgr, serial_mgr=win.serial_mgr, parent=win)
            dispatched = []
            win.serial_mgr.send_emergency_stop = lambda: dispatched.append(True)

            dlg._trigger_emergency_stop(show_dialog=False)
            self.assertTrue(dispatched)
            self.assertTrue(win.is_alarm_active)

            dispatched.clear()
            esc = QKeyEvent(QEvent.Type.KeyPress, Qt.Key.Key_Escape, Qt.KeyboardModifier.NoModifier)
            dlg.keyPressEvent(esc)
            self.assertTrue(dispatched)
            win.close()
        finally:
            QMessageBox.critical = orig_critical

    def test_18_no_cal_zero_in_main_window_and_go_center_and_park(self):
        win = MainWindow(config_path=self.test_cfg_path)
        dlg = SettingsDialog(win.config_mgr, serial_mgr=win.serial_mgr, parent=win)

        self.assertFalse(hasattr(win, "btn_zero"))
        self.assertFalse(hasattr(win, "_set_zero"))
        self.assertTrue(hasattr(dlg, "btn_zero_all"))
        self.assertTrue(hasattr(win, "btn_go_center"))
        self.assertTrue(hasattr(win, "btn_park_origin"))
        self.assertTrue(hasattr(win, "btn_set_work_origin"))

        sent = []
        win.serial_mgr.is_connected = lambda: True
        win.serial_mgr.send_line = lambda line: sent.append(line)

        win.btn_go_center.click()
        self.assertIn("G90", sent)
        self.assertIn("G00 X25.00 Y30.00", sent)
        self.assertAlmostEqual(win.machine_x, 25.0)
        self.assertAlmostEqual(win.machine_y, 30.0)

        sent.clear()
        win.btn_park_origin.click()
        self.assertEqual(sent, ["M05", "G90", "G00 X0.00 Y0.00", "M18"])
        self.assertAlmostEqual(win.machine_x, 0.0)
        self.assertAlmostEqual(win.machine_y, 0.0)
        self.assertIn("aparcada en (0, 0)", win.statusBar().currentMessage().lower())

        dlg.close()
        win.close()

    def test_19_synthetic_image_edge_detection_autoscale_y_inversion_and_pwm_cap(self):
        """
        Verifica con una imagen sintética en memoria (figuras blancas sobre fondo negro):
        1. Detección de bordes y simplificación approxPolyDP sin crashear (+ ruta Unicode con tildes).
        2. Todas las coordenadas X e Y cumplen estrictamente:
           safety_margin_mm <= X <= (x_max_mm - safety_margin_mm) y
           safety_margin_mm <= Y <= (y_max_mm - safety_margin_mm).
        3. Se conserva la relación de aspecto, se invierte correctamente el eje Y y NO hay comandos Z.
        4. El PWM en M03 S... nunca supera spindle_safety_max_pwm, y ;PAUSE_TOOL_LIFT se inserta con >1 contorno.
        """
        # Imagen sintética 300x200 px: bloque ancho arriba (y=20..120, x=50..250) y bloque pequeño abajo (y=150..170)
        canvas = np.zeros((200, 300, 3), dtype=np.uint8)
        cv2.rectangle(canvas, (50, 20), (250, 120), (255, 255, 255), -1)
        cv2.rectangle(canvas, (130, 150), (170, 170), (255, 255, 255), -1)
        pil_img = Image.fromarray(canvas)

        unicode_path = "test_diseño_árbol_cnc.png"
        try:
            ok_enc, buf = cv2.imencode(".png", canvas)
            self.assertTrue(ok_enc)
            buf.tofile(unicode_path)
            loaded_pil = load_image_unicode(unicode_path)
            self.assertEqual(loaded_pil.size, (300, 200))
        finally:
            if os.path.exists(unicode_path):
                os.remove(unicode_path)

        x_max, y_max, margin = 50.0, 60.0, 6.0  # Zona segura interior: X en [6..44], Y en [6..54]
        params = EdgeDetectionParams(mode="binary", approx_tol_mm=0.30, extraction_mode="all")
        res = extract_and_autoscale_image(
            pil_img, params, x_max_mm=x_max, y_max_mm=y_max, safety_margin_mm=margin, scale_pct=100.0
        )

        self.assertGreaterEqual(len(res.contours_mm), 2)
        self.assertAlmostEqual(res.design_width_mm / res.design_height_mm, 200.0 / 150.0, delta=0.05)

        # Inversión vertical Y: el bloque ancho estaba ARRIBA en la foto -> Y mayor en plano cartesiano CNC
        mean_ys = [float(np.mean(c[:, 1])) for c in res.contours_mm]
        spans_x = [float(np.max(c[:, 0]) - np.min(c[:, 0])) for c in res.contours_mm]
        self.assertGreater(mean_ys[int(np.argmax(spans_x))], mean_ys[int(np.argmin(spans_x))])

        # Probar modo "outer" (solo silueta principal) y modo "canny"
        res_outer = extract_and_autoscale_image(
            pil_img, EdgeDetectionParams(mode="binary", extraction_mode="outer"),
            x_max_mm=x_max, y_max_mm=y_max, safety_margin_mm=margin
        )
        self.assertEqual(len(res_outer.contours_mm), 1)

        res_canny = extract_and_autoscale_image(
            pil_img, EdgeDetectionParams(mode="canny", canny_low=60, canny_high=160, approx_tol_mm=0.35),
            x_max_mm=x_max, y_max_mm=y_max, safety_margin_mm=margin
        )
        self.assertGreaterEqual(len(res_canny.contours_mm), 2)
        self.assertAlmostEqual(res_canny.design_width_mm / res_canny.design_height_mm, 200.0 / 150.0, delta=0.06)

        cfg = GCodeConfig(
            spindle_pwm=255,
            spindle_safety_max_pwm=140,
            feedrate=80.0,
            spin_up_dwell=1.5,
            pause_between_paths=True,
            safety_margin_mm=margin,
        )
        gen = GCodeGenerator(cfg)
        gcode, _ = gen.generate_vector_gcode(res.contours_mm, apply_origin_offset=False)
        gcode_txt = "\n".join(gcode)

        self.assertIn("G21", gcode_txt)
        self.assertIn(";PAUSE_TOOL_LIFT", gcode_txt)

        re_x = re.compile(r'X([-+]?[0-9]*\.?[0-9]+)')
        re_y = re.compile(r'Y([-+]?[0-9]*\.?[0-9]+)')
        re_s = re.compile(r'M03\s+S([0-9]+)')

        checked_coords = 0
        for line in gcode:
            if line.startswith(";"):
                continue
            cmd = line.split(";")[0].strip().upper()
            self.assertNotIn("Z", cmd)

            ms = re_s.search(cmd)
            if ms:
                self.assertLessEqual(int(ms.group(1)), 140)

            mx = re_x.search(cmd)
            my = re_y.search(cmd)
            if mx:
                xv = float(mx.group(1))
                self.assertGreaterEqual(xv, margin - 0.02)
                self.assertLessEqual(xv, (x_max - margin) + 0.02)
                checked_coords += 1
            if my:
                yv = float(my.group(1))
                self.assertGreaterEqual(yv, margin - 0.02)
                self.assertLessEqual(yv, (y_max - margin) + 0.02)
                checked_coords += 1

        self.assertGreater(checked_coords, 8)

    def test_20_main_window_image_generation_and_summary_card(self):
        """Verifica en MainWindow el flujo Cargar Imagen -> Auto-Escalado Seguro -> Resumen y rectángulo de margen."""
        win = MainWindow(config_path=self.test_cfg_path)
        canvas = np.zeros((200, 200, 3), dtype=np.uint8)
        cv2.circle(canvas, (100, 100), 65, (255, 255, 255), -1)
        win.current_pil_img = Image.fromarray(canvas)
        win.spin_safety_margin.setValue(5.0)
        win.combo_edge_mode.setCurrentIndex(0)  # Contorno Único / Logos

        win._generate_gcode_action()
        self.assertGreater(len(win.generated_gcode), 5)
        self.assertIn("Margen libre: ≥ 5.0 mm", win.lbl_gcode_summary.text())

        sx, sy = win.curve_safe_margin.getData()
        self.assertAlmostEqual(float(np.min(sx)), 5.0, places=2)
        self.assertAlmostEqual(float(np.max(sx)), 45.0, places=2)
        self.assertAlmostEqual(float(np.min(sy)), 5.0, places=2)
        self.assertAlmostEqual(float(np.max(sy)), 55.0, places=2)
        win.close()

    def test_21_thin_stroke_square_single_contour_4_g01_single_pass(self):
        """
        Verifica con una imagen sintética de un cuadrado negro con borde fino de 6 px sobre fondo blanco:
        1. El generador produce exactamente 1 contorno (sin doble trazo ni contornos concéntricos duplicados).
        2. El contorno se simplifica a exactamente 4 segmentos rectos G01 (1 sola pasada cerrada).
        3. Todas las coordenadas (X, Y) caen estrictamente dentro de [safety_margin_mm, max_mm - safety_margin_mm].
        """
        canvas = np.full((240, 240, 3), 255, dtype=np.uint8)
        cv2.rectangle(canvas, (50, 50), (190, 190), (0, 0, 0), thickness=6)
        pil_sq = Image.fromarray(canvas)

        x_max, y_max, margin = 50.0, 60.0, 5.0  # Zona segura: X en [5..45], Y en [5..55]

        for test_params in (
            EdgeDetectionParams(mode="contour", include_holes=False, approx_tol_mm=0.25),
            EdgeDetectionParams(mode="contour", include_holes=True, approx_tol_mm=0.25),
            EdgeDetectionParams(mode="centerline", approx_tol_mm=0.25),
        ):
            res = extract_and_autoscale_image(
                pil_sq, test_params, x_max_mm=x_max, y_max_mm=y_max, safety_margin_mm=margin, scale_pct=100.0
            )
            self.assertEqual(
                len(res.contours_mm), 1,
                f"Modo {test_params.mode} (holes={test_params.include_holes}) generó {len(res.contours_mm)} contornos en vez de 1"
            )
            self.assertEqual(
                len(res.contours_mm[0]), 5,
                f"El cuadrado debe tener 5 vértices cerrando 4 lados, obtuvo {len(res.contours_mm[0])}"
            )

            gen = GCodeGenerator(GCodeConfig(feedrate=70.0, spindle_pwm=220, safety_margin_mm=margin))
            gcode, _ = gen.generate_vector_gcode(res.contours_mm, apply_origin_offset=False)

            g01_lines = [ln for ln in gcode if ln.strip().startswith("G01 ")]
            self.assertEqual(
                len(g01_lines), 4,
                f"Se esperaban exactamente 4 segmentos G01 en 1 sola pasada, se generaron {len(g01_lines)}: {g01_lines}"
            )

            re_x = re.compile(r'X([-+]?[0-9]*\.?[0-9]+)')
            re_y = re.compile(r'Y([-+]?[0-9]*\.?[0-9]+)')
            for ln in gcode:
                if ln.startswith(";"):
                    continue
                cmd = ln.split(";")[0].strip().upper()
                self.assertNotIn("Z", cmd)
                mx = re_x.search(cmd)
                my = re_y.search(cmd)
                if mx:
                    xv = float(mx.group(1))
                    self.assertGreaterEqual(xv, margin - 1e-2)
                    self.assertLessEqual(xv, (x_max - margin) + 1e-2)
                if my:
                    yv = float(my.group(1))
                    self.assertGreaterEqual(yv, margin - 1e-2)
                    self.assertLessEqual(yv, (y_max - margin) + 1e-2)

    def test_22_gui_zero_overlaps_1024x680_and_1280x760(self):
        """
        Verifica estabilidad de layout a 1024x680 y 1280x760:
        - El rectángulo del panel izquierdo NO intersecta el plano cartesiano 2D.
        - La barra superior y la barra inferior de ejecución no intersectan el plano cartesiano.
        - Los 5 botones de la cruceta XY no se solapan entre sí.
        """
        win = MainWindow(config_path=self.test_cfg_path)
        self.assertEqual(win.minimumWidth(), 1024)
        self.assertEqual(win.minimumHeight(), 680)
        self.assertFalse(win.main_splitter.childrenCollapsible())
        self.assertEqual(win.left_tabs.count(), 2)

        def rect_in_win(w):
            return w.rect().translated(w.mapTo(win, w.rect().topLeft()))

        for w_size, h_size in ((1024, 680), (1280, 760)):
            win.resize(w_size, h_size)
            win.left_tabs.setCurrentIndex(0)
            win.tab_preview.setCurrentIndex(0)
            win.show()
            app.processEvents()
            _ = win.grab()
            app.processEvents()

            left_rect = rect_in_win(win.left_panel)
            plot_rect = rect_in_win(win.plot_cartesian)
            top_rect = rect_in_win(win.top_bar)
            exec_rect = rect_in_win(win.bottom_exec_bar)

            self.assertGreaterEqual(left_rect.width(), 360)
            self.assertLessEqual(left_rect.width(), 440)
            self.assertGreater(plot_rect.width(), 450)

            self.assertFalse(
                left_rect.intersects(plot_rect),
                f"Solapamiento detectado a {w_size}x{h_size}: left={left_rect} vs plot={plot_rect}"
            )
            self.assertFalse(top_rect.intersects(plot_rect))
            self.assertFalse(plot_rect.intersects(exec_rect))

            jog_buttons = [
                win.btn_jog_yp,
                win.btn_jog_xm,
                win.btn_jog_home,
                win.btn_jog_xp,
                win.btn_jog_ym,
            ]
            jog_rects = [rect_in_win(b) for b in jog_buttons]
            for i in range(len(jog_rects)):
                self.assertGreater(jog_rects[i].width(), 60)
                self.assertGreater(jog_rects[i].height(), 30)
                for j in range(i + 1, len(jog_rects)):
                    self.assertFalse(
                        jog_rects[i].intersects(jog_rects[j]),
                        f"Botones de cruceta {i} y {j} se solapan a {w_size}x{h_size}"
                    )

            # Verificar pestaña 2 ("Imagen && G-Code"): títulos con && y cero recorte horizontal
            self.assertIn("&&", win.left_tabs.tabText(0))
            self.assertIn("&&", win.left_tabs.tabText(1))
            self.assertTrue(win.scroll_tab_image.widgetResizable())

            win.left_tabs.setCurrentIndex(1)
            app.processEvents()
            _ = win.grab()
            app.processEvents()

            vp = win.scroll_tab_image.viewport()
            vp_rect = rect_in_win(vp)
            self.assertLessEqual(win.tab_image_page.minimumSizeHint().width(), 340)

            key_widgets = [
                ("btn_load_image", win.btn_load_image),
                ("lbl_edge_thumb", win.lbl_edge_thumb),
                ("combo_edge_mode", win.combo_edge_mode),
                ("slider_thresh", win.slider_thresh),
                ("spin_safety_margin", win.spin_safety_margin),
                ("spin_scale_pct", win.spin_scale_pct),
                ("spin_zone_w", win.spin_zone_w),
                ("spin_zone_h", win.spin_zone_h),
                ("spin_approx_mm", win.spin_approx_mm),
                ("spin_min_len", win.spin_min_len),
                ("slider_rotation", win.slider_rotation),
                ("spin_rotation", win.spin_rotation),
                ("btn_rot_0", win.btn_rot_0),
                ("btn_rot_45", win.btn_rot_45),
                ("btn_rot_90", win.btn_rot_90),
                ("btn_rot_auto", win.btn_rot_auto),
                ("combo_anchor_mode", win.combo_anchor_mode),
                ("btn_gen_gcode", win.btn_gen_gcode),
                ("lbl_gcode_summary", win.lbl_gcode_summary),
            ]
            for name, w_item in key_widgets:
                w_rect = rect_in_win(w_item)
                self.assertGreaterEqual(
                    w_rect.left(), vp_rect.left(),
                    f"Widget {name} desborda por la izquierda a {w_size}x{h_size}: {w_rect} vs {vp_rect}"
                )
                self.assertLessEqual(
                    w_rect.right(), vp_rect.right(),
                    f"Widget {name} recortado por el borde derecho a {w_size}x{h_size}: right={w_rect.right()} > vp_right={vp_rect.right()}"
                )

        win.close()

    def test_23_trajectory_speed_slider_mapping_and_live_injection(self):
        """Verifica slider 5%..100% -> 7500..1150 us y envío de CAL:SPEED en reposo y durante streaming."""
        win = MainWindow(config_path=self.test_cfg_path)
        sent = []
        win.serial_mgr.is_connected = lambda: True
        win.serial_mgr.send_line = lambda line: (sent.append(line) or True)

        self.assertEqual(win.slider_traj_speed.minimum(), 5)
        self.assertEqual(win.slider_traj_speed.maximum(), 100)

        # En reposo: 5% -> 7500 us
        win.slider_traj_speed.setValue(5)
        self.assertIn("CAL:SPEED,7500", sent)
        self.assertIn("5%", win.lbl_traj_speed_val.text())
        self.assertIn("mm/min", win.lbl_traj_speed_val.text())
        self.assertEqual(ConfigManager(self.test_cfg_path).config.step_delay_us, 7500)

        # En reposo: 100% -> 1150 us
        sent.clear()
        win.slider_traj_speed.setValue(100)
        self.assertIn("CAL:SPEED,1150", sent)
        self.assertEqual(ConfigManager(self.test_cfg_path).config.step_delay_us, 1150)

        # Inyección prioritaria durante streaming activo
        sent.clear()
        streamer = GCodeStreamerThread(win.serial_mgr, ["G01 X10 Y10 F70", "G01 X20 Y20 F70"])
        streamer.isRunning = lambda: True
        win.streamer_thread = streamer
        win.slider_traj_speed.setValue(40)
        expected_delay = speed_percent_to_delay_us(40)
        self.assertFalse(streamer._priority_commands.empty())
        streamer._flush_priority_commands()
        self.assertIn(f"CAL:SPEED,{expected_delay}", sent)
        win.streamer_thread = None
        win.close()

    def test_24_auto_park_on_disconnect_and_close_only_when_not_at_origin(self):
        """Verifica retorno automático a (0,0) al desconectar/cerrar solo si la máquina no está en (0,0)."""
        win = MainWindow(config_path=self.test_cfg_path)
        sent = []
        connected_state = [True]
        win.serial_mgr.is_connected = lambda: connected_state[0]
        win.serial_mgr.send_line = lambda line: (sent.append(line) or True)
        win.serial_mgr.disconnect = lambda: connected_state.__setitem__(0, False)

        # Caso 1: Ya está en (0, 0) -> al desconectar NO envía ningún G00
        win._update_tool_position(0.0, 0.0, sync_target=True)
        win._toggle_connection()
        self.assertFalse(any("G00" in c for c in sent), f"No debía enviar G00 estando en (0,0): {sent}")
        self.assertIn("M05", sent)
        self.assertIn("M18", sent)
        self.assertFalse(connected_state[0])

        # Caso 2: Fuera de (0, 0) -> al desconectar envía M05 -> G90 -> G00 X0.00 Y0.00 -> M18
        sent.clear()
        connected_state[0] = True
        win._update_tool_position(22.5, 18.0, sync_target=True)
        win._toggle_connection()
        self.assertEqual(sent[:4], ["M05", "G90", "G00 X0.00 Y0.00", "M18"])
        self.assertAlmostEqual(win.machine_x, 0.0)
        self.assertAlmostEqual(win.machine_y, 0.0)
        self.assertFalse(connected_state[0])

        # Caso 3: Al cerrar app (closeEvent) estando fuera de (0, 0) -> envía secuencia de aparcado automático
        sent.clear()
        connected_state[0] = True
        win._update_tool_position(15.0, 10.0, sync_target=True)
        win.close()
        self.assertEqual(sent[:4], ["M05", "G90", "G00 X0.00 Y0.00", "M18"])
        self.assertAlmostEqual(win.machine_x, 0.0)
        self.assertAlmostEqual(win.machine_y, 0.0)

    def test_25_realtime_pause_resume_mid_line_and_between_lines(self):
        """Verifica pausa real ('@') y reanudación ('~' o M03+G04 P2.5), además de señales y firmware .ino."""
        win = MainWindow(config_path=self.test_cfg_path)
        events = []
        win.serial_mgr.is_connected = lambda: True
        win.serial_mgr.send_line = lambda line: (events.append(("LINE", line)) or True)
        win.serial_mgr.send_pause = lambda: (events.append(("RAW", "@")) or True)
        win.serial_mgr.send_resume = lambda: (events.append(("RAW", "~")) or True)

        # Escenario A: Pausa y reanudación a mitad de línea G01
        streamer = GCodeStreamerThread(
            win.serial_mgr, ["M03 S220", "G01 X30 Y30 F70"], spindle_pwm=220, spin_up_dwell=2.5
        )
        streamer._in_motion_wait = True
        streamer.pause()
        self.assertTrue(streamer._is_paused)
        self.assertTrue(streamer._paused_mid_line)
        self.assertIn(("RAW", "@"), events)

        streamer.resume()
        self.assertFalse(streamer._is_paused)
        self.assertIn(("RAW", "~"), events)

        # Escenario B: Pausa entre líneas -> Reanudar envía M03 + G04 P2.5 antes del siguiente G01
        events.clear()
        streamer._in_motion_wait = False
        streamer._active_spindle_pwm = 200
        streamer.pause()
        self.assertIn(("RAW", "@"), events)
        streamer.resume()
        sent_lines = [val for kind, val in events if kind == "LINE"]
        self.assertIn("M03 S200", sent_lines)
        self.assertIn("G04 P2.5", sent_lines)

        # Escenario C: Telemetría de pausa/reanudación en SerialManager -> MainWindow status bar
        win.serial_mgr.process_incoming_line("PAUSED")
        app.processEvents()
        self.assertIn("PAUSA", win.statusBar().currentMessage())

        win.serial_mgr.process_incoming_line("RESUMING_SPINDLE")
        app.processEvents()
        self.assertIn("2.5 s", win.statusBar().currentMessage())

        win.serial_mgr.process_incoming_line("RESUMED")
        app.processEvents()
        self.assertIn("reanudado", win.statusBar().currentMessage().lower())

        # Verificar integridad del firmware Arduino Nano (.ino)
        ino_path = os.path.join("cnc_fresado_controller", "cnc_fresado_controller.ino")
        with open(ino_path, "r", encoding="utf-8") as f:
            ino_src = f.read()
        self.assertEqual(ino_src.count("{"), ino_src.count("}"))
        for token in ("8000L", "spindle_pwm_actual", "spindle_pwm_pausa", "en_pausa", "PAUSED", "RESUMING_SPINDLE", "RESUMED", "2500UL"):
            self.assertIn(token, ino_src)

        win.close()

    def test_26_editable_orange_zone_live_rescaling_and_hard_clamp(self):
        """
        Verifica Zona Naranja editable (Margen >= 0.0, Ancho Zona y Alto Zona):
        1. Al bajar Margen a 1.0 mm o agrandar Ancho/Alto Zona, el rectángulo naranja crece
           y el logo generado aumenta proporcionalmente de tamaño.
        2. Intentar superar x_max_mm / y_max_mm queda estrictamente recortado a los límites
           físicos y ninguna coordenada del G-code sale de [0.0, x_max_mm] × [0.0, y_max_mm].
        """
        win = MainWindow(config_path=self.test_cfg_path)
        canvas = np.full((240, 240, 3), 255, dtype=np.uint8)
        cv2.rectangle(canvas, (40, 40), (200, 200), (0, 0, 0), thickness=6)
        win.current_pil_img = Image.fromarray(canvas)

        # Estado inicial: margen 5.0 mm -> zona naranja 40 x 50 mm en mesa 50 x 60 mm
        win.spin_safety_margin.setValue(5.0)
        win._generate_gcode_action()
        initial_w = win._last_scaling_result.design_width_mm
        sx0, sy0 = win.curve_safe_margin.getData()
        self.assertAlmostEqual(float(np.max(sx0) - np.min(sx0)), 40.0, places=1)
        self.assertAlmostEqual(float(np.max(sy0) - np.min(sy0)), 50.0, places=1)

        # Bajar margen a 1.0 mm -> zona naranja 48 x 58 mm y logo más grande
        win.spin_safety_margin.setValue(1.0)
        win._on_zone_preview_debounce()
        sx1, sy1 = win.curve_safe_margin.getData()
        self.assertAlmostEqual(float(np.max(sx1) - np.min(sx1)), 48.0, places=1)
        self.assertAlmostEqual(float(np.max(sy1) - np.min(sy1)), 58.0, places=1)
        self.assertAlmostEqual(win.spin_zone_w.value(), 48.0, places=1)
        self.assertAlmostEqual(win.spin_zone_h.value(), 58.0, places=1)
        bigger_w = win._last_scaling_result.design_width_mm
        self.assertGreater(bigger_w, initial_w + 5.0)
        self.assertIn("Zona naranja: 48.0 × 58.0 mm", win.lbl_gcode_summary.text())

        # Editar directamente Ancho Zona y Alto Zona intentando exceder límites físicos (999 mm)
        win.spin_zone_w.setValue(999.0)
        win.spin_zone_h.setValue(999.0)
        self.assertAlmostEqual(win.spin_zone_w.value(), 50.0, places=2)
        self.assertAlmostEqual(win.spin_zone_h.value(), 60.0, places=2)
        win._on_zone_preview_debounce()
        win._generate_gcode_action()

        ok_limits, violations = validate_gcode_within_limits(win.generated_gcode, 50.0, 60.0)
        self.assertTrue(ok_limits, f"Coordenadas fuera de límites físicos: {violations}")

        # Verificar persistencia en config.json
        reloaded = ConfigManager(self.test_cfg_path).config
        self.assertAlmostEqual(reloaded.safe_zone_width_mm, 50.0, places=1)
        self.assertAlmostEqual(reloaded.safe_zone_height_mm, 60.0, places=1)
        self.assertAlmostEqual(reloaded.safety_margin_mm, 0.0, places=1)
        win.close()

    def test_27_vector_rotation_autoscale_auto_max_and_strict_limits(self):
        """
        Verifica rotación vectorial 0..360°, Auto-Máx y límites inviolables:
        1. Figura alargada (rectángulo horizontal 3:1) en zona naranja 46x56 mm logra escala
           estrictamente mayor a 90° y con find_best_rotation_angle que a 0°.
        2. Para ángulos 0°, 37°, 45°, 90°, 135° y 270°, todas las coordenadas G-code quedan
           estrictamente dentro de la Zona Naranja y [0..x_max] × [0..y_max], sin Z y en 1 sola pasada.
        3. Botón Auto-Máx en MainWindow actualiza rotación, resumen y persiste rotation_deg en config.json.
        """
        canvas = np.full((240, 300, 3), 255, dtype=np.uint8)
        cv2.rectangle(canvas, (30, 85), (270, 155), (0, 0, 0), -1)  # ~240 x 70 px (>3:1)
        pil_bar = Image.fromarray(canvas)

        x_max, y_max, zw, zh = 50.0, 60.0, 46.0, 56.0
        ox0, ox1 = (x_max - zw) / 2.0, (x_max + zw) / 2.0   # 2.0 .. 48.0
        oy0, oy1 = (y_max - zh) / 2.0, (y_max + zh) / 2.0   # 2.0 .. 58.0

        params = EdgeDetectionParams(mode="contour", approx_tol_mm=0.25)
        res_0 = extract_and_autoscale_image(
            pil_bar, params, x_max_mm=x_max, y_max_mm=y_max, zone_width_mm=zw, zone_height_mm=zh, rotation_deg=0.0
        )
        res_90 = extract_and_autoscale_image(
            pil_bar, params, x_max_mm=x_max, y_max_mm=y_max, zone_width_mm=zw, zone_height_mm=zh, rotation_deg=90.0
        )
        best_deg, _ = find_best_rotation_angle(res_0.contours_mm, zw, zh)
        res_best = extract_and_autoscale_image(
            pil_bar, params, x_max_mm=x_max, y_max_mm=y_max, zone_width_mm=zw, zone_height_mm=zh, rotation_deg=best_deg
        )

        self.assertGreater(res_90.scale_factor, res_0.scale_factor * 1.15)
        self.assertGreater(res_best.scale_factor, res_0.scale_factor * 1.15)

        re_x = re.compile(r'X([-+]?[0-9]*\.?[0-9]+)')
        re_y = re.compile(r'Y([-+]?[0-9]*\.?[0-9]+)')

        for ang in (0.0, 37.0, 45.0, 90.0, 135.0, 270.0):
            res = extract_and_autoscale_image(
                pil_bar, params, x_max_mm=x_max, y_max_mm=y_max,
                zone_width_mm=zw, zone_height_mm=zh, rotation_deg=ang
            )
            self.assertEqual(len(res.contours_mm), 1)
            gen = GCodeGenerator(GCodeConfig(
                feedrate=70.0, spindle_pwm=220,
                safe_bounds_mm=(ox0, ox1, oy0, oy1),
                machine_limits_mm=(x_max, y_max),
            ))
            gcode, _ = gen.generate_vector_gcode(res.contours_mm, apply_origin_offset=False)
            g01_lines = [ln for ln in gcode if ln.strip().startswith("G01 ")]
            self.assertEqual(len(g01_lines), 4, f"Ángulo {ang}° debía generar 4 G01 en 1 pasada, dio {len(g01_lines)}")

            for ln in gcode:
                if ln.startswith(";"):
                    continue
                cmd = ln.split(";")[0].strip().upper()
                self.assertNotIn("Z", cmd)
                mx = re_x.search(cmd)
                my = re_y.search(cmd)
                if mx:
                    xv = float(mx.group(1))
                    self.assertGreaterEqual(xv, ox0 - 1e-2)
                    self.assertLessEqual(xv, ox1 + 1e-2)
                if my:
                    yv = float(my.group(1))
                    self.assertGreaterEqual(yv, oy0 - 1e-2)
                    self.assertLessEqual(yv, oy1 + 1e-2)

        # Integración en MainWindow: botón Auto-Máx + resumen + persistencia
        win = MainWindow(config_path=self.test_cfg_path)
        win.current_pil_img = pil_bar
        win.spin_zone_w.setValue(zw)
        win.spin_zone_h.setValue(zh)
        applied_deg = win._auto_maximize_rotation()
        self.assertGreater(applied_deg, 0.0)
        self.assertAlmostEqual(win.spin_rotation.value(), applied_deg, places=1)
        self.assertIn("Rotación:", win.lbl_gcode_summary.text())
        self.assertAlmostEqual(ConfigManager(self.test_cfg_path).config.rotation_deg, applied_deg, places=1)
        win.close()


if __name__ == "__main__":
    unittest.main()
