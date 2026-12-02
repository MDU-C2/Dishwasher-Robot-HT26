import os
import re
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtCore import QEvent, QPointF, QSettings, Qt
from PySide6.QtGui import QMouseEvent
from PySide6.QtWidgets import QApplication, QCheckBox, QPushButton

from robot_control.config import (
    DEFAULT_OPT_MIN_TRUST_PCT,
    DEFAULT_OPTICAL_CREEP_COUNTS,
    DEFAULT_OPTICAL_DIVISOR,
    DEFAULT_OPTICAL_MOTION_THRESHOLD,
    DEFAULT_OPTICAL_SMOOTHING_PCT,
    DEFAULT_OPTICAL_SQUAL_THRESHOLD,
    DEFAULT_OPTICAL_WINDOW_SAMPLES,
    MAX_OPT_MIN_TRUST_PCT,
    MIN_OPT_MIN_TRUST_PCT,
    WRIST_JOYSTICK_CHANNELS,
)
from robot_control.window import MainWindow
from robot_control.wrist_pad import WristJoystickWidget

_APP = QApplication.instance() or QApplication([])


def _mouse_event(
    event_type: QEvent.Type,
    pos: QPointF,
    button: Qt.MouseButton = Qt.MouseButton.LeftButton,
    buttons: Qt.MouseButton = Qt.MouseButton.LeftButton,
) -> QMouseEvent:
    return QMouseEvent(
        event_type,
        pos,
        pos,
        button,
        buttons,
        Qt.KeyboardModifier.NoModifier,
    )


class WristJoystickWidgetTests(unittest.TestCase):
    def setUp(self):
        self.pad = WristJoystickWidget()
        self.pad.resize(136, 136)

    def test_config_defaults_and_channels(self):
        self.assertEqual(WRIST_JOYSTICK_CHANNELS, (0, 1))
        self.assertEqual(DEFAULT_OPTICAL_MOTION_THRESHOLD, 3)
        self.assertEqual(DEFAULT_OPTICAL_SQUAL_THRESHOLD, 0)

    def test_default_corners_center_and_clamping(self):
        area = self.pad.pad_rect()
        cx, cy = area.center().x(), area.center().y()

        self.assertEqual(self.pad.pos_to_angles(cx, cy), (90, 90))
        self.assertEqual(self.pad.pos_to_angles(area.left(), area.top()), (0, 180))
        self.assertEqual(self.pad.pos_to_angles(area.right(), area.top()), (180, 180))
        self.assertEqual(self.pad.pos_to_angles(area.left(), area.bottom()), (0, 0))
        self.assertEqual(self.pad.pos_to_angles(area.right(), area.bottom()), (180, 0))

        # Out-of-bounds points clamp to pad bounds
        self.assertEqual(self.pad.pos_to_angles(-100.0, -50.0), (0, 180))
        self.assertEqual(self.pad.pos_to_angles(500.0, 500.0), (180, 0))

        # Round-trip angles_to_pos -> pos_to_angles
        for ch0, ch1 in ((0, 180), (180, 0), (90, 90), (45, 135), (135, 45)):
            self.pad.set_angles_silent(ch0, ch1)
            pos = self.pad.angles_to_pos()
            self.assertEqual(self.pad.pos_to_angles(pos.x(), pos.y()), (ch0, ch1))

    def test_invert_x_and_invert_y(self):
        area = self.pad.pad_rect()
        cx, cy = area.center().x(), area.center().y()

        self.pad.set_axis_options(invert_x=True, invert_y=False, swap_axes=False)
        self.assertEqual(self.pad.pos_to_angles(area.left(), cy), (180, 90))
        self.assertEqual(self.pad.pos_to_angles(area.right(), cy), (0, 90))
        self.assertEqual(self.pad.pos_to_angles(area.left(), area.top()), (180, 180))
        self.pad.set_angles_silent(180, 45)
        pos = self.pad.angles_to_pos()
        self.assertEqual(self.pad.pos_to_angles(pos.x(), pos.y()), (180, 45))

        self.pad.set_axis_options(invert_x=False, invert_y=True, swap_axes=False)
        self.assertEqual(self.pad.pos_to_angles(cx, area.top()), (90, 0))
        self.assertEqual(self.pad.pos_to_angles(cx, area.bottom()), (90, 180))
        self.assertEqual(self.pad.pos_to_angles(area.right(), area.bottom()), (180, 180))
        self.pad.set_angles_silent(30, 150)
        pos = self.pad.angles_to_pos()
        self.assertEqual(self.pad.pos_to_angles(pos.x(), pos.y()), (30, 150))

    def test_swap_axes_and_combined_inversions(self):
        area = self.pad.pad_rect()
        cx, cy = area.center().x(), area.center().y()

        self.pad.set_axis_options(invert_x=False, invert_y=False, swap_axes=True)
        # X drives Ch 1, Y drives Ch 0
        self.assertEqual(self.pad.pos_to_angles(area.right(), cy), (90, 180))
        self.assertEqual(self.pad.pos_to_angles(cx, area.top()), (180, 90))
        self.assertEqual(self.pad.pos_to_angles(area.left(), area.top()), (180, 0))
        self.assertEqual(self.pad.pos_to_angles(area.right(), area.bottom()), (0, 180))

        self.pad.set_angles_silent(25, 160)
        pos = self.pad.angles_to_pos()
        self.assertEqual(self.pad.pos_to_angles(pos.x(), pos.y()), (25, 160))

        # Combine swap_axes with invert_x and invert_y
        self.pad.set_axis_options(invert_x=True, invert_y=True, swap_axes=True)
        self.assertEqual(self.pad.pos_to_angles(area.left(), area.top()), (0, 180))
        self.assertEqual(self.pad.pos_to_angles(area.right(), area.bottom()), (180, 0))

    def test_mouse_drag_holds_position_on_release(self):
        area = self.pad.pad_rect()
        emitted: list[tuple[int, int]] = []
        self.pad.angles_changed.connect(lambda a, b: emitted.append((a, b)))

        QApplication.sendEvent(
            self.pad,
            _mouse_event(QEvent.Type.MouseButtonPress, QPointF(area.right(), area.top())),
        )
        self.assertEqual(self.pad.angles(), (180, 180))
        self.assertEqual(emitted[-1], (180, 180))

        quarter_pt = QPointF(
            area.left() + 0.25 * area.width(),
            area.top() + 0.75 * area.height(),
        )
        QApplication.sendEvent(
            self.pad,
            _mouse_event(
                QEvent.Type.MouseMove,
                quarter_pt,
                button=Qt.MouseButton.NoButton,
                buttons=Qt.MouseButton.LeftButton,
            ),
        )
        self.assertEqual(self.pad.angles(), (45, 45))
        self.assertEqual(emitted[-1], (45, 45))

        count_before_release = len(emitted)
        QApplication.sendEvent(
            self.pad,
            _mouse_event(
                QEvent.Type.MouseButtonRelease,
                quarter_pt,
                button=Qt.MouseButton.LeftButton,
                buttons=Qt.MouseButton.NoButton,
            ),
        )
        # Release must hold exact position and not snap back to 90, 90
        self.assertEqual(self.pad.angles(), (45, 45))
        self.assertEqual(len(emitted), count_before_release)

    def test_double_click_and_center_reset_to_90(self):
        area = self.pad.pad_rect()
        emitted: list[tuple[int, int]] = []
        self.pad.angles_changed.connect(lambda a, b: emitted.append((a, b)))

        self.pad.set_angles_silent(15, 165)
        self.assertEqual(emitted, [])

        QApplication.sendEvent(
            self.pad,
            _mouse_event(QEvent.Type.MouseButtonDblClick, area.topLeft()),
        )
        self.assertEqual(self.pad.angles(), (90, 90))
        self.assertEqual(emitted[-1], (90, 90))

        self.pad.set_channel_angle_silent(0, 140)
        self.pad.set_channel_angle_silent(1, 20)
        self.pad.set_channel_angle_silent(2, 55)  # ignored non-wrist channel
        self.assertEqual(self.pad.angles(), (140, 20))

        self.pad.center()
        self.assertEqual(self.pad.angles(), (90, 90))
        self.assertEqual(emitted[-1], (90, 90))


class MainWindowFingerDriveLabelTests(unittest.TestCase):
    def test_live_finger_drive_and_invert_indicators(self):
        ini_path = "/tmp/test_f3_drive_labels.ini"
        if os.path.exists(ini_path):
            os.remove(ini_path)
        settings = QSettings(ini_path, QSettings.Format.IniFormat)
        w = MainWindow(settings=settings)
        try:
            w.resize(1280, 900)
            w.show()
            _APP.processEvents()

            self.assertEqual(w.simple_fsr_name_labels[7].text(), "Finger 3")

            w._received("ACK,7,70")
            self.assertEqual(w.simple_fsr_name_labels[7].text(), "Finger 3 ▼")

            w._received("ACK,7,110")
            self.assertEqual(w.simple_fsr_name_labels[7].text(), "Finger 3 ▲")

            w._received("ACK,7,90")
            self.assertEqual(w.simple_fsr_name_labels[7].text(), "Finger 3")

            w.fsr_invert_boxes[7].setChecked(True)
            w._apply_fsr_calibration(7)
            self.assertEqual(w.simple_fsr_name_labels[7].text(), "Finger 3 ↺")

            w._received("ACK,7,70")
            self.assertEqual(w.simple_fsr_name_labels[7].text(), "Finger 3 ▲")
            _APP.processEvents()
            self.assertGreaterEqual(
                w.simple_fsr_name_labels[7].width(),
                w.simple_fsr_name_labels[7].minimumSizeHint().width(),
            )

            w._received("GRIPSTATE,STOPPED")
            self.assertEqual(w.simple_fsr_name_labels[7].text(), "Finger 3 ↺")

            self.assertEqual(w.tabs.widget(0).verticalScrollBar().maximum(), 0)
        finally:
            w.send_timer.stop()
            w.heartbeat_timer.stop()
            w.close()
            w.deleteLater()
            _APP.processEvents()
            if os.path.exists(ini_path):
                os.remove(ini_path)


class MainWindowOpticalTrustTests(unittest.TestCase):
    # These tests exercise the optional FSR-fusion path (Min Trust < 100% and LiDAR slip on),
    # which is no longer the default (defaults are optical-only slip).
    FUSION_MIN_TRUST_PCT = 40

    def _create_window(
        self, ini_name: str, seed_fusion: bool = True
    ) -> tuple[MainWindow, str]:
        ini_path = f"/tmp/{ini_name}"
        if os.path.exists(ini_path):
            os.remove(ini_path)
        settings = QSettings(ini_path, QSettings.Format.IniFormat)
        if seed_fusion:
            settings.setValue("loop/opt_min_trust_pct_v2", self.FUSION_MIN_TRUST_PCT)
            settings.setValue("loop/lidar_slip_enabled_v2", True)
            settings.sync()
        window = MainWindow(settings=settings)
        window.resize(1280, 900)
        window.show()
        _APP.processEvents()
        return window, ini_path

    @staticmethod
    def _cleanup_window(window: MainWindow, ini_path: str) -> None:
        window.send_timer.stop()
        window.heartbeat_timer.stop()
        window.close()
        window.deleteLater()
        _APP.processEvents()
        if os.path.exists(ini_path):
            os.remove(ini_path)

    @staticmethod
    def _set_target_and_range(window: MainWindow, target: int, range_adc: int) -> None:
        window.simple_target_range_spin.setValue(range_adc)
        for ch in (5, 6, 7):
            window.fsr_contact_spins[ch].setValue(target)
            window._apply_fsr_calibration(ch)

    def test_slip_five_and_four_field_telemetry(self):
        w, ini_path = self._create_window("test_opt_trust_slip.ini")
        try:
            self.assertEqual(w.simple_opt_trust_label.text(), "Opt Trust: 100%")
            self.assertEqual(w.adv_opt_trust_label.text(), "Opt Trust: 100%")

            self._set_target_and_range(w, target=50, range_adc=20)
            w._received("FSR,140,58,58,300,200,200,1,1,1")

            w._received("SLIP,45,2,1,0,38")
            self.assertEqual(w._firmware_opt_trust_pct, 38)
            self.assertEqual(w.simple_opt_trust_label.text(), "Opt Trust: 38%")
            self.assertEqual(w.adv_opt_trust_label.text(), "Opt Trust: 38%")
            self.assertIn("Evidence: 45%", w.simple_slip_label.text())
            self.assertIn("Zone: Palm (Optical)", w.simple_slip_label.text())
            self.assertIn("Opt: moving, LiDAR: still", w.simple_slip_label.text())
            self.assertEqual(w.adv_slip_label.text(), w.simple_slip_label.text())

            # 4-field SLIP falls back to local under-target trust:
            # Over-target FSR (140, 58, 58 vs 50) stays at 100%.
            w._received("SLIP,60,4,1,0")
            self.assertIsNone(w._firmware_opt_trust_pct)
            self.assertEqual(w._compute_fsr_optical_trust_pct(), 100)
            self.assertEqual(w.simple_opt_trust_label.text(), "Opt Trust: 100%")
            self.assertEqual(w.adv_opt_trust_label.text(), "Opt Trust: 100%")
            self.assertIn("Evidence: 60%", w.simple_slip_label.text())
            self.assertIn("Zone: Palm (Optical)", w.simple_slip_label.text())
            self.assertIn("Opt: moving, LiDAR: still", w.simple_slip_label.text())
            self.assertEqual(w.adv_slip_label.text(), w.simple_slip_label.text())

            # Under-target FSR (5 vs 50) lowers local fallback trust below 100%.
            w._received("FSR,5,50,50,100,200,200,1,1,1")
            w._received("SLIP,60,4,1,0")
            expected_local = w._compute_fsr_optical_trust_pct()
            self.assertGreaterEqual(expected_local, 40)
            self.assertLessEqual(expected_local, 65)
            self.assertEqual(w.simple_opt_trust_label.text(), f"Opt Trust: {expected_local}%")
            self.assertEqual(w.adv_opt_trust_label.text(), f"Opt Trust: {expected_local}%")

            # 2-field SLIP boost event updates banner and force boost readout
            w._received("SLIP,OPT,45")
            self.assertEqual(w._slip_force_boost, 45)
            self.assertEqual(w.simple_boost_label.text(), "Boost: +45")
            self.assertIn("Force Boost: +45 ADC", w.simple_ctrl_banner.text())
            self.assertIn("SLIP (OPT)!", w.simple_ctrl_banner.text())
            self.assertIn("SLIP DETECTED (OPT)", w.grip_master_status.text())

            # 5-field and 4-field ACKSLIPCAL handling
            w._received("ACKSLIPCAL,1,5,1000,0,65")
            self.assertEqual(w._applied_opt_min_trust_pct, 65)
            self.assertIn("Min Opt Trust 65%", w.lidar_cal_note.text())
            w._received("ACKSLIPCAL,0,3,600,1")
            self.assertEqual(w._applied_slip_evidence_mode, 0)
            self.assertEqual(w._applied_opt_min_trust_pct, 65)

            w._received("SLIP,45,2,1,0,38")
            self.assertEqual(w.simple_opt_trust_label.text(), "Opt Trust: 38%")
            w._worker_finished()
            self.assertIsNone(w._firmware_opt_trust_pct)
            self.assertEqual(w._opt_trust_pct, 100)
            self.assertEqual(w.simple_opt_trust_label.text(), "Opt Trust: 100%")
            self.assertEqual(w.adv_opt_trust_label.text(), "Opt Trust: 100%")
        finally:
            self._cleanup_window(w, ini_path)

    def test_fsr_proximity_optical_trust_calculation(self):
        w, ini_path = self._create_window("test_opt_trust_proximity.ini")
        try:
            self._set_target_and_range(w, target=50, range_adc=20)
            self.assertEqual(w._applied_opt_min_trust_pct, self.FUSION_MIN_TRUST_PCT)

            # At or above target FSR stays at 100% trust (under-target-only rule)
            w._received("FSR,140,58,58,300,200,200,1,1,1")
            over_trust = w._compute_fsr_optical_trust_pct()
            self.assertEqual(over_trust, 100)
            self.assertEqual(w.simple_opt_trust_label.text(), "Opt Trust: 100%")
            self.assertEqual(w.adv_opt_trust_label.text(), "Opt Trust: 100%")

            # Slightly under target inside tolerance gently tapers (<100%, >=90%)
            w._received("FSR,40,50,50,180,200,200,1,1,1")
            near_under_trust = w._compute_fsr_optical_trust_pct()
            self.assertGreaterEqual(near_under_trust, 90)
            self.assertLess(near_under_trust, 100)

            # Well under target (5 / 50 with Range ±20, Min Trust = 40%) lowers trust
            w._received("FSR,5,50,50,100,200,200,1,1,1")
            under_trust = w._compute_fsr_optical_trust_pct()
            self.assertGreaterEqual(under_trust, 40)
            self.assertLessEqual(under_trust, 65)
            self.assertEqual(w.simple_opt_trust_label.text(), f"Opt Trust: {under_trust}%")
            self.assertEqual(w.adv_opt_trust_label.text(), f"Opt Trust: {under_trust}%")

            # Faulted/disabled FSRs are skipped when estimating optical trust
            w._received("FSR,5,58,58,100,200,200,4,1,1")
            self.assertEqual(w._compute_fsr_optical_trust_pct(), 100)

            # Setting Min Trust = 100% keeps trust at 100% even under target
            w._received("FSR,5,50,50,100,200,200,1,1,1")
            w.opt_min_trust_spin.setValue(MAX_OPT_MIN_TRUST_PCT)
            w._apply_optical_calibration()
            self.assertEqual(w._compute_fsr_optical_trust_pct(), 100)
            self.assertEqual(w.simple_opt_trust_label.text(), "Opt Trust: 100%")
            self.assertEqual(w.adv_opt_trust_label.text(), "Opt Trust: 100%")
        finally:
            self._cleanup_window(w, ini_path)

    def test_opt_min_trust_spin_sync_reset_and_persistence(self):
        ini_name = "test_opt_min_trust_sync.ini"
        w, ini_path = self._create_window(ini_name, seed_fusion=False)
        try:
            self.assertEqual(w.opt_min_trust_spin.minimum(), MIN_OPT_MIN_TRUST_PCT)
            self.assertEqual(w.opt_min_trust_spin.maximum(), MAX_OPT_MIN_TRUST_PCT)
            self.assertEqual(w.opt_min_trust_spin.value(), DEFAULT_OPT_MIN_TRUST_PCT)
            # Min Trust now lives only on the Optical card
            self.assertFalse(hasattr(w, "loop_opt_min_trust_spin"))

            # Optical reset restores the default
            w.opt_min_trust_spin.setValue(25)
            w._reset_optical_defaults()
            self.assertEqual(w.opt_min_trust_spin.value(), DEFAULT_OPT_MIN_TRUST_PCT)

            # Applying via Optical card persists across MainWindow reload
            w.opt_min_trust_spin.setValue(75)
            w._apply_optical_calibration()
            self.assertIn("Min Opt Trust 75%", w.opt_cal_note.text())
        finally:
            w.send_timer.stop()
            w.heartbeat_timer.stop()
            w.close()
            w.deleteLater()
            _APP.processEvents()

        reloaded_settings = QSettings(ini_path, QSettings.Format.IniFormat)
        w2 = MainWindow(settings=reloaded_settings)
        try:
            w2.resize(1280, 900)
            w2.show()
            _APP.processEvents()
            self.assertEqual(w2._applied_opt_min_trust_pct, 75)
            self.assertEqual(w2.opt_min_trust_spin.value(), 75)
        finally:
            self._cleanup_window(w2, ini_path)

    def test_tab0_layout_zero_scroll_and_no_unescaped_mnemonics(self):
        w, ini_path = self._create_window("test_opt_trust_layout.ini")
        try:
            w._received("SLIP,100,3,1,1,92")
            _APP.processEvents()

            self.assertEqual(w.tabs.widget(0).verticalScrollBar().maximum(), 0)
            self.assertGreaterEqual(
                w.simple_opt_trust_label.width(),
                w.simple_opt_trust_label.minimumSizeHint().width(),
            )
            self.assertGreaterEqual(
                w.simple_slip_badge.width(),
                w.simple_slip_badge.minimumSizeHint().width(),
            )

            # Switch to Tab 1 and verify optical + Min Trust spinboxes do not clip horizontally
            w.tabs.setCurrentIndex(1)
            _APP.processEvents()
            for spin in (
                w.opt_motion_spin,
                w.opt_window_spin,
                w.opt_divisor_spin,
                w.opt_smoothing_spin,
                w.opt_squal_spin,
                w.opt_min_trust_spin,
                w.loop_boost_spin,
                w.loop_max_boost_spin,
                w.loop_decay_step_spin,
                w.loop_decay_interval_spin,
                w.loop_decay_delay_spin,
                w.loop_fast_mult_spin,
                w.loop_repeat_bonus_spin,
                w.loop_relock_move_spin,
                w.loop_arm_pause_spin,
            ):
                self.assertGreaterEqual(
                    spin.width(),
                    spin.minimumSizeHint().width(),
                )

            for cls in (QCheckBox, QPushButton):
                for widget in w.findChildren(cls):
                    stripped = re.sub(r"&&", "", widget.text())
                    self.assertNotIn(
                        "&",
                        stripped,
                        f"Unescaped mnemonic '&' found in {type(widget).__name__}: {widget.text()!r}",
                    )
        finally:
            self._cleanup_window(w, ini_path)

    def test_stop_autolock_reset_and_creep_ack(self):
        w, ini_path = self._create_window("test_autolock_creep.ini", seed_fusion=False)
        try:
            # Optical-only slip defaults
            self.assertEqual(w.opt_min_trust_spin.value(), 100)
            self.assertFalse(w.lidar_slip_checkbox.isChecked())
            self.assertEqual(w.opt_creep_spin.value(), DEFAULT_OPTICAL_CREEP_COUNTS)

            # STOP latches auto-grip lock until RESET
            self.assertFalse(w.reset_lock_btn.isEnabled())
            w._received("GRIPSTATE,STOPPED")
            w._received("AUTOLOCK,1")
            self.assertTrue(w._auto_grip_locked)
            self.assertTrue(w.reset_lock_btn.isEnabled())
            self.assertIn("AUTO-GRIP LOCKED", w.grip_master_status.text())
            w._received("AUTOLOCK,0")
            self.assertFalse(w._auto_grip_locked)
            self.assertFalse(w.reset_lock_btn.isEnabled())

            # Reset sends RESET and tares the FSRs in the same click
            class _FakeWorker:
                def __init__(self):
                    self.sent = []

                def send(self, line):
                    self.sent.append(line)

            fake = _FakeWorker()
            prev_worker, prev_ready = w.worker, w.arduino_ready
            w.worker, w.arduino_ready = fake, True
            try:
                w._reset_auto_grip_lock()
            finally:
                w.worker, w.arduino_ready = prev_worker, prev_ready
            self.assertEqual(fake.sent, ["GRIP,RESET\n", "FSRTARE\n"])

            # 6-field ACKOPTCAL carries creep threshold
            w._received("ACKOPTCAL,3,0,8,4,75,150")
            self.assertEqual(w._applied_opt_creep_counts, 150)
            self.assertIn("Creep ≥ 150 cnt", w.opt_cal_note.text())
            self.assertEqual(w.tabs.widget(0).verticalScrollBar().maximum(), 0)

            # Step-wise slip boost settings
            self.assertEqual(w.loop_boost_spin.minimum(), 5)
            w._received("ACKBOOSTCAL,800,200")
            self.assertIn("every ≥ 800 ms", w.lidar_cal_note.text())
            self.assertIn("max +200 ADC", w.lidar_cal_note.text())
            w.loop_boost_interval_spin.setValue(900)
            w.loop_max_boost_spin.setValue(150)
            w._apply_loop_calibration()
            self.assertEqual(w.settings.value("loop/boost_interval_ms", type=int), 900)
            self.assertEqual(w.settings.value("loop/max_total_boost", type=int), 150)
            w._reset_loop_defaults()
            self.assertEqual(w.loop_max_boost_spin.value(), 0)
            self.assertEqual(w.loop_decay_step_spin.value(), 20)

            # Boost decay settings: ACK + live decay telemetry
            w._received("ACKBOOSTCAL,550,0,20,1000,2000")
            self.assertIn("Decrease −20 ADC every 1000 ms after 2000 ms", w.lidar_cal_note.text())
            w._received("BOOSTDECAY,60")
            self.assertEqual(w._slip_force_boost, 60)
            self.assertEqual(w.simple_boost_label.text(), "Boost: +60")
            self.assertIn(
                "BOOSTCAL,550,0,20,1000,8000", w._slip_boost_command()
            )

            # Fast-slip multiplier + repeat bonus
            self.assertEqual(w.loop_fast_mult_spin.value(), 3)
            self.assertEqual(w.loop_repeat_bonus_spin.value(), 50)
            self.assertIn(",3,50,", w._slip_boost_command())
            w._received("ACKBOOSTCAL,550,0,20,1000,2000,4,100")
            self.assertIn("Fast slip up to 4×", w.lidar_cal_note.text())
            self.assertIn("repeat +100%", w.lidar_cal_note.text())
            w._received("ACKBOOSTCAL,550,0,20,1000,2000,1,0")
            self.assertIn("Fast slip off", w.lidar_cal_note.text())

            # Found-force lock (stops decrease after slip until wrist moves)
            self.assertEqual(w.loop_relock_move_spin.value(), 10)
            self.assertIn(",3,50,10,", w._slip_boost_command())
            w._received("ACKBOOSTCAL,550,0,20,1000,8000,3,50,15")
            self.assertIn("until wrist moves 15°", w.lidar_cal_note.text())
            w._received("DECAYLOCK,1")
            self.assertTrue(w._decay_locked)
            self.assertIn("(locked)", w.simple_boost_label.text())
            w._received("DECAYLOCK,0")
            self.assertNotIn("(locked)", w.simple_boost_label.text())

            # Pause wrist/arm on slip while moving
            self.assertEqual(w.loop_arm_pause_spin.value(), 400)
            self.assertTrue(w._slip_boost_command().endswith(",10,400\n"))
            w._received("ACKBOOSTCAL,550,0,20,1000,8000,3,50,10,600")
            self.assertIn("resumes after 600 ms", w.lidar_cal_note.text())
            w._received("ARMPAUSE,1")
            self.assertTrue(w._arm_paused_by_slip)
            self.assertIn("Wrist/arm paused", w.grip_master_status.text())
            w._received("ARMPAUSE,0")
            self.assertFalse(w._arm_paused_by_slip)
            self.assertIn("resumed", w.grip_master_status.text())

            # Removed no-op evidence controls are gone
            for attr in ("loop_slip_confirm_spin", "slip_evidence_mode_combo",
                         "loop_slip_hits_spin", "loop_slip_window_spin"):
                self.assertFalse(hasattr(w, attr), attr)
        finally:
            self._cleanup_window(w, ini_path)

    def test_optical_filter_controls_squal_and_persistence(self):
        ini_name = "test_opt_filter_controls.ini"
        w, ini_path = self._create_window(ini_name)
        try:
            self.assertEqual(w.opt_window_spin.value(), DEFAULT_OPTICAL_WINDOW_SAMPLES)
            self.assertEqual(w.opt_divisor_spin.value(), DEFAULT_OPTICAL_DIVISOR)
            self.assertEqual(w.opt_smoothing_spin.value(), DEFAULT_OPTICAL_SMOOTHING_PCT)

            # 7-field OPT shows live SQUAL while 6-field OPT remains backward compatible
            w._received("OPT,2,-1,5,120,40,1,68")
            self.assertEqual(w._last_opt_squal, 68)
            self.assertIn("SQUAL: 68", w.opt_value_label.text())
            self.assertIn("SQUAL 68", w.opt_cal_note.text())

            w._received("OPT,1,0,2,10,0,0")
            self.assertIsNone(w._last_opt_squal)
            self.assertNotIn("SQUAL:", w.opt_value_label.text())

            # 5-field and 2-field ACKOPTCAL
            w._received("ACKOPTCAL,6,10,12,5,80")
            self.assertEqual(w._applied_opt_motion_thr, 6)
            self.assertEqual(w._applied_opt_squal_thr, 10)
            self.assertEqual(w._applied_opt_window, 12)
            self.assertEqual(w._applied_opt_divisor, 5)
            self.assertEqual(w._applied_opt_smoothing_pct, 80)
            self.assertIn("Win 12 smp", w.opt_cal_note.text())

            w._received("ACKOPTCAL,4,0")
            self.assertEqual(w._applied_opt_motion_thr, 4)
            self.assertEqual(w._applied_opt_window, 12)

            # Reset restores defaults
            w._reset_optical_defaults()
            self.assertEqual(w.opt_window_spin.value(), DEFAULT_OPTICAL_WINDOW_SAMPLES)
            self.assertEqual(w.opt_divisor_spin.value(), DEFAULT_OPTICAL_DIVISOR)
            self.assertEqual(w.opt_smoothing_spin.value(), DEFAULT_OPTICAL_SMOOTHING_PCT)

            # Apply custom values and persist across reload
            w.opt_motion_spin.setValue(5)
            w.opt_window_spin.setValue(14)
            w.opt_divisor_spin.setValue(6)
            w.opt_smoothing_spin.setValue(85)
            w._apply_optical_calibration()
            self.assertEqual(w._applied_opt_window, 14)
            self.assertEqual(w._applied_opt_divisor, 6)
            self.assertEqual(w._applied_opt_smoothing_pct, 85)
        finally:
            w.send_timer.stop()
            w.heartbeat_timer.stop()
            w.close()
            w.deleteLater()
            _APP.processEvents()

        reloaded_settings = QSettings(ini_path, QSettings.Format.IniFormat)
        w2 = MainWindow(settings=reloaded_settings)
        try:
            w2.resize(1280, 900)
            w2.show()
            _APP.processEvents()
            self.assertEqual(w2.opt_motion_spin.value(), 5)
            self.assertEqual(w2.opt_window_spin.value(), 14)
            self.assertEqual(w2.opt_divisor_spin.value(), 6)
            self.assertEqual(w2.opt_smoothing_spin.value(), 85)
            self.assertEqual(w2._applied_opt_window, 14)
            self.assertEqual(w2._applied_opt_divisor, 6)
            self.assertEqual(w2._applied_opt_smoothing_pct, 85)
        finally:
            self._cleanup_window(w2, ini_path)


if __name__ == "__main__":
    unittest.main()
