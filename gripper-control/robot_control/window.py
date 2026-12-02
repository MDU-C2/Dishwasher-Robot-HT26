"""PySide6 desktop controller for the dishwasher robot gripper."""

from __future__ import annotations

from collections import deque
import time

import serial.tools.list_ports
from PySide6.QtCore import QPointF, QSettings, QTimer, Qt
from PySide6.QtGui import QColor, QKeySequence, QPainter, QPainterPath, QPen, QShortcut
from PySide6.QtWidgets import (
    QAbstractSpinBox, QCheckBox, QComboBox, QDoubleSpinBox, QFrame, QGridLayout,
    QHBoxLayout, QLabel, QLineEdit, QMainWindow, QProgressBar, QPushButton,
    QScrollArea, QSlider, QSpinBox, QTabWidget, QVBoxLayout, QWidget,
)

from .config import (
    APP_TITLE, CALIBRATION_STEP_US, COMMAND_INTERVAL_MS, CONTINUOUS_SERVO_CHANNELS,
    DEFAULT_ACCELERATION_DEG_S2, DEFAULT_ANGLE, DEFAULT_CALIBRATION_US,
    DEFAULT_CONTINUOUS_CALIBRATION_US, DEFAULT_FORCE_HOLD_DEADBAND,
    DEFAULT_FSR_CONTACT_THRESHOLD, DEFAULT_FSR_GRIP_THRESHOLD,
    DEFAULT_FSR_MAX_THRESHOLD, DEFAULT_GRIP_TIMEOUT_MS, DEFAULT_LIDAR_DWELL_MS,
    DEFAULT_LIDAR_SLIP_VELOCITY_MM_S, DEFAULT_LIDAR_TRIGGER_MM,
    DEFAULT_MAX_SPEED_DEG_S, DEFAULT_OPTICAL_DIVISOR,
    DEFAULT_OPTICAL_CREEP_COUNTS, DEFAULT_OPTICAL_MOTION_THRESHOLD,
    DEFAULT_OPTICAL_SMOOTHING_PCT,
    DEFAULT_OPTICAL_SQUAL_THRESHOLD, DEFAULT_OPTICAL_WINDOW_SAMPLES,
    DEFAULT_OPT_MIN_TRUST_PCT,
    DEFAULT_PALM_ZONE_MAX_MM,
    DEFAULT_RELEASE_DURATION_MS,
    DEFAULT_SLIP_BOOST_INTERVAL_MS, DEFAULT_SLIP_BOOST_STEP, DEFAULT_SLIP_CONFIRM_MS,
    DEFAULT_SLIP_DECAY_DELAY_MS, DEFAULT_SLIP_DECAY_INTERVAL_MS, DEFAULT_SLIP_DECAY_STEP,
    DEFAULT_ARM_PAUSE_RESUME_MS, DEFAULT_DECAY_RELOCK_MOVE_DEG, DEFAULT_SLIP_MAX_TOTAL_BOOST, DEFAULT_SLIP_REPEAT_BONUS_PCT,
    DEFAULT_SLIP_SEVERITY_MAX_MULT,
    DEFAULT_SLIP_EVIDENCE_WINDOW_MS, DEFAULT_SLIP_REQUIRED_HITS,
    DEFAULT_SLIP_TIGHTEN_SPEED_PCT, FSR_PINS,
    FSR_STATE_LABELS, GRIP_CONTROLLER_LABELS, LIDAR_I2C_BUS, LIDAR_STATE_LABELS,
    MAX_ACCELERATION_DEG_S2, MAX_ANGLE, MAX_FORCE_HOLD_DEADBAND,
    MAX_FSR_THRESHOLD, MAX_GRIP_TIMEOUT_MS, MAX_LIDAR_DWELL_MS,
    MAX_LIDAR_SLIP_VELOCITY_MM_S, MAX_LIDAR_TRIGGER_MM, MAX_MAX_SPEED_DEG_S,
    MAX_OPTICAL_CREEP_COUNTS, MAX_OPTICAL_DIVISOR, MAX_OPTICAL_MOTION_THRESHOLD,
    MAX_OPTICAL_SMOOTHING_PCT,
    MAX_OPTICAL_SQUAL_THRESHOLD, MAX_OPTICAL_WINDOW_SAMPLES,
    MAX_OPT_MIN_TRUST_PCT,
    MAX_PALM_ZONE_MAX_MM, MAX_RELEASE_DURATION_MS, MAX_SLIP_BOOST_STEP,
    MAX_SLIP_BOOST_INTERVAL_MS, MAX_SLIP_MAX_TOTAL_BOOST,
    MAX_SLIP_DECAY_DELAY_MS, MAX_SLIP_DECAY_INTERVAL_MS, MAX_SLIP_DECAY_STEP,
    MAX_SLIP_REPEAT_BONUS_PCT, MAX_SLIP_SEVERITY_MAX_MULT, MAX_DECAY_RELOCK_MOVE_DEG,
    MAX_ARM_PAUSE_RESUME_MS,
    MAX_SLIP_TIGHTEN_SPEED_PCT,
    MIN_ACCELERATION_DEG_S2, MIN_ANGLE, MIN_FORCE_HOLD_DEADBAND,
    MIN_FSR_THRESHOLD, MIN_GRIP_TIMEOUT_MS, MIN_LIDAR_DWELL_MS,
    MIN_LIDAR_SLIP_VELOCITY_MM_S, MIN_LIDAR_TRIGGER_MM, MIN_MAX_SPEED_DEG_S,
    MIN_OPTICAL_CREEP_COUNTS, MIN_OPTICAL_DIVISOR, MIN_OPTICAL_MOTION_THRESHOLD,
    MIN_OPTICAL_SMOOTHING_PCT,
    MIN_OPTICAL_SQUAL_THRESHOLD, MIN_OPTICAL_WINDOW_SAMPLES,
    MIN_OPT_MIN_TRUST_PCT,
    MIN_PALM_ZONE_MAX_MM, MIN_RELEASE_DURATION_MS, MIN_SLIP_BOOST_STEP,
    MIN_SLIP_BOOST_INTERVAL_MS, MIN_SLIP_MAX_TOTAL_BOOST,
    MIN_SLIP_DECAY_DELAY_MS, MIN_SLIP_DECAY_INTERVAL_MS, MIN_SLIP_DECAY_STEP,
    MIN_SLIP_REPEAT_BONUS_PCT, MIN_SLIP_SEVERITY_MAX_MULT, MIN_DECAY_RELOCK_MOVE_DEG,
    MIN_ARM_PAUSE_RESUME_MS,
    MIN_SLIP_TIGHTEN_SPEED_PCT,
    OPTICAL_SPI_PINS, OPTICAL_STATE_LABELS, PULSE_MAX_ALLOWED_US,
    PULSE_MIN_ALLOWED_US, SERVO_CHANNELS, SLIP_EVIDENCE_MODES,
    SLIP_SENSOR_MODES, SLIP_STATE_LABELS,
    WRIST_JOYSTICK_CHANNELS,
)
from .calibration import ServoCalibration
from .protocol import (
    grip_command, parse_line, set_angle, set_auto_modes, set_calibration,
    set_fsr_calibration, set_fsr_guard, set_lidar_and_loop_config,
    set_motion_profile, set_optical_calibration, set_optical_led,
    set_slip_boost_config, set_slip_evidence_config, tare_fsr, zero_optical,
)
from .serial_worker import SerialWorker
from .servo_card import ServoCard
from .theme import TOKENS
from .wrist_pad import WristJoystickWidget


class DistanceHistoryWidget(QWidget):
    """Compact rolling LiDAR distance plot (~12 s at 10 Hz)."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.samples: deque[int] = deque(maxlen=120)
        self.setFixedHeight(56)
        self.setToolTip(
            "Recent VL53L4CD distance measurements (approximately 12 seconds of history)."
        )

    def add_sample(self, distance_mm: int) -> None:
        self.samples.append(distance_mm)
        self.update()

    def clear(self) -> None:
        self.samples.clear()
        self.update()

    def paintEvent(self, event) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.fillRect(self.rect(), QColor(TOKENS["paper_3"]))
        painter.setPen(QPen(QColor(TOKENS["rule"]), 1))
        painter.drawRect(self.rect().adjusted(0, 0, -1, -1))

        area = self.rect().adjusted(40, 6, -8, -14)
        if area.width() <= 1 or area.height() <= 1:
            painter.end()
            return

        for i in range(3):
            y = area.top() + (area.height() * i / 2.0)
            painter.drawLine(QPointF(area.left(), y), QPointF(area.right(), y))

        font = painter.font()
        font.setPointSize(9)
        painter.setFont(font)

        if len(self.samples) < 2:
            painter.setPen(QColor(TOKENS["muted"]))
            painter.drawText(
                self.rect(), Qt.AlignmentFlag.AlignCenter, "Waiting for distance samples"
            )
            painter.end()
            return

        low = min(self.samples)
        high = max(self.samples)
        if high - low < 50:
            low = max(0, low - 25)
            high = low + 50
        else:
            margin = max(10, int((high - low) * 0.08))
            low = max(0, low - margin)
            high += margin
        span = max(1, high - low)

        painter.setPen(QColor(TOKENS["muted"]))
        painter.drawText(4, area.top() + 8, f"{high}")
        painter.drawText(4, area.bottom() + 2, f"{low} mm")

        path = QPainterPath()
        count = len(self.samples)
        for index, value in enumerate(self.samples):
            x = area.left() + (area.width() * index / max(1, count - 1))
            y = area.bottom() - ((value - low) / span) * area.height()
            point = QPointF(x, y)
            if index == 0:
                path.moveTo(point)
            else:
                path.lineTo(point)
        painter.setPen(QPen(QColor(TOKENS["cool"]), 1.8))
        painter.drawPath(path)

        painter.setPen(QColor(TOKENS["muted"]))
        painter.drawText(
            self.rect().adjusted(40, 0, -6, -2),
            Qt.AlignmentFlag.AlignBottom | Qt.AlignmentFlag.AlignRight,
            "12s history -> now",
        )
        painter.end()


class MainWindow(QMainWindow):
    def __init__(self, settings: QSettings | None = None):
        super().__init__()
        self.setWindowTitle(APP_TITLE)
        self.resize(1280, 900)
        self.setMinimumSize(940, 680)
        self.worker: SerialWorker | None = None
        self.arduino_ready = False
        self.pending: dict[int, int] = {}
        self.cards: dict[int, ServoCard] = {}
        self._last_error = ""
        self._last_pong = 0.0
        self._reported_servo_count: int | None = None
        self.settings = settings if settings is not None else QSettings("MDU-C2", "Gripper Control")
        self.cal_inputs: dict[int, tuple[QSpinBox, QSpinBox, QSpinBox]] = {}
        self.motion_enabled_boxes: dict[int, QCheckBox] = {}
        self.motion_speed_spins: dict[int, QSpinBox] = {}
        self.motion_acceleration_spins: dict[int, QSpinBox] = {}
        self.motion_notes: dict[int, QLabel] = {}
        self.cal_test_buttons: dict[int, tuple[QPushButton, QPushButton, QPushButton]] = {}
        self.cal_notes: dict[int, QLabel] = {}
        self.fsr_contact_spins: dict[int, QSpinBox] = {}
        self.fsr_grip_spins: dict[int, QSpinBox] = {}
        self.fsr_max_spins: dict[int, QSpinBox] = {}
        self.fsr_invert_boxes: dict[int, QCheckBox] = {}
        self.fsr_enable_boxes: dict[int, QCheckBox] = {}
        self.fsr_cal_notes: dict[int, QLabel] = {}
        self._grip_sync_active = False
        self._synced_channels: set[int] = set()
        self._opt_state = 3
        self._lidar_state = 3
        self._last_lidar_dist_mm: int = 0
        self._ctrl_state = 0
        self._slip_force_boost = 0
        self._slip_state = 0
        self._slip_confidence = 0
        self._slip_optical_active = False
        self._slip_lidar_active = False
        self._opt_trust_pct: int = 100
        self._firmware_opt_trust_pct: int | None = None
        self._last_opt_squal: int | None = None
        self._latest_fsr: dict[int, tuple[int, int, int]] = {
            ch: (0, 0, 0) for ch in CONTINUOUS_SERVO_CHANNELS
        }
        self.simple_sliders: dict[int, QSlider] = {}
        self.simple_angle_labels: dict[int, QLabel] = {}
        self.simple_fsr_bars: dict[int, QProgressBar] = {}
        self.simple_fsr_labels: dict[int, QLabel] = {}
        self.simple_fsr_name_labels: dict[int, QLabel] = {}
        self._cal_manual_widgets: list[QWidget] = []
        self._cal_arm_widgets: list[QWidget] = []
        self._cal_finger_widgets: list[QWidget] = []
        self._cal_sensor_widgets: list[QWidget] = []
        self._cal_filter_buttons: dict[str, QPushButton] = {}
        self._shortcuts: list[QShortcut] = []
        self._banner_sticky_note: str | None = None
        self._banner_sticky_until: float = 0.0
        self._banner_sticky_state: int = 0
        self._applied_fsr_thresholds: dict[int, tuple[int, int, int]] = {}
        self._applied_opt_motion_thr: int = DEFAULT_OPTICAL_MOTION_THRESHOLD
        self._applied_opt_squal_thr: int = DEFAULT_OPTICAL_SQUAL_THRESHOLD
        self._applied_opt_window: int = DEFAULT_OPTICAL_WINDOW_SAMPLES
        self._applied_opt_divisor: int = DEFAULT_OPTICAL_DIVISOR
        self._applied_opt_smoothing_pct: int = DEFAULT_OPTICAL_SMOOTHING_PCT
        self._applied_grip_timeout_s: float = DEFAULT_GRIP_TIMEOUT_MS / 1000.0
        self._applied_target_range_adc: int = DEFAULT_FORCE_HOLD_DEADBAND
        self._applied_slip_evidence_mode: int = 0
        self._applied_slip_hits: int = DEFAULT_SLIP_REQUIRED_HITS
        self._applied_slip_window_ms: int = DEFAULT_SLIP_EVIDENCE_WINDOW_MS
        self._applied_lidar_slip_enabled: bool = False
        self._applied_opt_creep_counts: int = DEFAULT_OPTICAL_CREEP_COUNTS
        self._auto_grip_locked: bool = False
        self._decay_locked: bool = False
        self._arm_paused_by_slip: bool = False
        saved_opt_min_trust = self.settings.value(
            "loop/opt_min_trust_pct_v2", DEFAULT_OPT_MIN_TRUST_PCT, type=int
        )
        self._applied_opt_min_trust_pct: int = max(
            MIN_OPT_MIN_TRUST_PCT, min(MAX_OPT_MIN_TRUST_PCT, int(saved_opt_min_trust))
        )

        self._build_ui()
        self._applied_fsr_thresholds = {
            ch: self._valid_fsr_thresholds(
                self.fsr_contact_spins[ch].value(),
                self.fsr_grip_spins[ch].value(),
                self.fsr_max_spins[ch].value(),
            )
            for ch in CONTINUOUS_SERVO_CHANNELS
        }
        self._applied_opt_motion_thr = self.opt_motion_spin.value()
        self._applied_opt_squal_thr = self.opt_squal_spin.value()
        self._applied_opt_window = self.opt_window_spin.value()
        self._applied_opt_divisor = self.opt_divisor_spin.value()
        self._applied_opt_smoothing_pct = self.opt_smoothing_spin.value()
        self._applied_opt_creep_counts = self.opt_creep_spin.value()
        self._applied_grip_timeout_s = self.loop_grip_timeout_spin.value()
        self._applied_target_range_adc = self.loop_deadband_spin.value()
        self._applied_lidar_slip_enabled = self.lidar_slip_checkbox.isChecked()
        self._applied_opt_min_trust_pct = self.opt_min_trust_spin.value()
        self._applied_loop_config: tuple[int, ...] = (
            self.loop_trigger_spin.value(),
            self.loop_dwell_spin.value(),
            self.loop_slip_vel_spin.value(),
            self.loop_release_spin.value(),
            self.loop_boost_spin.value(),
            self.loop_deadband_spin.value(),
            int(round(self._applied_grip_timeout_s * 1000)),
            self.loop_slip_speed_spin.value(),
            DEFAULT_SLIP_CONFIRM_MS,
            self.loop_palm_zone_spin.value(),
        )
        self._refresh_fsr_target_limits()
        self._refresh_slip_summary_labels()
        self._setup_shortcuts()
        self.refresh_ports()

        self.send_timer = QTimer(self)
        self.send_timer.setInterval(COMMAND_INTERVAL_MS)
        self.send_timer.timeout.connect(self._flush_pending)
        self.send_timer.start()

        self.heartbeat_timer = QTimer(self)
        self.heartbeat_timer.setInterval(1000)
        self.heartbeat_timer.timeout.connect(self._heartbeat)
        self.heartbeat_timer.start()

    def _build_ui(self) -> None:
        page = QWidget()
        page.setObjectName("Page")
        self.setCentralWidget(page)
        content = QVBoxLayout(page)
        content.setContentsMargins(20, 14, 20, 14)
        content.setSpacing(10)

        toolbar = QFrame()
        toolbar.setObjectName("TopToolbar")
        toolbar_layout = QVBoxLayout(toolbar)
        toolbar_layout.setContentsMargins(16, 10, 16, 10)
        toolbar_layout.setSpacing(4)

        toolbar_row = QHBoxLayout()
        toolbar_row.setSpacing(10)
        title = QLabel("Gripper Control")
        title.setObjectName("Hero")
        toolbar_row.addWidget(title)

        self.status = QLabel("Offline")
        self.status.setObjectName("Off")
        toolbar_row.addWidget(self.status)
        toolbar_row.addStretch(1)

        self.ports = QComboBox()
        self.ports.setMinimumWidth(240)
        toolbar_row.addWidget(self.ports)
        self.refresh_button = QPushButton("Refresh")
        self.refresh_button.clicked.connect(self.refresh_ports)
        toolbar_row.addWidget(self.refresh_button)
        self.connect_button = QPushButton("Connect")
        self.connect_button.setObjectName("ConnectAction")
        self.connect_button.setMinimumWidth(104)
        self.connect_button.clicked.connect(self._toggle_connection)
        toolbar_row.addWidget(self.connect_button)
        global_center = QPushButton("Stop / Center [Esc]")
        global_center.setObjectName("Quick")
        global_center.setToolTip(
            "Stop all continuous finger servos and return positional servos to 90°"
        )
        global_center.clicked.connect(self._center_all)
        toolbar_row.addWidget(global_center)
        toolbar_layout.addLayout(toolbar_row)

        self.connection_note = QLabel("Select a port and click Connect.")
        self.connection_note.setObjectName("Description")
        toolbar_layout.addWidget(self.connection_note)
        content.addWidget(toolbar)

        self.tabs = QTabWidget()
        self.tabs.setObjectName("MainTabs")
        content.addWidget(self.tabs, 1)

        positional_channels = [
            ch for ch in SERVO_CHANNELS if ch not in CONTINUOUS_SERVO_CHANNELS
        ]
        continuous_channels = [
            ch for ch in SERVO_CHANNELS if ch in CONTINUOUS_SERVO_CHANNELS
        ]

        # Tab 2: Calibration & Diagnostics (built first so cards & thresholds exist for Tab 1)
        calibration_page = QWidget()
        calibration_layout = QVBoxLayout(calibration_page)
        calibration_layout.setContentsMargins(2, 10, 2, 10)
        calibration_layout.setSpacing(12)

        cal_intro = QFrame()
        cal_intro.setObjectName("Panel")
        intro_layout = QVBoxLayout(cal_intro)
        intro_layout.setContentsMargins(16, 12, 16, 12)
        intro_layout.setSpacing(8)

        cal_header_row = QHBoxLayout()
        cal_header_row.setSpacing(8)
        intro_title = QLabel("Calibration & Diagnostics")
        intro_title.setObjectName("SectionTitle")
        cal_header_row.addWidget(intro_title)
        cal_header_row.addStretch(1)

        filter_specs = (
            ("all", "All"),
            ("manual", "Manual Channels"),
            ("arm", "Arm && Wrist"),
            ("fingers", "Fingers && FSR"),
            ("sensors", "Sensors && Loop"),
        )
        for key, label_text in filter_specs:
            f_btn = QPushButton(label_text)
            f_btn.setObjectName("FilterTab")
            f_btn.setProperty("active", key == "all")
            f_btn.clicked.connect(lambda checked=False, cat=key: self._set_calibration_filter(cat))
            cal_header_row.addWidget(f_btn)
            self._cal_filter_buttons[key] = f_btn
        intro_layout.addLayout(cal_header_row)

        intro_text = QLabel(
            "Command individual channels, tune wrist joystick mapping, pulse limits (µs), "
            "FSR thresholds, optical slip detection, and closed-loop timing."
        )
        intro_text.setObjectName("Description")
        intro_text.setWordWrap(True)
        intro_layout.addWidget(intro_text)
        calibration_layout.addWidget(cal_intro)

        manual_section = self._build_manual_channels_section(
            positional_channels, continuous_channels
        )
        calibration_layout.addWidget(manual_section)
        self._cal_manual_widgets.append(manual_section)

        arm_cal_section = QWidget()
        arm_cal_layout = QVBoxLayout(arm_cal_section)
        arm_cal_layout.setContentsMargins(0, 0, 0, 0)
        arm_cal_layout.setSpacing(12)
        arm_cal_layout.addWidget(
            self._build_section_banner(
                "Wrist 2D Joystick Setup",
                "Ch 0 & Ch 1 axis inversion and X/Y swap",
                continuous=False,
                badge_text="2D joystick",
            )
        )
        arm_cal_layout.addWidget(self._build_adv_wrist_panel())
        arm_cal_layout.addWidget(
            self._build_section_banner(
                "Positional Servos Calibration",
                f"{len(positional_channels)} channels, 0° / 90° / 180° pulse mapping & speed ramps",
                continuous=False,
            )
        )
        pos_cal_grid = QGridLayout()
        pos_cal_grid.setHorizontalSpacing(12)
        pos_cal_grid.setVerticalSpacing(12)
        pos_cal_grid.setColumnStretch(0, 1)
        pos_cal_grid.setColumnStretch(1, 1)
        for index, channel in enumerate(positional_channels):
            pos_cal_grid.addWidget(self._build_calibration_card(channel), index // 2, index % 2)
        arm_cal_layout.addLayout(pos_cal_grid)
        calibration_layout.addWidget(arm_cal_section)
        self._cal_arm_widgets.append(arm_cal_section)

        finger_cal_section = QWidget()
        finger_cal_layout = QVBoxLayout(finger_cal_section)
        finger_cal_layout.setContentsMargins(0, 0, 0, 0)
        finger_cal_layout.setSpacing(12)
        finger_cal_layout.addWidget(
            self._build_section_banner(
                "Finger Drives & FSR Calibration",
                f"{len(continuous_channels)} channels, reverse / stop / forward and force limits",
                continuous=True,
            )
        )
        cont_cal_grid = QGridLayout()
        cont_cal_grid.setHorizontalSpacing(12)
        cont_cal_grid.setVerticalSpacing(12)
        cont_cal_grid.setColumnStretch(0, 1)
        cont_cal_grid.setColumnStretch(1, 1)
        for index, channel in enumerate(continuous_channels):
            cont_cal_grid.addWidget(self._build_calibration_card(channel), index // 2, index % 2)
        finger_cal_layout.addLayout(cont_cal_grid)
        calibration_layout.addWidget(finger_cal_section)
        self._cal_finger_widgets.append(finger_cal_section)

        sensor_cal_section = QWidget()
        sensor_cal_layout = QVBoxLayout(sensor_cal_section)
        sensor_cal_layout.setContentsMargins(0, 0, 0, 0)
        sensor_cal_layout.setSpacing(12)
        sensor_cal_layout.addWidget(
            self._build_section_banner(
                "Optical Slip Sensor (PAA5100JE)",
                f"SPI {OPTICAL_SPI_PINS}, live diagnostics & movement detection thresholds",
                continuous=True,
                badge_text="SPI optical",
            )
        )
        sensor_cal_layout.addWidget(self._build_optical_calibration_card())
        sensor_cal_layout.addWidget(
            self._build_section_banner(
                "Palm LiDAR & Closed-Loop Regulator (VL53L4CD)",
                f"{LIDAR_I2C_BUS}, proximity trigger, dwell, slip confirmation and boost tuning",
                continuous=True,
                badge_text="I2C-1 regulator",
            )
        )
        sensor_cal_layout.addWidget(self._build_lidar_loop_calibration_card())
        self.opt_min_trust_spin.valueChanged.connect(
            lambda val: self._sync_opt_min_trust_spins(val, self.opt_min_trust_spin)
        )
        calibration_layout.addWidget(sensor_cal_section)
        self._cal_sensor_widgets.append(sensor_cal_section)
        calibration_layout.addStretch(1)

        # Tab 1: Control
        simple_page = self._build_simple_control_page(positional_channels, continuous_channels)
        self._sync_wrist_pads_from_cards()

        self.tabs.addTab(self._wrap_scroll(simple_page), "Control")
        self.tabs.addTab(self._wrap_scroll(calibration_page), "Calibration && Diagnostics")

        footer = QLabel(
            "115200 baud   |   Space / Esc: Stop fingers   |   G: Grip   |   H: Hold & Arm   |   R: Release   |   T: Tare FSRs   |   X: Reset & Tare   |   1–3: Recall pose"
        )
        footer.setObjectName("Tick")
        content.addWidget(footer)

        if not self.slip_detection_checkbox.isChecked():
            self._update_slip_display(0, 7, False, False)
        else:
            self._refresh_slip_summary_labels()
        for ch in CONTINUOUS_SERVO_CHANNELS:
            if not self._is_fsr_enabled(ch):
                self._latest_fsr[ch] = (0, 0, 5)
                if ch in self.simple_fsr_bars:
                    self.simple_fsr_bars[ch].setProperty("fsrState", "5")
                    self._repolish(self.simple_fsr_bars[ch])
        self._refresh_fsr_target_limits()

    @staticmethod
    def _make_opt_trust_label() -> QLabel:
        label = QLabel("Opt Trust: 100%")
        label.setObjectName("SmallCaps")
        label.setToolTip(
            "Optical slip trust weighted by finger FSR vs. target: "
            "stays 100% at or above target force and only lowers toward Min Opt Trust "
            "when FSR drops under target."
        )
        return label

    @staticmethod
    def _wrap_scroll(inner: QWidget) -> QScrollArea:
        inner.setObjectName("Page")
        scroll = QScrollArea()
        scroll.setObjectName("AppScroll")
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setWidget(inner)
        return scroll

    @staticmethod
    def _build_section_banner(
        title: str,
        subtitle: str,
        continuous: bool = False,
        badge_text: str | None = None,
    ) -> QFrame:
        banner = QFrame()
        banner.setObjectName("SectionBanner")
        banner.setProperty("continuous", continuous)
        layout = QHBoxLayout(banner)
        layout.setContentsMargins(2, 6, 2, 8)
        layout.setSpacing(12)
        title_label = QLabel(title)
        title_label.setObjectName("SectionTitle")
        layout.addWidget(title_label)
        subtitle_label = QLabel(subtitle)
        subtitle_label.setObjectName("Description")
        layout.addWidget(subtitle_label)
        layout.addStretch(1)
        badge = QLabel(badge_text or ("360° continuous" if continuous else "180° positional"))
        badge.setObjectName("TypeBadgeCont" if continuous else "TypeBadgePos")
        layout.addWidget(badge)
        return banner

    def _setup_shortcuts(self) -> None:
        bindings: list[tuple[Qt.Key, object, bool]] = [
            (Qt.Key.Key_Escape, self._stop_all_fingers, False),
            (Qt.Key.Key_Space, self._stop_all_fingers, True),
            (Qt.Key.Key_G, self._trigger_auto_grip, True),
            (Qt.Key.Key_H, self._arm_hold_and_slip, True),
            (Qt.Key.Key_R, self._trigger_timed_release, True),
            (Qt.Key.Key_T, self._tare_fsrs, True),
            (Qt.Key.Key_X, self._reset_auto_grip_lock, True),
            (Qt.Key.Key_1, lambda: self._apply_arm_pose(1), True),
            (Qt.Key.Key_2, lambda: self._apply_arm_pose(2), True),
            (Qt.Key.Key_3, lambda: self._apply_arm_pose(3), True),
        ]
        for key, callback, check_focus in bindings:
            shortcut = QShortcut(QKeySequence(key), self)
            shortcut.setContext(Qt.ShortcutContext.WindowShortcut)
            if check_focus:
                shortcut.activated.connect(
                    lambda fn=callback: self._run_if_no_text_focus(fn)
                )
            else:
                shortcut.activated.connect(callback)
            self._shortcuts.append(shortcut)

    def _run_if_no_text_focus(self, callback) -> None:
        focused = self.focusWidget()
        if isinstance(focused, (QAbstractSpinBox, QLineEdit)):
            return
        callback()

    def _set_calibration_filter(self, category: str) -> None:
        show_all = category == "all"
        for widget in self._cal_manual_widgets:
            widget.setVisible(show_all or category == "manual")
        for widget in self._cal_arm_widgets:
            widget.setVisible(show_all or category == "arm")
        for widget in self._cal_finger_widgets:
            widget.setVisible(show_all or category == "fingers")
        for widget in self._cal_sensor_widgets:
            widget.setVisible(show_all or category == "sensors")
        for key, button in self._cal_filter_buttons.items():
            button.setProperty("active", key == category)
            self._repolish(button)

    def _nudge_simple_servo(self, channel: int, delta: int) -> None:
        if channel in self.cards:
            self.cards[channel].set_angle(self.cards[channel].angle() + delta)

    def _build_manual_channels_section(
        self, positional_channels: list[int], continuous_channels: list[int]
    ) -> QWidget:
        section = QWidget()
        layout = QVBoxLayout(section)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(12)

        pos_banner = self._build_section_banner(
            "Positional Servos (0°–180°)",
            f"{len(positional_channels)} channels, individual slider, nudge & presets",
            continuous=False,
        )
        center_btn = QPushButton("Center All (90°)")
        center_btn.setObjectName("Quick")
        center_btn.setToolTip(
            "Moves all positional servos (Ch 0–4) to 90° without releasing gripped objects"
        )
        center_btn.clicked.connect(self._home_positional_servos)
        pos_banner.layout().insertWidget(pos_banner.layout().count() - 1, center_btn)
        layout.addWidget(pos_banner)

        pos_grid = QGridLayout()
        pos_grid.setHorizontalSpacing(12)
        pos_grid.setVerticalSpacing(12)
        pos_grid.setColumnStretch(0, 1)
        pos_grid.setColumnStretch(1, 1)
        for index, channel in enumerate(positional_channels):
            card = ServoCard(channel, SERVO_CHANNELS[channel], continuous=False)
            saved_angle = self.settings.value(
                f"servo/{channel}/last_angle", DEFAULT_ANGLE, type=int
            )
            clamped_angle = max(MIN_ANGLE, min(MAX_ANGLE, saved_angle))
            card.set_angle_silent(clamped_angle)
            card.changed.connect(self._servo_changed)
            card.changed.connect(self._sync_simple_slider)
            self.cards[channel] = card
            pos_grid.addWidget(card, index // 2, index % 2)
        layout.addLayout(pos_grid)

        layout.addWidget(
            self._build_section_banner(
                "Continuous Finger Drives (360°)",
                f"{len(continuous_channels)} channels, hold Reverse or Forward to drive",
                continuous=True,
            )
        )

        finger_opts = QFrame()
        finger_opts.setObjectName("Panel")
        opts_layout = QVBoxLayout(finger_opts)
        opts_layout.setContentsMargins(16, 12, 16, 12)
        opts_layout.setSpacing(8)

        opts_top = QHBoxLayout()
        opts_top.setSpacing(10)
        opts_title = QLabel("Finger Safety & FSR Baseline")
        opts_title.setObjectName("Kicker")
        opts_top.addWidget(opts_title)
        opts_top.addStretch(1)

        self.fsr_guard_checkbox = QCheckBox("FSR Auto-Stop Guard")
        self.fsr_guard_checkbox.setToolTip(
            "Automatically stops each finger in closing direction when its FSR hits the grip limit"
        )
        self.fsr_guard_checkbox.setChecked(
            self.settings.value("fsr/guard_enabled", True, type=bool)
        )
        self.fsr_guard_checkbox.toggled.connect(self._toggle_fsr_guard)
        opts_top.addWidget(self.fsr_guard_checkbox)

        tare_btn = QPushButton("Tare FSRs")
        tare_btn.setObjectName("Quick")
        tare_btn.setToolTip("Set current unloaded FSR readings as zero baseline on all 3 fingers")
        tare_btn.clicked.connect(self._tare_fsrs)
        opts_top.addWidget(tare_btn)
        opts_layout.addLayout(opts_top)

        self.grip_master_status = QLabel(
            "Connect Arduino to control all 3 fingers together with live FSR pressure limits."
        )
        self.grip_master_status.setObjectName("Description")
        self.grip_master_status.setWordWrap(True)
        opts_layout.addWidget(self.grip_master_status)
        layout.addWidget(finger_opts)

        cont_grid = QGridLayout()
        cont_grid.setHorizontalSpacing(12)
        cont_grid.setVerticalSpacing(12)
        cont_grid.setColumnStretch(0, 1)
        cont_grid.setColumnStretch(1, 1)
        for index, channel in enumerate(continuous_channels):
            card = ServoCard(channel, SERVO_CHANNELS[channel], continuous=True)
            card.changed.connect(self._servo_changed)
            card.continuous_released.connect(self._on_card_continuous_released)
            card.fsr_enabled_toggled.connect(self._on_fsr_enabled_toggled)
            self.cards[channel] = card
            cont_grid.addWidget(card, index // 2, index % 2)
        layout.addLayout(cont_grid)
        return section

    def _build_adv_wrist_panel(self) -> QFrame:
        panel = QFrame()
        panel.setObjectName("Panel")
        layout = QHBoxLayout(panel)
        layout.setContentsMargins(16, 12, 16, 12)
        layout.setSpacing(16)

        self.adv_wrist_pad = WristJoystickWidget()
        self.adv_wrist_pad.setFixedSize(160, 160)
        self.adv_wrist_pad.angles_changed.connect(self._on_wrist_pad_moved)
        layout.addWidget(self.adv_wrist_pad)

        right = QVBoxLayout()
        right.setSpacing(8)

        head = QHBoxLayout()
        head.setSpacing(8)
        title = QLabel("Wrist 2D Joystick (Servo 01 & Servo 02)")
        title.setObjectName("SectionTitle")
        head.addWidget(title)
        tag = QLabel("Ch 0 & Ch 1")
        tag.setObjectName("ChannelTag")
        head.addWidget(tag)
        head.addStretch(1)
        center_btn = QPushButton("Center Wrist (90°)")
        center_btn.setObjectName("Quick")
        center_btn.setToolTip("Return Servo 01 and Servo 02 to 90°")
        center_btn.clicked.connect(self._center_wrist)
        head.addWidget(center_btn)
        right.addLayout(head)

        note = QLabel(
            "Drag ball to steer Wrist (Servo 01 & Servo 02) simultaneously; "
            "release holds position, double-click centers to 90°."
        )
        note.setObjectName("Description")
        note.setWordWrap(True)
        right.addWidget(note)

        opts_box = QFrame()
        opts_box.setObjectName("SubPanel")
        opts_layout = QHBoxLayout(opts_box)
        opts_layout.setContentsMargins(12, 8, 12, 8)
        opts_layout.setSpacing(14)

        inv_x, inv_y, swap_axes = self._saved_wrist_axis_options()
        self.adv_wrist_inv_x = QCheckBox("Invert X")
        self.adv_wrist_inv_x.setChecked(inv_x)
        self.adv_wrist_inv_x.toggled.connect(self._on_wrist_axis_changed)
        opts_layout.addWidget(self.adv_wrist_inv_x)

        self.adv_wrist_inv_y = QCheckBox("Invert Y")
        self.adv_wrist_inv_y.setChecked(inv_y)
        self.adv_wrist_inv_y.toggled.connect(self._on_wrist_axis_changed)
        opts_layout.addWidget(self.adv_wrist_inv_y)

        self.adv_wrist_swap = QCheckBox("Swap X/Y")
        self.adv_wrist_swap.setChecked(swap_axes)
        self.adv_wrist_swap.toggled.connect(self._on_wrist_axis_changed)
        opts_layout.addWidget(self.adv_wrist_swap)

        opts_layout.addStretch(1)

        self.adv_wrist_label = QLabel("Servo 01: 090°   |   Servo 02: 090°")
        self.adv_wrist_label.setObjectName("Angle")
        opts_layout.addWidget(self.adv_wrist_label)
        right.addWidget(opts_box)
        right.addStretch(1)

        layout.addLayout(right, 1)
        return panel

    def _build_optical_calibration_card(self) -> QFrame:
        panel = QFrame()
        panel.setObjectName("CalibrationCard")
        panel.setProperty("continuous", True)
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(16, 14, 16, 14)
        layout.setSpacing(10)

        header = QHBoxLayout()
        header.setSpacing(8)
        tag = QLabel("SPI")
        tag.setObjectName("ChannelTag")
        header.addWidget(tag)
        name = QLabel("PAA5100JE Optical Flow & Slip Diagnostics")
        name.setObjectName("ServoName")
        header.addWidget(name)
        header.addStretch(1)
        badge = QLabel("Optical Slip")
        badge.setObjectName("TypeBadgeCont")
        header.addWidget(badge)
        layout.addLayout(header)

        saved_motion_thr = max(
            MIN_OPTICAL_MOTION_THRESHOLD,
            min(
                MAX_OPTICAL_MOTION_THRESHOLD,
                self.settings.value(
                    "optical/motion_threshold_v4", DEFAULT_OPTICAL_MOTION_THRESHOLD, type=int
                ),
            ),
        )
        saved_squal_thr = max(
            MIN_OPTICAL_SQUAL_THRESHOLD,
            min(
                MAX_OPTICAL_SQUAL_THRESHOLD,
                self.settings.value(
                    "optical/squal_threshold_v4", DEFAULT_OPTICAL_SQUAL_THRESHOLD, type=int
                ),
            ),
        )
        saved_opt_window = max(
            MIN_OPTICAL_WINDOW_SAMPLES,
            min(
                MAX_OPTICAL_WINDOW_SAMPLES,
                self.settings.value(
                    "optical/window_samples", DEFAULT_OPTICAL_WINDOW_SAMPLES, type=int
                ),
            ),
        )
        saved_opt_divisor = max(
            MIN_OPTICAL_DIVISOR,
            min(
                MAX_OPTICAL_DIVISOR,
                self.settings.value(
                    "optical/divisor", DEFAULT_OPTICAL_DIVISOR, type=int
                ),
            ),
        )
        saved_opt_smoothing = max(
            MIN_OPTICAL_SMOOTHING_PCT,
            min(
                MAX_OPTICAL_SMOOTHING_PCT,
                self.settings.value(
                    "optical/smoothing_pct", DEFAULT_OPTICAL_SMOOTHING_PCT, type=int
                ),
            ),
        )
        saved_opt_creep = max(
            MIN_OPTICAL_CREEP_COUNTS,
            min(
                MAX_OPTICAL_CREEP_COUNTS,
                self.settings.value(
                    "optical/creep_counts", DEFAULT_OPTICAL_CREEP_COUNTS, type=int
                ),
            ),
        )
        saved_slip_enabled = self.settings.value(
            "loop/slip_detection_enabled",
            self.settings.value("loop/closed_loop_hold", True, type=bool),
            type=bool,
        )

        live_sub = QFrame()
        live_sub.setObjectName("SubPanel")
        live_layout = QVBoxLayout(live_sub)
        live_layout.setContentsMargins(10, 8, 10, 8)
        live_layout.setSpacing(6)

        opt_header = QHBoxLayout()
        opt_header.setSpacing(8)
        opt_title = QLabel("Live Optical Flow Monitor")
        opt_title.setObjectName("Kicker")
        opt_header.addWidget(opt_title)
        opt_header.addStretch(1)

        self.opt_led_checkbox = QCheckBox("Sensor LED")
        self.opt_led_checkbox.setToolTip(
            "Toggle the white illumination LEDs on the PAA5100JE breakout"
        )
        self.opt_led_checkbox.setChecked(
            self.settings.value("optical/led_enabled", True, type=bool)
        )
        self.opt_led_checkbox.toggled.connect(self._toggle_optical_led)
        opt_header.addWidget(self.opt_led_checkbox)

        zero_opt_btn = QPushButton("Zero X/Y")
        zero_opt_btn.setObjectName("Quick")
        zero_opt_btn.setToolTip("Reset accumulated Total X and Total Y movement counters to zero")
        zero_opt_btn.clicked.connect(self._zero_optical)
        opt_header.addWidget(zero_opt_btn)

        self.opt_state_badge = QLabel(OPTICAL_STATE_LABELS[3])
        self.opt_state_badge.setObjectName("OptState3")
        opt_header.addWidget(self.opt_state_badge)
        live_layout.addLayout(opt_header)

        self.opt_mag_bar = QProgressBar()
        self.opt_mag_bar.setRange(0, saved_motion_thr)
        self.opt_mag_bar.setValue(0)
        self.opt_mag_bar.setTextVisible(False)
        self.opt_mag_bar.setProperty("optState", "3")
        live_layout.addWidget(self.opt_mag_bar)

        self.opt_value_label = QLabel(
            self._format_optical_readout(0, 0, 0, 0, 0, saved_motion_thr, saved_squal_thr)
        )
        self.opt_value_label.setObjectName("Description")
        self.opt_value_label.setWordWrap(True)
        live_layout.addWidget(self.opt_value_label)

        live_layout.addSpacing(6)

        adv_slip_head = QHBoxLayout()
        adv_slip_head.setSpacing(8)
        adv_slip_title = QLabel("Live Slip Status")
        adv_slip_title.setObjectName("Kicker")
        adv_slip_head.addWidget(adv_slip_title)
        adv_slip_head.addStretch(1)
        self.adv_opt_trust_label = self._make_opt_trust_label()
        adv_slip_head.addWidget(self.adv_opt_trust_label)
        self.adv_slip_badge = QLabel(SLIP_STATE_LABELS[0 if saved_slip_enabled else 7])
        self.adv_slip_badge.setObjectName("SlipState0" if saved_slip_enabled else "SlipState7")
        adv_slip_head.addWidget(self.adv_slip_badge)
        live_layout.addLayout(adv_slip_head)

        self.adv_slip_bar = QProgressBar()
        self.adv_slip_bar.setRange(0, 100)
        self.adv_slip_bar.setValue(0)
        self.adv_slip_bar.setTextVisible(False)
        self.adv_slip_bar.setProperty("slipState", "0" if saved_slip_enabled else "7")
        live_layout.addWidget(self.adv_slip_bar)

        self.adv_slip_label = QLabel("Evidence: 0% (Opt: still, LiDAR: still)")
        self.adv_slip_label.setObjectName("Description")
        live_layout.addWidget(self.adv_slip_label)
        layout.addWidget(live_sub)

        sub = QFrame()
        sub.setObjectName("SubPanel")
        sub_layout = QVBoxLayout(sub)
        sub_layout.setContentsMargins(10, 8, 10, 8)
        sub_layout.setSpacing(8)
        kicker = QLabel("Slip Detection (palm optical sensor)")
        kicker.setObjectName("Kicker")
        sub_layout.addWidget(kicker)
        opt_desc = QLabel(
            "Slip triggers when the filtered optical motion (Mag) reaches Slip Sensitivity. "
            "Averaging, Scale and Smoothing calm the signal; raise them if it flickers when "
            "nothing moves, lower them if real slip is missed. Watch Mag in the live monitor above."
        )
        opt_desc.setObjectName("Description")
        opt_desc.setWordWrap(True)
        sub_layout.addWidget(opt_desc)

        fields = QGridLayout()
        fields.setHorizontalSpacing(10)
        fields.setVerticalSpacing(8)

        motion_col = QVBoxLayout()
        motion_col.setSpacing(4)
        motion_lbl = QLabel("Slip Sensitivity (Mag ≥)")
        motion_lbl.setObjectName("SmallCaps")
        motion_col.addWidget(motion_lbl)
        self.opt_motion_spin = QSpinBox()
        self.opt_motion_spin.setRange(MIN_OPTICAL_MOTION_THRESHOLD, MAX_OPTICAL_MOTION_THRESHOLD)
        self.opt_motion_spin.setSingleStep(1)
        self.opt_motion_spin.setValue(saved_motion_thr)
        self.opt_motion_spin.setToolTip(
            "Slip is detected when the filtered Mag reaches this value. Lower = more sensitive"
        )
        motion_col.addWidget(self.opt_motion_spin)
        fields.addLayout(motion_col, 0, 0)

        win_col = QVBoxLayout()
        win_col.setSpacing(4)
        win_lbl = QLabel("Averaging Window")
        win_lbl.setObjectName("SmallCaps")
        win_col.addWidget(win_lbl)
        self.opt_window_spin = QSpinBox()
        self.opt_window_spin.setRange(MIN_OPTICAL_WINDOW_SAMPLES, MAX_OPTICAL_WINDOW_SAMPLES)
        self.opt_window_spin.setSingleStep(1)
        self.opt_window_spin.setSuffix(" smp")
        self.opt_window_spin.setValue(saved_opt_window)
        self.opt_window_spin.setToolTip(
            "Averages the last N readings (25 ms each). Larger = ignores short flicker, but reacts slower"
        )
        win_col.addWidget(self.opt_window_spin)
        fields.addLayout(win_col, 0, 1)

        div_col = QVBoxLayout()
        div_col.setSpacing(4)
        div_lbl = QLabel("Scale Down (÷)")
        div_lbl.setObjectName("SmallCaps")
        div_col.addWidget(div_lbl)
        self.opt_divisor_spin = QSpinBox()
        self.opt_divisor_spin.setRange(MIN_OPTICAL_DIVISOR, MAX_OPTICAL_DIVISOR)
        self.opt_divisor_spin.setSingleStep(1)
        self.opt_divisor_spin.setPrefix("÷ ")
        self.opt_divisor_spin.setValue(saved_opt_divisor)
        self.opt_divisor_spin.setToolTip(
            "Divides the averaged motion before comparing it with Slip Sensitivity. Larger = less sensitive"
        )
        div_col.addWidget(self.opt_divisor_spin)
        fields.addLayout(div_col, 0, 2)

        smooth_col = QVBoxLayout()
        smooth_col.setSpacing(4)
        smooth_lbl = QLabel("Smoothing")
        smooth_lbl.setObjectName("SmallCaps")
        smooth_col.addWidget(smooth_lbl)
        self.opt_smoothing_spin = QSpinBox()
        self.opt_smoothing_spin.setRange(MIN_OPTICAL_SMOOTHING_PCT, MAX_OPTICAL_SMOOTHING_PCT)
        self.opt_smoothing_spin.setSingleStep(5)
        self.opt_smoothing_spin.setSuffix(" %")
        self.opt_smoothing_spin.setValue(saved_opt_smoothing)
        self.opt_smoothing_spin.setToolTip(
            "Higher % = steadier Mag, but slower reaction to sudden slip"
        )
        smooth_col.addWidget(self.opt_smoothing_spin)
        fields.addLayout(smooth_col, 1, 0)

        squal_col = QVBoxLayout()
        squal_col.setSpacing(4)
        squal_lbl = QLabel("Min Surface Quality")
        squal_lbl.setObjectName("SmallCaps")
        squal_col.addWidget(squal_lbl)
        self.opt_squal_spin = QSpinBox()
        self.opt_squal_spin.setRange(MIN_OPTICAL_SQUAL_THRESHOLD, MAX_OPTICAL_SQUAL_THRESHOLD)
        self.opt_squal_spin.setSingleStep(5)
        self.opt_squal_spin.setValue(saved_squal_thr)
        self.opt_squal_spin.setToolTip(
            "Readings are ignored when the sensor's surface quality (SQUAL, 0-255) is below this, "
            "e.g. when nothing is in front of the palm. 0 = always use readings"
        )
        squal_col.addWidget(self.opt_squal_spin)
        fields.addLayout(squal_col, 1, 1)

        min_trust_col = QVBoxLayout()
        min_trust_col.setSpacing(4)
        min_trust_lbl = QLabel("FSR Fusion (100% = Off)")
        min_trust_lbl.setObjectName("SmallCaps")
        min_trust_col.addWidget(min_trust_lbl)
        self.opt_min_trust_spin = QSpinBox()
        self.opt_min_trust_spin.setRange(MIN_OPT_MIN_TRUST_PCT, MAX_OPT_MIN_TRUST_PCT)
        self.opt_min_trust_spin.setSingleStep(5)
        self.opt_min_trust_spin.setSuffix(" %")
        self.opt_min_trust_spin.setValue(self._applied_opt_min_trust_pct)
        self.opt_min_trust_spin.setToolTip(
            "Optional FSR fusion: below target FSR, raises the optical slip threshold "
            "toward 1.9x as trust drops to this minimum. A slipping object unloads the "
            "FSRs, so this can mask real slip. 100% = optical-only slip (recommended)."
        )
        min_trust_col.addWidget(self.opt_min_trust_spin)
        fields.addLayout(min_trust_col, 1, 2)

        creep_col = QVBoxLayout()
        creep_col.setSpacing(4)
        creep_lbl = QLabel("Slow-Slip Distance")
        creep_lbl.setObjectName("SmallCaps")
        creep_col.addWidget(creep_lbl)
        self.opt_creep_spin = QSpinBox()
        self.opt_creep_spin.setRange(MIN_OPTICAL_CREEP_COUNTS, MAX_OPTICAL_CREEP_COUNTS)
        self.opt_creep_spin.setSingleStep(10)
        self.opt_creep_spin.setSpecialValueText("Off")
        self.opt_creep_spin.setValue(saved_opt_creep)
        self.opt_creep_spin.setToolTip(
            "Slow-slip detector: triggers slip when the leaky sum of raw optical counts "
            "(~0.8 s memory) exceeds this many counts while holding. Catches slow creep "
            "that never reaches the Mag threshold. Tune by sliding a cup ~3-5 mm and "
            "reading the Total X / Y change. 0 = Off."
        )
        creep_col.addWidget(self.opt_creep_spin)
        fields.addLayout(creep_col, 2, 0)
        sub_layout.addLayout(fields)
        layout.addWidget(sub)

        actions = QHBoxLayout()
        actions.setSpacing(8)
        reset_btn = QPushButton("Reset Optical Defaults")
        reset_btn.setObjectName("Quick")
        reset_btn.clicked.connect(self._reset_optical_defaults)
        actions.addWidget(reset_btn)
        apply_btn = QPushButton("Save / Apply Optical")
        apply_btn.setObjectName("Primary")
        apply_btn.clicked.connect(self._apply_optical_calibration)
        actions.addWidget(apply_btn)
        layout.addLayout(actions)

        self.opt_cal_note = QLabel(
            f"SPI pins: {OPTICAL_SPI_PINS}. Connect Arduino and move a surface 15–35 mm below the lens to tune."
        )
        self.opt_cal_note.setObjectName("Description")
        self.opt_cal_note.setWordWrap(True)
        layout.addWidget(self.opt_cal_note)
        return panel

    def _build_lidar_loop_calibration_card(self) -> QFrame:
        panel = QFrame()
        panel.setObjectName("CalibrationCard")
        panel.setProperty("continuous", True)
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(16, 14, 16, 14)
        layout.setSpacing(10)

        header = QHBoxLayout()
        header.setSpacing(8)
        tag = QLabel("I2C-1")
        tag.setObjectName("ChannelTag")
        header.addWidget(tag)
        name = QLabel("Auto-Grip, Hold Force & Slip Response")
        name.setObjectName("ServoName")
        header.addWidget(name)
        header.addStretch(1)
        badge = QLabel("VL53L4CD + Loop")
        badge.setObjectName("TypeBadgeCont")
        header.addWidget(badge)
        layout.addLayout(header)

        def _make_spin(
            key: str,
            default_val: int,
            low_val: int,
            high_val: int,
            step: int,
            suffix: str,
            tooltip: str,
        ) -> QSpinBox:
            spin = QSpinBox()
            spin.setRange(low_val, high_val)
            spin.setSingleStep(step)
            spin.setSuffix(suffix)
            saved = self.settings.value(f"loop/{key}", default_val, type=int)
            spin.setValue(max(low_val, min(high_val, saved)))
            spin.setToolTip(tooltip)
            return spin

        def _section(title: str, description: str, fields: list[tuple[str, QWidget]]) -> QFrame:
            sub = QFrame()
            sub.setObjectName("SubPanel")
            sub_layout = QVBoxLayout(sub)
            sub_layout.setContentsMargins(10, 8, 10, 8)
            sub_layout.setSpacing(6)
            kicker = QLabel(title)
            kicker.setObjectName("Kicker")
            sub_layout.addWidget(kicker)
            desc = QLabel(description)
            desc.setObjectName("Description")
            desc.setWordWrap(True)
            sub_layout.addWidget(desc)
            grid = QGridLayout()
            grid.setHorizontalSpacing(10)
            grid.setVerticalSpacing(8)
            for idx, (lbl_text, widget) in enumerate(fields):
                col = QVBoxLayout()
                col.setSpacing(4)
                lbl = QLabel(lbl_text)
                lbl.setObjectName("SmallCaps")
                lbl.setToolTip(widget.toolTip())
                col.addWidget(lbl)
                col.addWidget(widget)
                grid.addLayout(col, idx // 3, idx % 3)
            sub_layout.addLayout(grid)
            return sub

        # 1. Auto-Grip
        self.loop_trigger_spin = _make_spin(
            "trigger_mm", DEFAULT_LIDAR_TRIGGER_MM, MIN_LIDAR_TRIGGER_MM, MAX_LIDAR_TRIGGER_MM,
            5, " mm", "Auto-Grip starts when the palm LiDAR sees an object closer than this",
        )
        self.loop_dwell_spin = _make_spin(
            "dwell_ms", DEFAULT_LIDAR_DWELL_MS, MIN_LIDAR_DWELL_MS, MAX_LIDAR_DWELL_MS,
            50, " ms", "The object must stay within the start distance this long before the fingers close",
        )
        self.loop_grip_timeout_spin = QDoubleSpinBox()
        self.loop_grip_timeout_spin.setRange(
            MIN_GRIP_TIMEOUT_MS / 1000.0, MAX_GRIP_TIMEOUT_MS / 1000.0
        )
        self.loop_grip_timeout_spin.setDecimals(1)
        self.loop_grip_timeout_spin.setSingleStep(0.5)
        self.loop_grip_timeout_spin.setSuffix(" s")
        saved_timeout_ms = self.settings.value(
            "loop/grip_timeout_ms", DEFAULT_GRIP_TIMEOUT_MS, type=int
        )
        clamped_timeout_ms = max(MIN_GRIP_TIMEOUT_MS, min(MAX_GRIP_TIMEOUT_MS, saved_timeout_ms))
        self.loop_grip_timeout_spin.setValue(clamped_timeout_ms / 1000.0)
        self.loop_grip_timeout_spin.setToolTip(
            "Fingers that have not touched the object after this long are stopped"
        )
        self.loop_release_spin = _make_spin(
            "release_ms", DEFAULT_RELEASE_DURATION_MS, MIN_RELEASE_DURATION_MS, MAX_RELEASE_DURATION_MS,
            100, " ms", "How long the fingers open when you press Release",
        )
        layout.addWidget(_section(
            "1 · Auto-Grip (palm LiDAR)",
            "When and how the hand closes on its own, and how far Release opens it.",
            [
                ("Start Distance", self.loop_trigger_spin),
                ("Wait Before Closing", self.loop_dwell_spin),
                ("Max Closing Time", self.loop_grip_timeout_spin),
                ("Release Open Time", self.loop_release_spin),
            ],
        ))

        # 2. Hold force
        self.loop_deadband_spin = _make_spin(
            "hold_deadband", DEFAULT_FORCE_HOLD_DEADBAND, MIN_FORCE_HOLD_DEADBAND, MAX_FORCE_HOLD_DEADBAND,
            5, " ADC", "Allowed FSR band around the target (target ± this). Fingers only adjust "
            "when the force leaves the band. Same as Range ± on the Control tab",
        )
        self.loop_slip_speed_spin = _make_spin(
            "slip_speed_pct", DEFAULT_SLIP_TIGHTEN_SPEED_PCT,
            MIN_SLIP_TIGHTEN_SPEED_PCT, MAX_SLIP_TIGHTEN_SPEED_PCT,
            2, " %", "How hard each tightening pulse pulls while holding (lower = slower, calmer)",
        )
        layout.addWidget(_section(
            "2 · Hold Force",
            "While holding, each finger keeps its FSR inside target ± range. "
            "Target = Contact Thr + slip boost (per finger, set in the FSR cards).",
            [
                ("Target Range ±", self.loop_deadband_spin),
                ("Tighten Speed", self.loop_slip_speed_spin),
            ],
        ))

        # 3. Slip response
        self.loop_boost_spin = _make_spin(
            "boost_step", DEFAULT_SLIP_BOOST_STEP, MIN_SLIP_BOOST_STEP, MAX_SLIP_BOOST_STEP,
            5, " ADC", "How much the target rises each time slip is detected",
        )
        self.loop_boost_interval_spin = _make_spin(
            "boost_interval_ms", DEFAULT_SLIP_BOOST_INTERVAL_MS,
            MIN_SLIP_BOOST_INTERVAL_MS, MAX_SLIP_BOOST_INTERVAL_MS,
            50, " ms", "Minimum time between two increase steps while slip continues. "
            "A new step also waits until the fingers have reached the previous one",
        )
        self.loop_max_boost_spin = _make_spin(
            "max_total_boost", DEFAULT_SLIP_MAX_TOTAL_BOOST,
            MIN_SLIP_MAX_TOTAL_BOOST, MAX_SLIP_MAX_TOTAL_BOOST,
            10, " ADC", "The target never rises more than this above its base. "
            "Off = limited only by Max Safety Thr",
        )
        self.loop_max_boost_spin.setSpecialValueText("Off (Safety Thr)")
        self.loop_fast_mult_spin = _make_spin(
            "fast_slip_max_mult", DEFAULT_SLIP_SEVERITY_MAX_MULT,
            MIN_SLIP_SEVERITY_MAX_MULT, MAX_SLIP_SEVERITY_MAX_MULT,
            1, " ×", "Fast slip: the step is multiplied by how far Mag is above Slip Sensitivity "
            "(e.g. Mag 3x the threshold = 3 steps at once), up to this limit. From 2x the "
            "threshold the fingers also tighten with faster, stronger pulses and slip is "
            "detected before smoothing catches up. Off = always one fixed step",
        )
        self.loop_fast_mult_spin.setSpecialValueText("Off")
        self.loop_repeat_bonus_spin = _make_spin(
            "repeat_bonus_pct", DEFAULT_SLIP_REPEAT_BONUS_PCT,
            MIN_SLIP_REPEAT_BONUS_PCT, MAX_SLIP_REPEAT_BONUS_PCT,
            25, " %", "Slips right after each other (within 1.5 s) grow: each extra slip adds "
            "this % of a step (50% = 1x, 1.5x, 2x, 2.5x). Off = every slip gets the same size",
        )
        self.loop_repeat_bonus_spin.setSpecialValueText("Off")
        self.loop_decay_step_spin = _make_spin(
            "decay_step", DEFAULT_SLIP_DECAY_STEP, MIN_SLIP_DECAY_STEP, MAX_SLIP_DECAY_STEP,
            5, " ADC", "How much the target drops per step when no slip happens. "
            "Off = the raised target stays until the object is released",
        )
        self.loop_decay_step_spin.setSpecialValueText("Off")
        self.loop_decay_interval_spin = _make_spin(
            "decay_interval_ms", DEFAULT_SLIP_DECAY_INTERVAL_MS,
            MIN_SLIP_DECAY_INTERVAL_MS, MAX_SLIP_DECAY_INTERVAL_MS,
            100, " ms", "Time between two decrease steps",
        )
        self.loop_decay_delay_spin = _make_spin(
            "decay_delay_ms_v2", DEFAULT_SLIP_DECAY_DELAY_MS,
            MIN_SLIP_DECAY_DELAY_MS, MAX_SLIP_DECAY_DELAY_MS,
            1000, " ms", "How long the grip must stay slip-free before the target starts dropping. "
            "The wait starts when the fingers have actually reached the raised force, and any "
            "new slip restarts it",
        )
        self.loop_relock_move_spin = _make_spin(
            "relock_move_deg", DEFAULT_DECAY_RELOCK_MOVE_DEG,
            MIN_DECAY_RELOCK_MOVE_DEG, MAX_DECAY_RELOCK_MOVE_DEG,
            1, "°", "If a slip happens while the force is being lowered, that force is the "
            "minimum needed, so lowering stops and the force is kept. It may lower again once "
            "any wrist/arm servo has moved this many degrees (e.g. turning from horizontal to "
            "vertical). Off = never stop lowering",
        )
        self.loop_relock_move_spin.setSpecialValueText("Off")
        self.loop_arm_pause_spin = _make_spin(
            "arm_pause_resume_ms", DEFAULT_ARM_PAUSE_RESUME_MS,
            MIN_ARM_PAUSE_RESUME_MS, MAX_ARM_PAUSE_RESUME_MS,
            100, " ms", "If slip is detected while the wrist/arm is moving, the motion brakes "
            "and waits. It continues to the same target once the fingers have reached the "
            "raised force and no slip has been seen for this long (max 4 s pause). "
            "Off = never pause the arm",
        )
        self.loop_arm_pause_spin.setSpecialValueText("Off")
        layout.addWidget(_section(
            "3 · Slip Response (target boost)",
            "On slip the target rises step by step (bigger steps for fast or repeated slip); "
            "after a calm period it steps back down to the base target. Slip sensitivity "
            "itself is set in the Optical card above.",
            [
                ("Increase Step", self.loop_boost_spin),
                ("Time Between Increases", self.loop_boost_interval_spin),
                ("Max Total Increase", self.loop_max_boost_spin),
                ("Fast-Slip Max Multiplier", self.loop_fast_mult_spin),
                ("Repeat-Slip Bonus", self.loop_repeat_bonus_spin),
                ("Keep Found Force Until Wrist Moves", self.loop_relock_move_spin),
                ("Pause Arm on Slip (Resume After)", self.loop_arm_pause_spin),
                ("", QWidget()),
                ("", QWidget()),
                ("Decrease Step", self.loop_decay_step_spin),
                ("Time Between Decreases", self.loop_decay_interval_spin),
                ("Slip-Free Wait Before Decrease", self.loop_decay_delay_spin),
            ],
        ))

        # 4. LiDAR slip (optional)
        self.adv_lidar_slip_checkbox = QCheckBox("Use LiDAR for Slip Detection")
        self.adv_lidar_slip_checkbox.setToolTip(
            "Off = only the palm optical sensor detects slip (recommended for side grasps)"
        )
        self.adv_lidar_slip_checkbox.setChecked(
            self.settings.value("loop/lidar_slip_enabled_v2", False, type=bool)
        )
        self.adv_lidar_slip_checkbox.toggled.connect(self._on_lidar_slip_toggled)
        self.loop_slip_vel_spin = _make_spin(
            "slip_vel_mm_s_v2", DEFAULT_LIDAR_SLIP_VELOCITY_MM_S,
            MIN_LIDAR_SLIP_VELOCITY_MM_S, MAX_LIDAR_SLIP_VELOCITY_MM_S,
            5, " mm/s", "Object moving away from the palm faster than this counts as slip",
        )
        self.loop_palm_zone_spin = _make_spin(
            "palm_zone_mm", DEFAULT_PALM_ZONE_MAX_MM,
            MIN_PALM_ZONE_MAX_MM, MAX_PALM_ZONE_MAX_MM,
            5, " mm", "LiDAR slip is only used when the held object is farther from the palm "
            "than this (fingertip / top grasp)",
        )
        self.loop_palm_zone_spin.valueChanged.connect(self._on_palm_zone_changed)
        lidar_section = _section(
            "4 · LiDAR Slip (optional, top grasp)",
            "Only used when the checkbox is on. Leave off for side grasps.",
            [
                ("LiDAR Slip Speed", self.loop_slip_vel_spin),
                ("Use LiDAR Beyond", self.loop_palm_zone_spin),
            ],
        )
        lidar_section.layout().insertWidget(2, self.adv_lidar_slip_checkbox)
        layout.addWidget(lidar_section)

        actions = QHBoxLayout()
        actions.setSpacing(8)
        reset_btn = QPushButton("Reset Loop Defaults")
        reset_btn.setObjectName("Quick")
        reset_btn.clicked.connect(self._reset_loop_defaults)
        actions.addWidget(reset_btn)
        apply_btn = QPushButton("Save / Apply Loop")
        apply_btn.setObjectName("Primary")
        apply_btn.clicked.connect(self._apply_loop_calibration)
        actions.addWidget(apply_btn)
        layout.addLayout(actions)

        self.lidar_cal_note = QLabel(
            f"{LIDAR_I2C_BUS}: Connect Arduino to monitor live VL53L4CD distance and closed-loop status."
        )
        self.lidar_cal_note.setObjectName("Description")
        self.lidar_cal_note.setWordWrap(True)
        layout.addWidget(self.lidar_cal_note)
        return panel

    def _build_simple_control_page(
        self, positional_channels: list[int], continuous_channels: list[int]
    ) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(2, 8, 2, 8)
        layout.setSpacing(10)

        # 1. Gripper Control Panel
        smart_panel = QFrame()
        smart_panel.setObjectName("GripMasterPanel")
        smart_layout = QVBoxLayout(smart_panel)
        smart_layout.setContentsMargins(16, 12, 16, 12)
        smart_layout.setSpacing(10)

        top = QHBoxLayout()
        top.setSpacing(10)
        title = QLabel("Gripper")
        title.setObjectName("SectionTitle")
        top.addWidget(title)

        self.simple_ctrl_banner = QLabel(
            f"{GRIP_CONTROLLER_LABELS[0]}   |   Force Boost: +0 ADC"
        )
        self.simple_ctrl_banner.setObjectName("CtrlStateBanner")
        self.simple_ctrl_banner.setProperty("ctrlState", "0")
        top.addWidget(self.simple_ctrl_banner, 1)

        tare_btn = QPushButton("Tare FSRs [T]")
        tare_btn.setObjectName("Quick")
        tare_btn.setToolTip("Set current unloaded FSR readings as zero baseline")
        tare_btn.clicked.connect(self._tare_fsrs)
        top.addWidget(tare_btn)
        smart_layout.addLayout(top)

        btn_row = QHBoxLayout()
        btn_row.setSpacing(8)

        def _make_hero_btn(
            text: str, obj_name: str, stretch: int, tooltip: str | None = None
        ) -> QPushButton:
            btn = QPushButton(text)
            btn.setObjectName(obj_name)
            btn.setProperty("hero", True)
            btn.setStyleSheet("padding: 8px 12px; min-height: 22px;")
            btn.setFixedHeight(40)
            if tooltip:
                btn.setToolTip(tooltip)
            btn_row.addWidget(btn, stretch)
            return btn

        grip_btn = _make_hero_btn("Grip Object [G]", "Primary", 2)
        grip_btn.clicked.connect(self._trigger_auto_grip)

        arm_btn = _make_hero_btn(
            "Hold && Arm [H]",
            "Quick",
            2,
            "Stop manual motion and arm FSR Force Hold & Slip Detection on currently gripped object",
        )
        arm_btn.clicked.connect(self._arm_hold_and_slip)

        hold_close_btn = _make_hero_btn(
            "Hold to Close",
            "HoldForward",
            1,
            "Hold to manually close all 3 fingers; releasing auto-arms Force Hold / Slip Detection if FSRs touch",
        )
        hold_close_btn.pressed.connect(lambda: self._grip_hold_action("CLOSE_HOLD"))
        hold_close_btn.released.connect(lambda: self._grip_hold_action("RELEASE_HOLD"))

        hold_open_btn = _make_hero_btn(
            "Hold to Open",
            "HoldReverse",
            1,
            "Hold to manually open all 3 fingers; release to stop",
        )
        hold_open_btn.pressed.connect(lambda: self._grip_hold_action("OPEN_HOLD"))
        hold_open_btn.released.connect(lambda: self._grip_hold_action("STOP"))

        release_btn = _make_hero_btn(
            "Release [R]",
            "HoldReverse",
            1,
            "Opens all 3 fingers for the configured release duration",
        )
        release_btn.clicked.connect(self._trigger_timed_release)

        stop_btn = _make_hero_btn("Stop [Space]", "StopButton", 1)
        stop_btn.clicked.connect(self._stop_all_fingers)

        self.reset_lock_btn = _make_hero_btn(
            "Reset && Tare [X]",
            "Quick",
            1,
            "Stop locks palm-LiDAR Auto-Grip. Reset unlocks it and zeroes (tares) the FSRs, "
            "so remove the object from the fingers first",
        )
        self.reset_lock_btn.clicked.connect(self._reset_auto_grip_lock)
        self.reset_lock_btn.setEnabled(False)
        smart_layout.addLayout(btn_row)

        saved_force_hold_enabled = self.settings.value(
            "loop/force_hold_enabled", True, type=bool
        )
        saved_slip_enabled = self.settings.value(
            "loop/slip_detection_enabled",
            self.settings.value("loop/closed_loop_hold", True, type=bool),
            type=bool,
        )

        toggles = QHBoxLayout()
        toggles.setSpacing(10)
        self.auto_lidar_checkbox = QCheckBox("Auto-Grip (Palm LiDAR)")
        self.auto_lidar_checkbox.setToolTip(
            "When armed, closes automatically after an object stays within trigger distance for dwell time"
        )
        self.auto_lidar_checkbox.setChecked(
            self.settings.value("loop/auto_lidar", False, type=bool)
        )
        self.auto_lidar_checkbox.toggled.connect(self._toggle_auto_modes)
        toggles.addWidget(self.auto_lidar_checkbox)

        self.force_hold_checkbox = QCheckBox("FSR Force Hold (Target ±)")
        self.force_hold_checkbox.setToolTip(
            "Maintains target grip force within Target ± Range via calm micro-pulses"
        )
        self.force_hold_checkbox.setChecked(saved_force_hold_enabled)
        self.force_hold_checkbox.toggled.connect(self._apply_force_hold_toggle)
        toggles.addWidget(self.force_hold_checkbox)

        self.slip_detection_checkbox = QCheckBox("Slip Detection")
        self.slip_detection_checkbox.setToolTip(
            "When enabled, grips softly to Contact Thr and boosts force when Optical/LiDAR slip is confirmed"
        )
        self.slip_detection_checkbox.setChecked(saved_slip_enabled)
        self.slip_detection_checkbox.toggled.connect(self._apply_slip_toggle)
        self.closed_loop_checkbox = self.slip_detection_checkbox
        toggles.addWidget(self.slip_detection_checkbox)

        self.lidar_slip_checkbox = QCheckBox("LiDAR Slip")
        self.lidar_slip_checkbox.setToolTip(
            "Manually enable or disable VL53L4CD LiDAR during Slip Detection (Auto-Grip distance still works)"
        )
        self.lidar_slip_checkbox.setChecked(
            self.settings.value("loop/lidar_slip_enabled_v2", False, type=bool)
        )
        self.lidar_slip_checkbox.toggled.connect(self._on_lidar_slip_toggled)
        toggles.addWidget(self.lidar_slip_checkbox)
        toggles.addStretch(1)

        slip_zone_lbl = QLabel("Slip Sensor")
        slip_zone_lbl.setObjectName("SmallCaps")
        toggles.addWidget(slip_zone_lbl)

        self.slip_sensor_mode_combo = QComboBox()
        palm_mm = (
            self.loop_palm_zone_spin.value()
            if hasattr(self, "loop_palm_zone_spin")
            else DEFAULT_PALM_ZONE_MAX_MM
        )
        self.slip_sensor_mode_combo.addItem(self._format_auto_slip_mode_label(palm_mm), 0)
        self.slip_sensor_mode_combo.addItem(SLIP_SENSOR_MODES[1], 1)
        self.slip_sensor_mode_combo.addItem(SLIP_SENSOR_MODES[2], 2)
        self.slip_sensor_mode_combo.setToolTip(
            "Select slip sensor zone: Auto always keeps Palm Optical active and adds Fingertips LiDAR above Palm Optical Cutoff"
        )
        saved_slip_mode = self.settings.value("loop/slip_sensor_mode", 0, type=int)
        if saved_slip_mode not in SLIP_SENSOR_MODES:
            saved_slip_mode = 0
        mode_idx = self.slip_sensor_mode_combo.findData(saved_slip_mode)
        self.slip_sensor_mode_combo.setCurrentIndex(mode_idx if mode_idx >= 0 else 0)
        self.slip_sensor_mode_combo.setEnabled(self.lidar_slip_checkbox.isChecked())
        self.slip_sensor_mode_combo.currentIndexChanged.connect(
            self._on_slip_sensor_mode_changed
        )
        toggles.addWidget(self.slip_sensor_mode_combo)
        smart_layout.addLayout(toggles)
        layout.addWidget(smart_panel)

        # 2. Live Force & Slip (2 spacious side-by-side cards)
        sensor_row = QHBoxLayout()
        sensor_row.setSpacing(12)

        # Left: Finger Force (FSR)
        fsr_card = QFrame()
        fsr_card.setObjectName("Panel")
        fsr_layout = QVBoxLayout(fsr_card)
        fsr_layout.setContentsMargins(14, 12, 14, 12)
        fsr_layout.setSpacing(14)
        f_head = QHBoxLayout()
        f_head.setSpacing(8)
        f_title = QLabel("Finger Force (FSR)")
        f_title.setObjectName("Kicker")
        f_head.addWidget(f_title)
        f_head.addStretch(1)

        range_lbl = QLabel("Range ±")
        range_lbl.setObjectName("SmallCaps")
        f_head.addWidget(range_lbl)

        self.simple_target_range_spin = QSpinBox()
        self.simple_target_range_spin.setRange(
            MIN_FORCE_HOLD_DEADBAND, MAX_FORCE_HOLD_DEADBAND
        )
        self.simple_target_range_spin.setSingleStep(5)
        self.simple_target_range_spin.setSuffix(" ADC")
        self.simple_target_range_spin.setStyleSheet("padding: 2px 6px; min-height: 18px;")
        self.simple_target_range_spin.setValue(
            self.loop_deadband_spin.value()
            if hasattr(self, "loop_deadband_spin")
            else DEFAULT_FORCE_HOLD_DEADBAND
        )
        self.simple_target_range_spin.setToolTip(
            "Acceptable FSR band (± ADC) around target where finger motors stay completely still"
        )
        self.simple_target_range_spin.valueChanged.connect(
            self._on_simple_target_range_changed
        )
        f_head.addWidget(self.simple_target_range_spin)

        self.simple_band_label = QLabel("[125–175]")
        self.simple_band_label.setObjectName("SmallCaps")
        f_head.addWidget(self.simple_band_label)

        self.simple_boost_label = QLabel("Boost: +0")
        self.simple_boost_label.setObjectName("SmallCaps")
        f_head.addWidget(self.simple_boost_label)
        fsr_layout.addLayout(f_head)
        fsr_layout.addStretch(1)

        for ch in continuous_channels:
            row = QHBoxLayout()
            row.setSpacing(10)
            lbl = QLabel(SERVO_CHANNELS[ch])
            lbl.setObjectName("SmallCaps")
            lbl.setFixedWidth(88)
            row.addWidget(lbl)
            self.simple_fsr_name_labels[ch] = lbl
            self._update_simple_finger_drive_label(ch, DEFAULT_ANGLE)
            bar = QProgressBar()
            grip_limit = self._active_fsr_limit_for_channel(ch)
            bar.setRange(0, max(1, grip_limit))
            bar.setValue(0)
            bar.setTextVisible(False)
            bar.setProperty("fsrState", "0")
            row.addWidget(bar, 1)
            val_lbl = QLabel(f"0 / {grip_limit}")
            val_lbl.setObjectName("SmallCaps")
            val_lbl.setFixedWidth(84)
            val_lbl.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            row.addWidget(val_lbl)
            self.simple_fsr_bars[ch] = bar
            self.simple_fsr_labels[ch] = val_lbl
            fsr_layout.addLayout(row)
        fsr_layout.addStretch(1)
        sensor_row.addWidget(fsr_card, 1)

        # Right: Slip Guard & Palm LiDAR
        slip_lidar_card = QFrame()
        slip_lidar_card.setObjectName("Panel")
        sl_layout = QVBoxLayout(slip_lidar_card)
        sl_layout.setContentsMargins(14, 12, 14, 12)
        sl_layout.setSpacing(6)

        s_head = QHBoxLayout()
        s_head.setSpacing(8)
        s_title = QLabel("Slip Guard")
        s_title.setObjectName("Kicker")
        s_head.addWidget(s_title)
        s_head.addStretch(1)
        self.simple_opt_trust_label = self._make_opt_trust_label()
        s_head.addWidget(self.simple_opt_trust_label)
        self.simple_slip_badge = QLabel(SLIP_STATE_LABELS[0])
        self.simple_slip_badge.setObjectName("SlipState0")
        s_head.addWidget(self.simple_slip_badge)
        sl_layout.addLayout(s_head)

        self.simple_slip_bar = QProgressBar()
        self.simple_slip_bar.setRange(0, 100)
        self.simple_slip_bar.setValue(0)
        self.simple_slip_bar.setTextVisible(False)
        self.simple_slip_bar.setProperty("slipState", "0")
        sl_layout.addWidget(self.simple_slip_bar)

        self.simple_slip_label = QLabel("Evidence: 0% (Opt: still, LiDAR: still)")
        self.simple_slip_label.setObjectName("Description")
        sl_layout.addWidget(self.simple_slip_label)

        l_head = QHBoxLayout()
        l_head.setSpacing(8)
        l_title = QLabel("Palm Distance")
        l_title.setObjectName("Kicker")
        l_head.addWidget(l_title)
        l_head.addStretch(1)
        self.simple_lidar_label = QLabel("Distance: -- mm, Vel: 0 mm/s")
        self.simple_lidar_label.setObjectName("Description")
        l_head.addWidget(self.simple_lidar_label)
        self.simple_lidar_badge = QLabel(LIDAR_STATE_LABELS[3])
        self.simple_lidar_badge.setObjectName("LidarState3")
        l_head.addWidget(self.simple_lidar_badge)
        sl_layout.addLayout(l_head)

        self.simple_lidar_plot = DistanceHistoryWidget()
        self.simple_lidar_plot.setFixedHeight(64)
        sl_layout.addWidget(self.simple_lidar_plot)
        sensor_row.addWidget(slip_lidar_card, 1)
        layout.addLayout(sensor_row)

        # 3. Wrist & Arm
        arm_panel = QFrame()
        arm_panel.setObjectName("Panel")
        arm_layout = QVBoxLayout(arm_panel)
        arm_layout.setContentsMargins(16, 12, 16, 12)
        arm_layout.setSpacing(10)

        arm_head = QHBoxLayout()
        arm_head.setSpacing(8)
        arm_title = QLabel("Wrist & Arm")
        arm_title.setObjectName("SectionTitle")
        arm_head.addWidget(arm_title)
        arm_head.addStretch(1)

        home_btn = QPushButton("Home 90°")
        home_btn.setObjectName("PoseButton")
        home_btn.setToolTip(
            "Moves Wrist & Arm positional servos (Ch 0–4) to 90° without releasing gripped objects"
        )
        home_btn.clicked.connect(self._home_positional_servos)
        arm_head.addWidget(home_btn)

        for pose_idx in (1, 2, 3):
            p_btn = QPushButton(f"Pose {pose_idx} [{pose_idx}]")
            p_btn.setObjectName("PoseButton")
            p_btn.setToolTip(f"Load saved Pose {pose_idx} (Shortcut: {pose_idx})")
            p_btn.clicked.connect(lambda checked=False, idx=pose_idx: self._apply_arm_pose(idx))
            arm_head.addWidget(p_btn)

        save_lbl = QLabel("Save:")
        save_lbl.setObjectName("SmallCaps")
        arm_head.addWidget(save_lbl)
        for pose_idx in (1, 2, 3):
            s_btn = QPushButton(str(pose_idx))
            s_btn.setObjectName("Quick")
            s_btn.setFixedWidth(30)
            s_btn.setToolTip(f"Save current channels 0–4 angles into Pose {pose_idx}")
            s_btn.clicked.connect(lambda checked=False, idx=pose_idx: self._save_arm_pose(idx))
            arm_head.addWidget(s_btn)
        arm_layout.addLayout(arm_head)

        arm_body = QHBoxLayout()
        arm_body.setSpacing(20)

        wrist_box = QFrame()
        wrist_box.setObjectName("SubPanel")
        wrist_box.setFixedWidth(204)
        wrist_layout = QVBoxLayout(wrist_box)
        wrist_layout.setContentsMargins(12, 8, 12, 8)
        wrist_layout.setSpacing(6)

        wrist_head = QHBoxLayout()
        wrist_head.setSpacing(6)
        wrist_title = QLabel("Wrist (S01 · S02)")
        wrist_title.setObjectName("Kicker")
        wrist_head.addWidget(wrist_title)
        wrist_head.addStretch(1)
        wrist_center_btn = QPushButton("Center")
        wrist_center_btn.setObjectName("Quick")
        wrist_center_btn.setStyleSheet("padding: 3px 8px; min-height: 16px;")
        wrist_center_btn.setToolTip("Return Servo 01 and Servo 02 to 90°")
        wrist_center_btn.clicked.connect(self._center_wrist)
        wrist_head.addWidget(wrist_center_btn)
        wrist_layout.addLayout(wrist_head)

        self.simple_wrist_pad = WristJoystickWidget()
        self.simple_wrist_pad.setFixedSize(148, 148)
        self.simple_wrist_pad.angles_changed.connect(self._on_wrist_pad_moved)
        wrist_layout.addWidget(self.simple_wrist_pad, 0, Qt.AlignmentFlag.AlignCenter)

        self.simple_wrist_label = QLabel("S01: 090°   ·   S02: 090°")
        self.simple_wrist_label.setObjectName("SmallCaps")
        self.simple_wrist_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        wrist_layout.addWidget(self.simple_wrist_label)
        arm_body.addWidget(wrist_box)

        sliders_col = QVBoxLayout()
        sliders_col.setSpacing(14)
        self.pose_note = QLabel("Adjust wrist pad or arm sliders; press 1–3 to recall saved poses.")
        self.pose_note.setObjectName("Description")
        sliders_col.addWidget(self.pose_note)
        sliders_col.addStretch(1)

        arm_slider_channels = [
            ch for ch in positional_channels if ch not in WRIST_JOYSTICK_CHANNELS
        ]
        for ch in arm_slider_channels:
            s_row = QHBoxLayout()
            s_row.setSpacing(8)
            name_lbl = QLabel(SERVO_CHANNELS[ch])
            name_lbl.setObjectName("Kicker")
            name_lbl.setFixedWidth(74)
            s_row.addWidget(name_lbl)

            minus_btn = QPushButton("-5°")
            minus_btn.setObjectName("Nudge")
            minus_btn.setFixedWidth(40)
            minus_btn.clicked.connect(
                lambda checked=False, channel=ch: self._nudge_simple_servo(channel, -5)
            )
            s_row.addWidget(minus_btn)

            slider = QSlider(Qt.Orientation.Horizontal)
            slider.setRange(MIN_ANGLE, MAX_ANGLE)
            slider.setSingleStep(1)
            slider.setPageStep(10)
            slider.setValue(self.cards[ch].angle() if ch in self.cards else DEFAULT_ANGLE)
            slider.valueChanged.connect(
                lambda val, channel=ch: self._simple_slider_changed(channel, val)
            )
            s_row.addWidget(slider, 1)

            plus_btn = QPushButton("+5°")
            plus_btn.setObjectName("Nudge")
            plus_btn.setFixedWidth(40)
            plus_btn.clicked.connect(
                lambda checked=False, channel=ch: self._nudge_simple_servo(channel, 5)
            )
            s_row.addWidget(plus_btn)

            ang_lbl = QLabel(f"{slider.value():03d}°")
            ang_lbl.setObjectName("Angle")
            ang_lbl.setFixedWidth(46)
            ang_lbl.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            s_row.addWidget(ang_lbl)

            self.simple_sliders[ch] = slider
            self.simple_angle_labels[ch] = ang_lbl
            sliders_col.addLayout(s_row)

        sliders_col.addStretch(1)
        arm_body.addLayout(sliders_col, 1)
        arm_layout.addLayout(arm_body)

        layout.addWidget(arm_panel)
        layout.addStretch(1)
        return page

    def _build_calibration_card(self, channel: int) -> QFrame:
        continuous = channel in CONTINUOUS_SERVO_CHANNELS
        panel = QFrame()
        panel.setObjectName("CalibrationCard")
        panel.setProperty("continuous", continuous)
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(16, 14, 16, 14)
        layout.setSpacing(10)

        header = QHBoxLayout()
        header.setSpacing(8)
        number = QLabel(f"Ch {channel}, Pin {channel}")
        number.setObjectName("ChannelTag")
        header.addWidget(number)
        name = QLabel(SERVO_CHANNELS[channel])
        name.setObjectName("ServoName")
        header.addWidget(name)
        header.addStretch(1)
        type_badge = QLabel("360° continuous" if continuous else "180° positional")
        type_badge.setObjectName("TypeBadgeCont" if continuous else "TypeBadgePos")
        header.addWidget(type_badge)
        layout.addLayout(header)

        motion_panel = QFrame()
        motion_panel.setObjectName("MotionPanel")
        motion_layout = QVBoxLayout(motion_panel)
        motion_layout.setContentsMargins(10, 8, 10, 8)
        motion_layout.setSpacing(7)
        motion_header = QHBoxLayout()
        motion_title = QLabel("Motion Profile")
        motion_title.setObjectName("Kicker")
        motion_header.addWidget(motion_title)
        motion_header.addStretch(1)
        motion_enabled = QCheckBox("Enabled")
        motion_enabled.setToolTip(
            "When disabled, commands move directly to the requested target without ramping."
        )
        motion_enabled.setChecked(self.settings.value(
            f"motion/{channel}/enabled", True, type=bool
        ))
        motion_header.addWidget(motion_enabled)
        motion_layout.addLayout(motion_header)

        motion_fields = QHBoxLayout()
        motion_fields.setSpacing(8)
        speed_field = QVBoxLayout()
        speed_label = QLabel("Pulse rate" if continuous else "Max speed")
        speed_label.setObjectName("Description")
        speed_field.addWidget(speed_label)
        speed_box = QSpinBox()
        speed_box.setRange(MIN_MAX_SPEED_DEG_S, MAX_MAX_SPEED_DEG_S)
        speed_box.setSuffix(" cmd°/s" if continuous else " °/s")
        old_speed = self.settings.value(
            "motion/max_speed_deg_s", DEFAULT_MAX_SPEED_DEG_S, type=int
        )
        speed_box.setValue(self.settings.value(
            f"motion/{channel}/max_speed_deg_s", old_speed, type=int
        ))
        speed_box.setEnabled(motion_enabled.isChecked())
        speed_field.addWidget(speed_box)
        motion_fields.addLayout(speed_field)

        acceleration_field = QVBoxLayout()
        acceleration_label = QLabel("Pulse accel." if continuous else "Acceleration")
        acceleration_label.setObjectName("Description")
        acceleration_field.addWidget(acceleration_label)
        acceleration_box = QSpinBox()
        acceleration_box.setRange(
            MIN_ACCELERATION_DEG_S2, MAX_ACCELERATION_DEG_S2
        )
        acceleration_box.setSuffix(" cmd°/s²" if continuous else " °/s²")
        old_acceleration = self.settings.value(
            "motion/acceleration_deg_s2", DEFAULT_ACCELERATION_DEG_S2, type=int
        )
        acceleration_box.setValue(self.settings.value(
            f"motion/{channel}/acceleration_deg_s2", old_acceleration, type=int
        ))
        acceleration_box.setEnabled(motion_enabled.isChecked())
        acceleration_field.addWidget(acceleration_box)
        motion_fields.addLayout(acceleration_field)
        motion_fields.addStretch(1)
        motion_layout.addLayout(motion_fields)

        apply_profile = QPushButton("Apply Motion Profile")
        apply_profile.setObjectName("Quick")
        apply_profile.clicked.connect(
            lambda checked=False, ch=channel: self._apply_motion_profile(ch)
        )
        motion_layout.addWidget(apply_profile)
        motion_note = QLabel(
            "Disabled: target commands are sent directly, without a ramp."
            if not motion_enabled.isChecked()
            else (
                "This ramps the pulse command, not rotation RPM. Releasing the direction button stops immediately."
                if continuous
                else "Ramps the commanded angle and eases into the target."
            )
        )
        motion_note.setObjectName("Description")
        motion_note.setWordWrap(True)
        motion_layout.addWidget(motion_note)
        layout.addWidget(motion_panel)
        self.motion_enabled_boxes[channel] = motion_enabled
        self.motion_speed_spins[channel] = speed_box
        self.motion_acceleration_spins[channel] = acceleration_box
        self.motion_notes[channel] = motion_note
        motion_enabled.toggled.connect(
            lambda enabled, ch=channel: self._motion_enabled_changed(ch, enabled)
        )

        defaults = DEFAULT_CONTINUOUS_CALIBRATION_US if continuous else DEFAULT_CALIBRATION_US
        old_min = self.settings.value(f"servo/{channel}/min_us", defaults[0], type=int)
        old_max = self.settings.value(f"servo/{channel}/max_us", defaults[2], type=int)
        old_center = self.settings.value(f"servo/{channel}/center_us", (old_min + old_max) // 2, type=int)
        values = (old_min, old_center, old_max)
        migration_key = f"servo/{channel}/continuous_defaults_v3"
        if continuous and not self.settings.value(migration_key, False, type=bool):
            if values == DEFAULT_CALIBRATION_US:
                values = defaults
                for key, value in zip(("min_us", "center_us", "max_us"), values):
                    self.settings.setValue(f"servo/{channel}/{key}", value)
            self.settings.setValue(migration_key, True)
            self.settings.sync()

        pulse_panel = QFrame()
        pulse_panel.setObjectName("SubPanel")
        pulse_layout = QVBoxLayout(pulse_panel)
        pulse_layout.setContentsMargins(10, 8, 10, 8)
        pulse_layout.setSpacing(8)
        pulse_kicker = QLabel("Pulse Width Mapping (µs)")
        pulse_kicker.setObjectName("Kicker")
        pulse_layout.addWidget(pulse_kicker)

        row = QHBoxLayout()
        row.setSpacing(8)
        groups: list[QSpinBox] = []
        point_names = (
            ("Reverse (Min)", "Stop (Center)", "Forward (Max)")
            if continuous else ("0° (Min)", "90° (Center)", "180° (Max)")
        )
        for value, point_name in zip(values, point_names):
            group = QVBoxLayout()
            group.setSpacing(4)
            point_label = QLabel(point_name)
            point_label.setObjectName("SmallCaps")
            group.addWidget(point_label)
            box = QSpinBox()
            box.setRange(PULSE_MIN_ALLOWED_US, PULSE_MAX_ALLOWED_US)
            box.setSingleStep(CALIBRATION_STEP_US)
            box.setSuffix(" µs")
            box.setValue(max(PULSE_MIN_ALLOWED_US, min(PULSE_MAX_ALLOWED_US, value)))
            box.setToolTip(
                f"Allowed software range: {PULSE_MIN_ALLOWED_US}–{PULSE_MAX_ALLOWED_US} µs"
            )
            group.addWidget(box)
            row.addLayout(group)
            groups.append(box)
        pulse_layout.addLayout(row)
        self.cal_inputs[channel] = (groups[0], groups[1], groups[2])

        tests = QHBoxLayout()
        tests.setSpacing(6)
        test_buttons: list[QPushButton] = []
        for angle, text in zip((MIN_ANGLE, DEFAULT_ANGLE, MAX_ANGLE), point_names):
            button = QPushButton(f"Test {text.split(' ')[0]}")
            button.setObjectName("Quick")
            button.clicked.connect(
                lambda checked=False, ch=channel, value=angle: self._test_calibration_point(ch, value)
            )
            tests.addWidget(button)
            test_buttons.append(button)
        self.cal_test_buttons[channel] = (test_buttons[0], test_buttons[1], test_buttons[2])
        pulse_layout.addLayout(tests)
        layout.addWidget(pulse_panel)

        actions = QHBoxLayout()
        actions.setSpacing(8)
        reset_btn = QPushButton("Reset Defaults")
        reset_btn.setObjectName("Quick")
        reset_btn.setToolTip("Restore factory default µs values into the fields above")
        reset_btn.clicked.connect(
            lambda checked=False, ch=channel: self._reset_calibration_defaults(ch)
        )
        actions.addWidget(reset_btn)
        cancel = QPushButton("Cancel / 90°")
        cancel.setObjectName("Quick")
        cancel.clicked.connect(lambda checked=False, ch=channel: self._cancel_calibration(ch))
        actions.addWidget(cancel)
        save = QPushButton("Save / Apply")
        save.setObjectName("Primary")
        save.clicked.connect(lambda checked=False, ch=channel: self._apply_calibration(ch))
        actions.addWidget(save)
        layout.addLayout(actions)

        note = QLabel("Start values are a guide. Stop immediately if the servo buzzes or meets resistance.")
        note.setObjectName("Description")
        note.setWordWrap(True)
        self.cal_notes[channel] = note
        layout.addWidget(note)

        if continuous:
            layout.addWidget(self._build_fsr_calibration_panel(channel))

        return panel

    def _build_fsr_calibration_panel(self, channel: int) -> QFrame:
        fsr_panel = QFrame()
        fsr_panel.setObjectName("SubPanel")
        fsr_layout = QVBoxLayout(fsr_panel)
        fsr_layout.setContentsMargins(10, 8, 10, 8)
        fsr_layout.setSpacing(8)

        header = QHBoxLayout()
        header.setSpacing(8)
        pin_name = FSR_PINS.get(channel, "Analog")
        title = QLabel(f"FSR Sensor ({pin_name}) Force Limits")
        title.setObjectName("Kicker")
        header.addWidget(title)
        header.addStretch(1)

        enable_box = QCheckBox("FSR Enabled")
        enable_box.setToolTip(
            "Uncheck if this finger's FSR sensor is disconnected or broken (follows active fingers)"
        )
        enable_box.setChecked(
            self.settings.value(f"fsr/{channel}/enabled", True, type=bool)
        )
        header.addWidget(enable_box)

        invert_box = QCheckBox("Invert Close (Reverse = Close)")
        invert_box.setToolTip(
            "Check this if Reverse (0°) rather than Forward (180°) tightens this finger's tendon."
        )
        invert_box.setChecked(
            self.settings.value(f"fsr/{channel}/invert_close", False, type=bool)
        )
        header.addWidget(invert_box)
        fsr_layout.addLayout(header)

        fields = QHBoxLayout()
        fields.setSpacing(8)
        specs = (
            ("Contact Thr", "contact", DEFAULT_FSR_CONTACT_THRESHOLD),
            ("Grip Stop Thr", "grip", DEFAULT_FSR_GRIP_THRESHOLD),
            ("Max Safety Thr", "max", DEFAULT_FSR_MAX_THRESHOLD),
        )
        boxes: list[QSpinBox] = []
        for label_text, key, default_val in specs:
            col = QVBoxLayout()
            col.setSpacing(4)
            lbl = QLabel(label_text)
            lbl.setObjectName("SmallCaps")
            col.addWidget(lbl)
            spin = QSpinBox()
            spin.setRange(MIN_FSR_THRESHOLD, MAX_FSR_THRESHOLD)
            spin.setSingleStep(25)
            saved_val = self.settings.value(f"fsr/{channel}/{key}", default_val, type=int)
            spin.setValue(max(MIN_FSR_THRESHOLD, min(MAX_FSR_THRESHOLD, saved_val)))
            col.addWidget(spin)
            fields.addLayout(col)
            boxes.append(spin)
        fsr_layout.addLayout(fields)

        self.fsr_contact_spins[channel] = boxes[0]
        self.fsr_grip_spins[channel] = boxes[1]
        self.fsr_max_spins[channel] = boxes[2]
        self.fsr_invert_boxes[channel] = invert_box
        self.fsr_enable_boxes[channel] = enable_box
        enable_box.toggled.connect(
            lambda checked, ch=channel: self._on_fsr_enabled_toggled(ch, checked)
        )

        apply_btn = QPushButton("Apply FSR Settings")
        apply_btn.setObjectName("Quick")
        apply_btn.clicked.connect(
            lambda checked=False, ch=channel: self._apply_fsr_calibration(ch)
        )
        fsr_layout.addWidget(apply_btn)

        fsr_note = QLabel(f"Live {pin_name}: waiting for Arduino connection …")
        fsr_note.setObjectName("Description")
        fsr_note.setWordWrap(True)
        self.fsr_cal_notes[channel] = fsr_note
        fsr_layout.addWidget(fsr_note)

        if channel in self.cards:
            self.cards[channel].set_fsr_enabled_silent(enable_box.isChecked())
            self.cards[channel].update_fsr(
                0, 0, 0 if enable_box.isChecked() else 5, boxes[1].value()
            )

        return fsr_panel

    def _reset_calibration_defaults(self, channel: int) -> None:
        defaults = (
            DEFAULT_CONTINUOUS_CALIBRATION_US
            if channel in CONTINUOUS_SERVO_CHANNELS
            else DEFAULT_CALIBRATION_US
        )
        for box, value in zip(self.cal_inputs[channel], defaults):
            box.setValue(value)
        self.cal_notes[channel].setText(
            f"DEFAULTS LOADED ({defaults[0]} / {defaults[1]} / {defaults[2]} µs). "
            "CLICK SAVE / APPLY TO PERSIST."
        )

    def refresh_ports(self) -> None:
        previous = self.ports.currentData()
        self.ports.clear()
        ports = list(serial.tools.list_ports.comports())
        for port in ports:
            self.ports.addItem(f"{port.device}  ·  {port.description}", port.device)
        if not ports:
            self.ports.addItem("No serial port found", None)
        if previous:
            index = self.ports.findData(previous)
            if index >= 0:
                self.ports.setCurrentIndex(index)
        else:
            for index in range(self.ports.count()):
                path = self.ports.itemData(index) or ""
                if "usbmodem" in path or "usbserial" in path or "ttyACM" in path:
                    self.ports.setCurrentIndex(index)
                    break
        self.connect_button.setEnabled(self.ports.currentData() is not None and self.worker is None)

    def _toggle_connection(self) -> None:
        if self.worker is not None:
            self.connection_note.setText("Disconnecting…")
            self.connect_button.setEnabled(False)
            self.worker.stop(self._continuous_stop_commands())
            return
        port = self.ports.currentData()
        if not port:
            return
        self.arduino_ready = False
        self._last_error = ""
        self._reported_servo_count = None
        self._last_lidar_dist_mm = 0
        self._firmware_opt_trust_pct = None
        self._opt_trust_pct = 100
        self._synced_channels.clear()
        self._set_status("Waiting", "Connecting")
        self.connection_note.setText("Opening port and waiting for Arduino…")
        self.connect_button.setEnabled(False)
        self.ports.setEnabled(False)
        self.refresh_button.setEnabled(False)
        self.worker = SerialWorker(port, self)
        self.worker.port_opened.connect(self._port_opened)
        self.worker.ready.connect(self._arduino_is_ready)
        self.worker.received.connect(self._received)
        self.worker.failed.connect(self._failed)
        self.worker.finished.connect(self._worker_finished)
        self.worker.start()

    def _port_opened(self, port: str) -> None:
        self.connection_note.setText(f"Port open: {port}, waiting for READY…")
        self.connect_button.setText("Disconnect")
        self.connect_button.setObjectName("Disconnect")
        self._repolish(self.connect_button)
        self.connect_button.setEnabled(True)

    def _arduino_is_ready(self) -> None:
        if not self.worker or not self.worker.isRunning():
            return
        self.arduino_ready = True
        self._last_pong = time.monotonic()
        self._set_status("Good", "Connected")
        if (
            self._reported_servo_count is not None
            and self._reported_servo_count != len(SERVO_CHANNELS)
        ):
            self.connection_note.setText(
                f"Warning: Arduino reports {self._reported_servo_count} servos, "
                f"app expects {len(SERVO_CHANNELS)}. Re-upload firmware."
            )
        else:
            self.connection_note.setText("Arduino ready. Servo and sensor telemetry active.")
        for channel in self.cards:
            low, center, high = self._valid_servo_calibration(channel)
            self.worker.send(set_calibration(channel, low, center, high))
            self.worker.send(set_motion_profile(
                channel,
                self.motion_enabled_boxes[channel].isChecked(),
                self.motion_speed_spins[channel].value(),
                self.motion_acceleration_spins[channel].value(),
            ))
            if channel in CONTINUOUS_SERVO_CHANNELS:
                self.cards[channel].set_angle(DEFAULT_ANGLE)
                self.pending[channel] = DEFAULT_ANGLE
            elif channel not in self._synced_channels:
                self.pending[channel] = self.cards[channel].angle()
        self.worker.send(
            set_auto_modes(
                self.auto_lidar_checkbox.isChecked(),
                self.slip_detection_checkbox.isChecked(),
                self.force_hold_checkbox.isChecked(),
                self._slip_sensor_mode(),
            )
        )
        self._applied_lidar_slip_enabled = self.lidar_slip_checkbox.isChecked()
        self._applied_opt_min_trust_pct = max(
            MIN_OPT_MIN_TRUST_PCT,
            min(MAX_OPT_MIN_TRUST_PCT, self.opt_min_trust_spin.value()),
        )
        self.worker.send(
            set_slip_evidence_config(
                self._applied_slip_evidence_mode,
                self._applied_slip_hits,
                self._applied_slip_window_ms,
                self._applied_lidar_slip_enabled,
                self._applied_opt_min_trust_pct,
            )
        )
        self.worker.send(set_fsr_guard(self.fsr_guard_checkbox.isChecked()))
        self._latest_fsr = {
            ch: (0, 0, 0 if self._is_fsr_enabled(ch) else 5)
            for ch in CONTINUOUS_SERVO_CHANNELS
        }
        for finger_index, channel in enumerate(CONTINUOUS_SERVO_CHANNELS):
            contact, grip, max_thr, invert, enabled = self._valid_fsr_values(channel)
            self._applied_fsr_thresholds[channel] = (contact, grip, max_thr)
            self.worker.send(
                set_fsr_calibration(finger_index, contact, grip, max_thr, invert, enabled)
            )
        self._refresh_fsr_target_limits()
        self._applied_opt_motion_thr = self.opt_motion_spin.value()
        self._applied_opt_squal_thr = self.opt_squal_spin.value()
        self._applied_opt_window = self.opt_window_spin.value()
        self._applied_opt_divisor = self.opt_divisor_spin.value()
        self._applied_opt_smoothing_pct = self.opt_smoothing_spin.value()
        self.opt_mag_bar.setRange(0, max(1, self._applied_opt_motion_thr))
        self.worker.send(
            set_optical_calibration(
                self._applied_opt_motion_thr,
                self._applied_opt_squal_thr,
                self._applied_opt_window,
                self._applied_opt_divisor,
                self._applied_opt_smoothing_pct,
                self.opt_creep_spin.value(),
            )
        )
        self._applied_opt_creep_counts = self.opt_creep_spin.value()
        self.worker.send(set_optical_led(self.opt_led_checkbox.isChecked()))
        self._applied_grip_timeout_s = self.loop_grip_timeout_spin.value()
        self._applied_target_range_adc = self.loop_deadband_spin.value()
        self._applied_loop_config = (
            self.loop_trigger_spin.value(),
            self.loop_dwell_spin.value(),
            self.loop_slip_vel_spin.value(),
            self.loop_release_spin.value(),
            self.loop_boost_spin.value(),
            self._applied_target_range_adc,
            int(round(self._applied_grip_timeout_s * 1000)),
            self.loop_slip_speed_spin.value(),
            DEFAULT_SLIP_CONFIRM_MS,
            self.loop_palm_zone_spin.value(),
        )
        self.worker.send(set_lidar_and_loop_config(*self._applied_loop_config))
        self.worker.send(self._slip_boost_command())
        self._flush_pending()

    def _apply_motion_profile(self, channel: int) -> None:
        enabled = self.motion_enabled_boxes[channel].isChecked()
        speed = self.motion_speed_spins[channel].value()
        acceleration = self.motion_acceleration_spins[channel].value()
        self.settings.setValue(f"motion/{channel}/enabled", enabled)
        self.settings.setValue(f"motion/{channel}/max_speed_deg_s", speed)
        self.settings.setValue(f"motion/{channel}/acceleration_deg_s2", acceleration)
        self.settings.sync()
        if self.settings.status() != QSettings.Status.NoError:
            self.motion_notes[channel].setText("Could not save this motion profile.")
            return
        if self.arduino_ready and self.worker:
            self.worker.send(set_motion_profile(channel, enabled, speed, acceleration))
            self.motion_notes[channel].setText(self._motion_profile_message(
                channel, enabled, speed, acceleration, active=True
            ))
        else:
            self.motion_notes[channel].setText(self._motion_profile_message(
                channel, enabled, speed, acceleration, active=False
            ))

    def _motion_enabled_changed(self, channel: int, enabled: bool) -> None:
        self.motion_speed_spins[channel].setEnabled(enabled)
        self.motion_acceleration_spins[channel].setEnabled(enabled)
        self._apply_motion_profile(channel)

    @staticmethod
    def _motion_profile_message(
        channel: int, enabled: bool, speed: int, acceleration: int, active: bool
    ) -> str:
        status = "Active" if active else "Saved for the next connection"
        if not enabled:
            return f"{status}: motion ramp disabled; targets are sent directly."
        if channel in CONTINUOUS_SERVO_CHANNELS:
            unit = "cmd°/s pulse rate"
            acceleration_unit = "cmd°/s² pulse acceleration"
        else:
            unit = "°/s max speed"
            acceleration_unit = "°/s² acceleration"
        return (
            f"{status}: {speed} {unit}, {acceleration} {acceleration_unit}."
        )

    def _heartbeat(self) -> None:
        if not self.worker or not self.arduino_ready:
            return
        self.worker.send("PING\n")
        if time.monotonic() - self._last_pong > 4.0:
            self._set_status("Bad", "■ NO RESPONSE")
            self.connection_note.setText(
                "ARDUINO IS NOT RESPONDING TO PING. DISCONNECT AND RECONNECT."
            )
            for card in self.cards.values():
                card.set_offline()

    def _apply_calibration(self, channel: int) -> None:
        low, center, high = self._calibration_values(channel)
        error = ServoCalibration(low, center, high).validate()
        if error:
            self.cal_notes[channel].setText(f"ERROR: {error}")
            return
        if (
            self.arduino_ready
            and channel in CONTINUOUS_SERVO_CHANNELS
            and self.cards[channel].angle() != DEFAULT_ANGLE
        ):
            self.cal_notes[channel].setText("STOP THE CONTINUOUS SERVO BEFORE CALIBRATING.")
            return
        for key, value in zip(("min_us", "center_us", "max_us"), (low, center, high)):
            self.settings.setValue(f"servo/{channel}/{key}", value)
        self.settings.sync()
        if self.settings.status() != QSettings.Status.NoError:
            self.cal_notes[channel].setText("COULD NOT SAVE THE CALIBRATION.")
            return
        if self.arduino_ready and self.worker:
            target_angle = (
                DEFAULT_ANGLE
                if channel in CONTINUOUS_SERVO_CHANNELS
                else self.cards[channel].angle()
            )
            self.worker.send(set_calibration(channel, low, center, high))
            self.worker.send(set_angle(channel, target_angle))
            self.cal_notes[channel].setText(f"ACTIVE: {low} / {center} / {high} µs.")
        else:
            self.cal_notes[channel].setText(
                f"SAVED: {low} / {center} / {high} µs. SENT NEXT TIME ARDUINO CONNECTS."
            )

    def _calibration_values(self, channel: int) -> tuple[int, int, int]:
        boxes = self.cal_inputs[channel]
        return boxes[0].value(), boxes[1].value(), boxes[2].value()

    def _valid_servo_calibration(self, channel: int) -> tuple[int, int, int]:
        low, center, high = self._calibration_values(channel)
        if ServoCalibration(low, center, high).validate() is None:
            return low, center, high
        defaults = (
            DEFAULT_CONTINUOUS_CALIBRATION_US
            if channel in CONTINUOUS_SERVO_CHANNELS
            else DEFAULT_CALIBRATION_US
        )
        saved = (
            self.settings.value(f"servo/{channel}/min_us", defaults[0], type=int),
            self.settings.value(f"servo/{channel}/center_us", defaults[1], type=int),
            self.settings.value(f"servo/{channel}/max_us", defaults[2], type=int),
        )
        if ServoCalibration(*saved).validate() is None:
            return saved
        return defaults

    @staticmethod
    def _is_valid_fsr_thresholds(contact: int, grip: int, max_thr: int) -> bool:
        return MIN_FSR_THRESHOLD <= contact < grip < max_thr <= MAX_FSR_THRESHOLD

    @classmethod
    def _valid_fsr_thresholds(
        cls, contact: int, grip: int, max_thr: int
    ) -> tuple[int, int, int]:
        if cls._is_valid_fsr_thresholds(contact, grip, max_thr):
            return contact, grip, max_thr
        return (
            DEFAULT_FSR_CONTACT_THRESHOLD,
            DEFAULT_FSR_GRIP_THRESHOLD,
            DEFAULT_FSR_MAX_THRESHOLD,
        )

    def _valid_fsr_values(self, channel: int) -> tuple[int, int, int, bool, bool]:
        contact, grip, max_thr, invert, enabled = self._fsr_values(channel)
        if not self._is_valid_fsr_thresholds(contact, grip, max_thr):
            applied = self._applied_fsr_thresholds.get(channel)
            if applied is not None and self._is_valid_fsr_thresholds(*applied):
                contact, grip, max_thr = applied
            else:
                saved = (
                    self.settings.value(
                        f"fsr/{channel}/contact", DEFAULT_FSR_CONTACT_THRESHOLD, type=int
                    ),
                    self.settings.value(
                        f"fsr/{channel}/grip", DEFAULT_FSR_GRIP_THRESHOLD, type=int
                    ),
                    self.settings.value(
                        f"fsr/{channel}/max", DEFAULT_FSR_MAX_THRESHOLD, type=int
                    ),
                )
                contact, grip, max_thr = self._valid_fsr_thresholds(*saved)
        return contact, grip, max_thr, invert, enabled

    def _is_fsr_enabled(self, channel: int) -> bool:
        if channel in self.fsr_enable_boxes:
            return self.fsr_enable_boxes[channel].isChecked()
        return self.settings.value(f"fsr/{channel}/enabled", True, type=bool)

    def _on_fsr_enabled_toggled(self, channel: int, enabled: bool) -> None:
        if channel in self.fsr_enable_boxes:
            box = self.fsr_enable_boxes[channel]
            box.blockSignals(True)
            box.setChecked(enabled)
            box.blockSignals(False)
        if channel in self.cards:
            self.cards[channel].set_fsr_enabled_silent(enabled)
        self._latest_fsr[channel] = (0, 0, 0 if enabled else 5)
        if channel in self.simple_fsr_bars:
            bar = self.simple_fsr_bars[channel]
            bar.setProperty("fsrState", "0" if enabled else "5")
            self._repolish(bar)
        self._apply_fsr_calibration(channel)

    def _fsr_values(self, channel: int) -> tuple[int, int, int, bool, bool]:
        return (
            self.fsr_contact_spins[channel].value(),
            self.fsr_grip_spins[channel].value(),
            self.fsr_max_spins[channel].value(),
            self.fsr_invert_boxes[channel].isChecked(),
            self._is_fsr_enabled(channel),
        )

    def _apply_fsr_calibration(self, channel: int) -> None:
        contact, grip, max_thr, invert, enabled = self._fsr_values(channel)
        if not self._is_valid_fsr_thresholds(contact, grip, max_thr):
            self.fsr_cal_notes[channel].setText(
                f"ERROR: Must satisfy {MIN_FSR_THRESHOLD} <= CONTACT < GRIP STOP < MAX <= {MAX_FSR_THRESHOLD}."
            )
            return
        self.settings.setValue(f"fsr/{channel}/contact", contact)
        self.settings.setValue(f"fsr/{channel}/grip", grip)
        self.settings.setValue(f"fsr/{channel}/max", max_thr)
        self.settings.setValue(f"fsr/{channel}/invert_close", invert)
        self.settings.setValue(f"fsr/{channel}/enabled", enabled)
        self.settings.sync()
        if self.settings.status() != QSettings.Status.NoError:
            self.fsr_cal_notes[channel].setText("COULD NOT SAVE FSR SETTINGS.")
            return
        self._applied_fsr_thresholds[channel] = (contact, grip, max_thr)
        self._refresh_fsr_target_limits()
        self._update_simple_finger_drive_label(channel)
        finger_index = CONTINUOUS_SERVO_CHANNELS.index(channel)
        suffix = (
            (" (Inverted close)" if invert else "")
            + ("" if enabled else " (FSR OFF — follow mode)")
        )
        if self.arduino_ready and self.worker:
            self.worker.send(
                set_fsr_calibration(finger_index, contact, grip, max_thr, invert, enabled)
            )
            self.fsr_cal_notes[channel].setText(
                f"ACTIVE: Contact {contact} / Stop {grip} / Max {max_thr}{suffix}"
            )
        else:
            self.fsr_cal_notes[channel].setText(
                f"SAVED: Contact {contact} / Stop {grip} / Max {max_thr}{suffix}. Sent on next connect."
            )

    def _active_fsr_limit_for_channel(self, channel: int) -> int:
        contact, grip, _ = self._applied_fsr_thresholds.get(
            channel,
            (
                self.fsr_contact_spins[channel].value()
                if channel in self.fsr_contact_spins
                else DEFAULT_FSR_CONTACT_THRESHOLD,
                self.fsr_grip_spins[channel].value()
                if channel in self.fsr_grip_spins
                else DEFAULT_FSR_GRIP_THRESHOLD,
                self.fsr_max_spins[channel].value()
                if channel in self.fsr_max_spins
                else DEFAULT_FSR_MAX_THRESHOLD,
            ),
        )
        return contact if self.slip_detection_checkbox.isChecked() else grip

    def _update_simple_finger_drive_label(
        self, channel: int, angle: int | None = None
    ) -> None:
        """Update Tab 0 finger label with live drive direction (▲/▼) or invert (↺) badge."""
        lbl = self.simple_fsr_name_labels.get(channel)
        if lbl is None:
            return
        base = SERVO_CHANNELS.get(channel, f"Ch {channel}")
        cmd_angle = (
            int(angle)
            if angle is not None
            else (
                self.cards[channel].angle()
                if channel in self.cards
                else DEFAULT_ANGLE
            )
        )
        inverted = (
            channel in self.fsr_invert_boxes
            and self.fsr_invert_boxes[channel].isChecked()
        )
        if cmd_angle == DEFAULT_ANGLE:
            suffix = " ↺" if inverted else ""
        else:
            closing = (
                cmd_angle < DEFAULT_ANGLE
                if inverted
                else cmd_angle > DEFAULT_ANGLE
            )
            suffix = " ▲" if closing else " ▼"
        lbl.setText(f"{base}{suffix}")
        lbl.setToolTip(
            "▲ = Tightening (closing), ▼ = Releasing (opening), ↺ = Invert Close active"
        )

    def _max_fsr_threshold(self, channel: int) -> int:
        if channel in self._applied_fsr_thresholds:
            return self._applied_fsr_thresholds[channel][2]
        if channel in self.fsr_max_spins:
            return self.fsr_max_spins[channel].value()
        return DEFAULT_FSR_MAX_THRESHOLD

    def _compute_fsr_optical_trust_pct(self) -> int:
        """Compute local under-target FSR optical slip trust (min_floor..100%)."""
        min_floor_pct = max(
            MIN_OPT_MIN_TRUST_PCT,
            min(MAX_OPT_MIN_TRUST_PCT, int(self._applied_opt_min_trust_pct)),
        )
        min_floor = min_floor_pct / 100.0
        slip_box = getattr(self, "slip_detection_checkbox", None)
        if (slip_box is not None and not slip_box.isChecked()) or min_floor >= 1.0:
            return 100
        tol = max(10, int(self._applied_target_range_adc))
        trusts: list[float] = []
        for ch in CONTINUOUS_SERVO_CHANNELS:
            net, _, state = self._latest_fsr.get(ch, (0, 0, 0))
            if not self._is_fsr_enabled(ch) or state in (4, 5):
                continue
            if self._ctrl_state != 3 and net <= 0:
                continue
            max_thr = self._max_fsr_threshold(ch)
            active_limit = min(
                max_thr, self._active_fsr_limit_for_channel(ch) + self._slip_force_boost
            )
            if net >= active_limit:
                f_trust = 1.0
            elif net >= active_limit - tol:
                f_trust = max(
                    min_floor, 1.0 - 0.10 * ((active_limit - net) / tol)
                )
            else:
                low_edge = active_limit - tol
                deficit = low_edge - net
                falloff = max(25, low_edge)
                frac = min(1.0, deficit / falloff)
                start_trust = max(min_floor, 0.90)
                f_trust = start_trust - (start_trust - min_floor) * frac
            trusts.append(max(min_floor, min(1.0, f_trust)))
        if not trusts:
            return 100
        combined = 0.45 * (sum(trusts) / len(trusts)) + 0.55 * min(trusts)
        return max(int(round(min_floor * 100)), min(100, int(round(combined * 100))))

    def _effective_opt_trust_pct(self) -> int:
        """Return firmware optical trust when provided, else local FSR-proximity trust."""
        if self._firmware_opt_trust_pct is not None:
            return self._firmware_opt_trust_pct
        return self._compute_fsr_optical_trust_pct()

    def _refresh_fsr_target_limits(self) -> None:
        tol = self._applied_target_range_adc
        enabled_ranges: list[tuple[int, int]] = []
        for ch in CONTINUOUS_SERVO_CHANNELS:
            max_thr = self._max_fsr_threshold(ch)
            active_limit = min(
                max_thr, self._active_fsr_limit_for_channel(ch) + self._slip_force_boost
            )
            net, raw, state = self._latest_fsr.get(ch, (0, 0, 0))
            disabled = not self._is_fsr_enabled(ch) or state == 5
            eff_state = 5 if disabled else state
            low_acc = max(0, active_limit - tol)
            high_acc = min(max_thr, active_limit + tol)
            if not disabled:
                enabled_ranges.append((low_acc, high_acc))
            if ch in self.cards:
                self.cards[ch].update_fsr(net, raw, eff_state, active_limit)
            if ch in self.simple_fsr_bars and ch in self.simple_fsr_labels:
                bar = self.simple_fsr_bars[ch]
                bar.setRange(0, max(1, active_limit))
                if disabled:
                    bar.setValue(0)
                    bar.setToolTip("FSR disabled (follows active fingers)")
                    self.simple_fsr_labels[ch].setText("FSR OFF")
                else:
                    bar.setValue(max(0, min(net, active_limit)))
                    bar.setToolTip(
                        f"Acceptable Force Range: {low_acc}–{high_acc} ADC (±{tol} around {active_limit})"
                    )
                    self.simple_fsr_labels[ch].setText(f"{net} / {active_limit}")
        if hasattr(self, "simple_band_label"):
            if not enabled_ranges:
                self.simple_band_label.setText(f"±{tol}")
                self.simple_band_label.setToolTip("No FSR enabled")
            elif len(set(enabled_ranges)) == 1:
                lo, hi = enabled_ranges[0]
                self.simple_band_label.setText(f"[{lo}–{hi}]")
                self.simple_band_label.setToolTip(
                    f"Acceptable target window: {lo}–{hi} ADC (±{tol})"
                )
            else:
                self.simple_band_label.setText(f"±{tol}")
                self.simple_band_label.setToolTip(
                    "Acceptable target windows: "
                    + ", ".join(f"{lo}–{hi}" for lo, hi in enabled_ranges)
                )
        self._refresh_slip_summary_labels()

    def _trigger_auto_grip(self) -> None:
        if not self.arduino_ready or not self.worker:
            self.grip_master_status.setText("CONNECT THE ARDUINO BEFORE STARTING AUTO-GRIP.")
            self._set_ctrl_banner(0, 0, "CONNECT ARDUINO FIRST")
            return
        self._grip_sync_active = True
        for ch in CONTINUOUS_SERVO_CHANNELS:
            self.pending.pop(ch, None)
        self.worker.send(grip_command("START"))
        if self.slip_detection_checkbox.isChecked():
            self.grip_master_status.setText(
                "AUTO-GRIP ACTIVE: Closing fingers softly to Contact Thr, then arming calm hold …"
            )
        elif self.force_hold_checkbox.isChecked():
            self.grip_master_status.setText(
                "AUTO-GRIP ACTIVE: Closing fingers to Grip Stop Thr, then arming FSR Force Hold …"
            )
        else:
            self.grip_master_status.setText(
                "AUTO-GRIP ACTIVE: Closing fingers to Grip Stop Thr (Force Hold & Slip OFF) …"
            )
        self._set_ctrl_banner(2, self._slip_force_boost)

    def _arm_hold_and_slip(self) -> None:
        if not self.arduino_ready or not self.worker:
            self.grip_master_status.setText(
                "CONNECT THE ARDUINO BEFORE ARMING FORCE HOLD & SLIP."
            )
            self._set_ctrl_banner(0, 0, "CONNECT ARDUINO FIRST")
            return
        self._grip_sync_active = False
        for ch in CONTINUOUS_SERVO_CHANNELS:
            self.pending.pop(ch, None)
            if ch in self.cards:
                self.cards[ch].sync_continuous_state(DEFAULT_ANGLE)
        self.worker.send(grip_command("ARM"))
        self.grip_master_status.setText(
            "ARMING HOLD ON CURRENT GRIP: Checking FSR contact to engage Force Hold / Slip Detection …"
        )

    def _trigger_timed_release(self) -> None:
        if not self.arduino_ready or not self.worker:
            self.grip_master_status.setText("CONNECT THE ARDUINO BEFORE RELEASING.")
            self._set_ctrl_banner(0, 0, "CONNECT ARDUINO FIRST")
            return
        self._grip_sync_active = True
        for ch in CONTINUOUS_SERVO_CHANNELS:
            self.pending.pop(ch, None)
        self.worker.send(grip_command("RELEASE"))
        self.grip_master_status.setText(
            f"RELEASING OBJECT: Opening all 3 fingers for {self.loop_release_spin.value()} ms …"
        )
        self._set_ctrl_banner(4, 0)

    def _refresh_holding_status_text(self) -> None:
        slip_on = self.slip_detection_checkbox.isChecked()
        force_on = self.force_hold_checkbox.isChecked()
        if slip_on and force_on:
            self.grip_master_status.setText(
                "FSR CONTACT LOCKED — FORCE HOLD + SLIP DETECTION ARMED: "
                "Maintaining grip force and reacting to Optical + LiDAR slip."
            )
        elif force_on:
            self.grip_master_status.setText(
                "FSR CONTACT LOCKED — FSR FORCE HOLD ARMED (Slip Detection OFF): "
                "Maintaining target grip force via micro-pulses."
            )
        elif slip_on:
            self.grip_master_status.setText(
                "FSR CONTACT LOCKED — SLIP DETECTION ARMED (Force Hold OFF): "
                "Calm tightening on Optical + LiDAR slip."
            )
        else:
            self.grip_master_status.setText(
                "FSR CONTACT LOCKED — FORCE HOLD ARMED: "
                "Maintaining target grip force via micro-pulses."
            )

    def _apply_force_hold_toggle(self, enabled: bool) -> None:
        if self._ctrl_state == 3:
            if not enabled and not self.slip_detection_checkbox.isChecked():
                self._set_ctrl_banner(0, 0)
            else:
                self._refresh_holding_status_text()
        self._toggle_auto_modes()

    def _apply_slip_toggle(self, enabled: bool) -> None:
        self._firmware_opt_trust_pct = None
        if not enabled:
            self._slip_force_boost = 0
            self._update_slip_display(0, 7, False, False)
            if self._ctrl_state == 3:
                if self.force_hold_checkbox.isChecked():
                    self._set_ctrl_banner(3, 0)
                    self._refresh_holding_status_text()
                else:
                    self._set_ctrl_banner(0, 0)
        else:
            if not self.arduino_ready:
                self._update_slip_display(0, 0, False, False)
            elif self._ctrl_state == 3:
                self._update_slip_display(0, 1, False, False)
            else:
                self._update_slip_display(0, 8, False, False)
            if self._ctrl_state == 3 and (
                self.force_hold_checkbox.isChecked()
                or self.slip_detection_checkbox.isChecked()
            ):
                self._refresh_holding_status_text()
        self._refresh_fsr_target_limits()
        self._toggle_auto_modes()

    @staticmethod
    def _format_auto_slip_mode_label(palm_mm: int) -> str:
        return f"Auto (≤{palm_mm} mm Opt / >{palm_mm} mm LiDAR)"

    def _slip_sensor_mode(self) -> int:
        if hasattr(self, "slip_sensor_mode_combo"):
            data = self.slip_sensor_mode_combo.currentData()
            if isinstance(data, int) and data in SLIP_SENSOR_MODES:
                return data
        return 0

    def _boost_label_text(self) -> str:
        text = f"Boost: +{self._slip_force_boost}"
        return f"{text} (locked)" if self._decay_locked else text

    def _slip_boost_command(self) -> str:
        return set_slip_boost_config(
            self.loop_boost_interval_spin.value(),
            self.loop_max_boost_spin.value(),
            self.loop_decay_step_spin.value(),
            self.loop_decay_interval_spin.value(),
            self.loop_decay_delay_spin.value(),
            self.loop_fast_mult_spin.value(),
            self.loop_repeat_bonus_spin.value(),
            self.loop_relock_move_spin.value(),
            self.loop_arm_pause_spin.value(),
        )

    def _active_slip_zone_label(self) -> str:
        if hasattr(self, "lidar_slip_checkbox") and not self.lidar_slip_checkbox.isChecked():
            return "Palm (Optical · LiDAR OFF)"
        mode = self._slip_sensor_mode()
        if mode == 1:
            return "Palm (Optical)"
        if mode == 2:
            return "Fingertips (LiDAR)"
        palm_mm = (
            self.loop_palm_zone_spin.value()
            if hasattr(self, "loop_palm_zone_spin")
            else DEFAULT_PALM_ZONE_MAX_MM
        )
        if (
            self._lidar_state == 3
            or self._last_lidar_dist_mm <= 0
            or self._last_lidar_dist_mm <= palm_mm
        ):
            return "Palm (Optical)"
        return "Fingertips (LiDAR)"

    def _refresh_slip_summary_labels(self) -> None:
        opt_txt = "moving" if self._slip_optical_active else "still"
        lidar_off = (
            hasattr(self, "lidar_slip_checkbox")
            and not self.lidar_slip_checkbox.isChecked()
        )
        lidar_txt = "disabled" if lidar_off else ("moving" if self._slip_lidar_active else "still")
        zone_txt = self._active_slip_zone_label()
        summary_text = (
            f"Evidence: {self._slip_confidence}% · Zone: {zone_txt} "
            f"(Opt: {opt_txt}, LiDAR: {lidar_txt})"
        )
        for lbl_attr in ("simple_slip_label", "adv_slip_label"):
            lbl = getattr(self, lbl_attr, None)
            if lbl is not None:
                lbl.setText(summary_text)
        self._opt_trust_pct = self._effective_opt_trust_pct()
        trust_text = f"Opt Trust: {self._opt_trust_pct}%"
        for lbl_attr in ("simple_opt_trust_label", "adv_opt_trust_label"):
            lbl = getattr(self, lbl_attr, None)
            if lbl is not None:
                lbl.setText(trust_text)

    def _sync_opt_min_trust_spins(self, val: int, source: QSpinBox | None = None) -> None:
        """Keep the Optical and Loop Min Opt Trust spinboxes synchronized."""
        for attr in ("opt_min_trust_spin",):
            spin = getattr(self, attr, None)
            if spin is not None and spin is not source and spin.value() != val:
                spin.blockSignals(True)
                spin.setValue(val)
                spin.blockSignals(False)

    def _on_lidar_slip_toggled(self, enabled: bool) -> None:
        for attr in ("lidar_slip_checkbox", "adv_lidar_slip_checkbox"):
            box = getattr(self, attr, None)
            if box is not None:
                box.blockSignals(True)
                box.setChecked(enabled)
                box.blockSignals(False)
        if hasattr(self, "slip_sensor_mode_combo"):
            self.slip_sensor_mode_combo.setEnabled(enabled)
        self._applied_lidar_slip_enabled = enabled
        self.settings.setValue("loop/lidar_slip_enabled_v2", enabled)
        self.settings.sync()
        self._refresh_slip_summary_labels()
        if self.arduino_ready and self.worker:
            self.worker.send(
                set_slip_evidence_config(
                    self._applied_slip_evidence_mode,
                    self._applied_slip_hits,
                    self._applied_slip_window_ms,
                    self._applied_lidar_slip_enabled,
                    self._applied_opt_min_trust_pct,
                )
            )
            self.lidar_cal_note.setText(
                "ACTIVE: LiDAR Slip "
                + ("ENABLED (auto/zone rules apply)." if enabled else "MANUALLY DISABLED (Optical only).")
            )

    def _on_simple_target_range_changed(self, value: int) -> None:
        self._applied_target_range_adc = value
        if hasattr(self, "loop_deadband_spin"):
            self.loop_deadband_spin.blockSignals(True)
            self.loop_deadband_spin.setValue(value)
            self.loop_deadband_spin.blockSignals(False)
        self.settings.setValue("loop/hold_deadband", value)
        self.settings.sync()
        self._refresh_fsr_target_limits()
        cfg = list(self._applied_loop_config)
        if len(cfg) >= 10:
            cfg[5] = value
            self._applied_loop_config = tuple(cfg)
        if self.arduino_ready and self.worker and len(self._applied_loop_config) >= 10:
            self.worker.send(set_lidar_and_loop_config(*self._applied_loop_config))
            self.lidar_cal_note.setText(
                f"ACTIVE: Acceptable FSR Target Range updated to ±{value} ADC."
            )

    def _on_palm_zone_changed(self, palm_mm: int) -> None:
        if hasattr(self, "slip_sensor_mode_combo"):
            self.slip_sensor_mode_combo.setItemText(
                0, self._format_auto_slip_mode_label(palm_mm)
            )
        self._refresh_slip_summary_labels()

    def _on_slip_sensor_mode_changed(self) -> None:
        self._refresh_slip_summary_labels()
        self._toggle_auto_modes()

    def _toggle_auto_modes(self) -> None:
        auto_lidar = self.auto_lidar_checkbox.isChecked()
        slip_enabled = self.slip_detection_checkbox.isChecked()
        force_hold = self.force_hold_checkbox.isChecked()
        slip_sensor_mode = self._slip_sensor_mode()
        self.settings.setValue("loop/auto_lidar", auto_lidar)
        self.settings.setValue("loop/slip_detection_enabled", slip_enabled)
        self.settings.setValue("loop/closed_loop_hold", slip_enabled)
        self.settings.setValue("loop/force_hold_enabled", force_hold)
        self.settings.setValue("loop/slip_sensor_mode", slip_sensor_mode)
        self.settings.sync()
        if self.arduino_ready and self.worker:
            self.worker.send(
                set_auto_modes(auto_lidar, slip_enabled, force_hold, slip_sensor_mode)
            )

    def _reset_loop_defaults(self) -> None:
        self.loop_trigger_spin.setValue(DEFAULT_LIDAR_TRIGGER_MM)
        self.loop_dwell_spin.setValue(DEFAULT_LIDAR_DWELL_MS)
        self.loop_slip_vel_spin.setValue(DEFAULT_LIDAR_SLIP_VELOCITY_MM_S)
        self.loop_palm_zone_spin.setValue(DEFAULT_PALM_ZONE_MAX_MM)
        self.loop_release_spin.setValue(DEFAULT_RELEASE_DURATION_MS)
        self.loop_boost_spin.setValue(DEFAULT_SLIP_BOOST_STEP)
        self.loop_boost_interval_spin.setValue(DEFAULT_SLIP_BOOST_INTERVAL_MS)
        self.loop_max_boost_spin.setValue(DEFAULT_SLIP_MAX_TOTAL_BOOST)
        self.loop_decay_step_spin.setValue(DEFAULT_SLIP_DECAY_STEP)
        self.loop_decay_interval_spin.setValue(DEFAULT_SLIP_DECAY_INTERVAL_MS)
        self.loop_decay_delay_spin.setValue(DEFAULT_SLIP_DECAY_DELAY_MS)
        self.loop_fast_mult_spin.setValue(DEFAULT_SLIP_SEVERITY_MAX_MULT)
        self.loop_repeat_bonus_spin.setValue(DEFAULT_SLIP_REPEAT_BONUS_PCT)
        self.loop_relock_move_spin.setValue(DEFAULT_DECAY_RELOCK_MOVE_DEG)
        self.loop_arm_pause_spin.setValue(DEFAULT_ARM_PAUSE_RESUME_MS)
        self.loop_deadband_spin.setValue(DEFAULT_FORCE_HOLD_DEADBAND)
        if hasattr(self, "simple_target_range_spin"):
            self.simple_target_range_spin.blockSignals(True)
            self.simple_target_range_spin.setValue(DEFAULT_FORCE_HOLD_DEADBAND)
            self.simple_target_range_spin.blockSignals(False)
        self.loop_grip_timeout_spin.setValue(DEFAULT_GRIP_TIMEOUT_MS / 1000.0)
        self.loop_slip_speed_spin.setValue(DEFAULT_SLIP_TIGHTEN_SPEED_PCT)
        self.lidar_cal_note.setText(
            "LOOP DEFAULTS LOADED. CLICK SAVE / APPLY LOOP TO PERSIST."
        )

    def _apply_loop_calibration(self) -> None:
        trig = self.loop_trigger_spin.value()
        dwell = self.loop_dwell_spin.value()
        slip_vel = self.loop_slip_vel_spin.value()
        palm_zone_mm = self.loop_palm_zone_spin.value()
        rel_ms = self.loop_release_spin.value()
        boost = self.loop_boost_spin.value()
        boost_interval = self.loop_boost_interval_spin.value()
        max_total_boost = self.loop_max_boost_spin.value()
        decay_step = self.loop_decay_step_spin.value()
        decay_interval = self.loop_decay_interval_spin.value()
        decay_delay = self.loop_decay_delay_spin.value()
        fast_mult = self.loop_fast_mult_spin.value()
        repeat_bonus = self.loop_repeat_bonus_spin.value()
        relock_deg = self.loop_relock_move_spin.value()
        arm_pause_ms = self.loop_arm_pause_spin.value()
        deadband = self.loop_deadband_spin.value()
        grip_timeout_ms = int(round(self.loop_grip_timeout_spin.value() * 1000))
        slip_speed = self.loop_slip_speed_spin.value()
        lidar_slip = self.lidar_slip_checkbox.isChecked()
        min_trust = max(
            MIN_OPT_MIN_TRUST_PCT,
            min(MAX_OPT_MIN_TRUST_PCT, self.opt_min_trust_spin.value()),
        )
        for key, val in (
            ("trigger_mm", trig),
            ("dwell_ms", dwell),
            ("slip_vel_mm_s_v2", slip_vel),
            ("palm_zone_mm", palm_zone_mm),
            ("release_ms", rel_ms),
            ("boost_step", boost),
            ("boost_interval_ms", boost_interval),
            ("max_total_boost", max_total_boost),
            ("decay_step", decay_step),
            ("decay_interval_ms", decay_interval),
            ("decay_delay_ms_v2", decay_delay),
            ("fast_slip_max_mult", fast_mult),
            ("repeat_bonus_pct", repeat_bonus),
            ("relock_move_deg", relock_deg),
            ("arm_pause_resume_ms", arm_pause_ms),
            ("hold_deadband", deadband),
            ("grip_timeout_ms", grip_timeout_ms),
            ("slip_speed_pct", slip_speed),
            ("lidar_slip_enabled_v2", lidar_slip),
        ):
            self.settings.setValue(f"loop/{key}", val)
        self.settings.sync()
        if self.settings.status() != QSettings.Status.NoError:
            self.lidar_cal_note.setText("COULD NOT SAVE LOOP SETTINGS.")
            return
        self._applied_grip_timeout_s = self.loop_grip_timeout_spin.value()
        self._applied_target_range_adc = deadband
        self._applied_lidar_slip_enabled = lidar_slip
        self._applied_loop_config = (
            trig, dwell, slip_vel, rel_ms, boost, deadband,
            grip_timeout_ms, slip_speed, DEFAULT_SLIP_CONFIRM_MS, palm_zone_mm,
        )
        if hasattr(self, "simple_target_range_spin"):
            self.simple_target_range_spin.blockSignals(True)
            self.simple_target_range_spin.setValue(deadband)
            self.simple_target_range_spin.blockSignals(False)
        self._refresh_fsr_target_limits()
        self._on_palm_zone_changed(palm_zone_mm)
        boost_desc = (
            f"Slip +{boost} ADC / ≥{boost_interval} ms"
            + (f" (max +{max_total_boost})" if max_total_boost > 0 else "")
            + (f", fast slip up to {fast_mult}×" if fast_mult > 1 else ", fast slip off")
            + (f", repeat +{repeat_bonus}%" if repeat_bonus > 0 else "")
            + (
                f", back −{decay_step} ADC every {decay_interval} ms after {decay_delay} ms slip-free"
                if decay_step > 0
                else ", no decrease"
            )
            + (
                f", keeps found force until wrist moves {relock_deg}°"
                if decay_step > 0 and relock_deg > 0
                else ""
            )
            + (
                f", pauses arm on slip (resume after {arm_pause_ms} ms)"
                if arm_pause_ms > 0
                else ", arm never pauses"
            )
        )
        summary = (
            f"Auto-Grip ≤ {trig} mm after {dwell} ms, Range ±{deadband} ADC, {boost_desc}, "
            f"LiDAR Slip {'ON' if lidar_slip else 'OFF'}."
        )
        if self.arduino_ready and self.worker:
            self.worker.send(
                set_slip_evidence_config(
                    0, DEFAULT_SLIP_REQUIRED_HITS, DEFAULT_SLIP_EVIDENCE_WINDOW_MS,
                    lidar_slip, min_trust,
                )
            )
            self.worker.send(set_lidar_and_loop_config(*self._applied_loop_config))
            self.worker.send(self._slip_boost_command())
            self.lidar_cal_note.setText(f"ACTIVE: {summary}")
        else:
            self.lidar_cal_note.setText(f"SAVED: {summary} Sent on connect.")

    def _saved_wrist_axis_options(self) -> tuple[bool, bool, bool]:
        return (
            self.settings.value("wrist/invert_x", False, type=bool),
            self.settings.value("wrist/invert_y", False, type=bool),
            self.settings.value("wrist/swap_axes", False, type=bool),
        )

    def _wrist_pads(self) -> tuple[WristJoystickWidget, ...]:
        pads = []
        for attr in ("simple_wrist_pad", "adv_wrist_pad"):
            pad = getattr(self, attr, None)
            if pad is not None:
                pads.append(pad)
        return tuple(pads)

    def _sync_wrist_pads_from_cards(self) -> None:
        ch0, ch1 = WRIST_JOYSTICK_CHANNELS
        a0 = self.cards[ch0].angle() if ch0 in self.cards else DEFAULT_ANGLE
        a1 = self.cards[ch1].angle() if ch1 in self.cards else DEFAULT_ANGLE
        inv_x, inv_y, swap_axes = self._saved_wrist_axis_options()
        for pad in self._wrist_pads():
            pad.set_axis_options(inv_x, inv_y, swap_axes)
            pad.set_angles_silent(a0, a1)
        self._update_wrist_readout()

    def _update_wrist_readout(self) -> None:
        ch0, ch1 = WRIST_JOYSTICK_CHANNELS
        a0 = self.cards[ch0].angle() if ch0 in self.cards else DEFAULT_ANGLE
        a1 = self.cards[ch1].angle() if ch1 in self.cards else DEFAULT_ANGLE
        if hasattr(self, "simple_wrist_label"):
            self.simple_wrist_label.setText(f"S01: {a0:03d}°   ·   S02: {a1:03d}°")
        if hasattr(self, "adv_wrist_label"):
            self.adv_wrist_label.setText(f"Servo 01: {a0:03d}°   |   Servo 02: {a1:03d}°")

    def _on_wrist_pad_moved(self, ch0_angle: int, ch1_angle: int) -> None:
        ch0, ch1 = WRIST_JOYSTICK_CHANNELS
        if ch0 in self.cards and self.cards[ch0].angle() != ch0_angle:
            self.cards[ch0].set_angle(ch0_angle)
        if ch1 in self.cards and self.cards[ch1].angle() != ch1_angle:
            self.cards[ch1].set_angle(ch1_angle)
        for pad in self._wrist_pads():
            pad.set_angles_silent(ch0_angle, ch1_angle)
        self._update_wrist_readout()

    def _center_wrist(self) -> None:
        for ch in WRIST_JOYSTICK_CHANNELS:
            if ch in self.cards:
                self.cards[ch].set_angle(DEFAULT_ANGLE)
        self._sync_wrist_pads_from_cards()

    def _on_wrist_axis_changed(self) -> None:
        self._apply_wrist_axis_options(
            self.adv_wrist_inv_x.isChecked(),
            self.adv_wrist_inv_y.isChecked(),
            self.adv_wrist_swap.isChecked(),
        )

    def _apply_wrist_axis_options(
        self, invert_x: bool, invert_y: bool, swap_axes: bool
    ) -> None:
        for box, checked in (
            (getattr(self, "adv_wrist_inv_x", None), invert_x),
            (getattr(self, "adv_wrist_inv_y", None), invert_y),
            (getattr(self, "adv_wrist_swap", None), swap_axes),
        ):
            if box is not None:
                box.blockSignals(True)
                box.setChecked(checked)
                box.blockSignals(False)
        self.settings.setValue("wrist/invert_x", invert_x)
        self.settings.setValue("wrist/invert_y", invert_y)
        self.settings.setValue("wrist/swap_axes", swap_axes)
        self.settings.sync()
        for pad in self._wrist_pads():
            pad.set_axis_options(invert_x, invert_y, swap_axes)
        self._update_wrist_readout()

    def _sync_simple_slider(self, channel: int, angle: int) -> None:
        slider = self.simple_sliders.get(channel)
        label = self.simple_angle_labels.get(channel)
        if slider is not None and label is not None:
            slider.blockSignals(True)
            slider.setValue(angle)
            slider.blockSignals(False)
            label.setText(f"{angle:03d}°")
        if channel in WRIST_JOYSTICK_CHANNELS:
            for pad in self._wrist_pads():
                pad.set_channel_angle_silent(channel, angle)
            self._update_wrist_readout()

    def _simple_slider_changed(self, channel: int, angle: int) -> None:
        if channel in self.simple_angle_labels:
            self.simple_angle_labels[channel].setText(f"{angle:03d}°")
        if channel in self.cards:
            self.cards[channel].set_angle(angle)

    def _save_arm_pose(self, pose_idx: int) -> None:
        positional = [ch for ch in SERVO_CHANNELS if ch not in CONTINUOUS_SERVO_CHANNELS]
        angles = [str(self.cards[ch].angle()) for ch in positional if ch in self.cards]
        self.settings.setValue(f"poses/pose_{pose_idx}", ",".join(angles))
        self.settings.sync()
        if self.settings.status() != QSettings.Status.NoError:
            self.pose_note.setText(f"Could not save Pose {pose_idx}.")
            return
        self.pose_note.setText(f"Saved Pose {pose_idx}: {', '.join(a + '°' for a in angles)}")

    def _apply_arm_pose(self, pose_idx: int) -> None:
        raw = self.settings.value(f"poses/pose_{pose_idx}", "", type=str)
        if not raw:
            self.pose_note.setText(
                f"Pose {pose_idx} is empty. Adjust sliders and click SAVE {pose_idx}."
            )
            return
        positional = [ch for ch in SERVO_CHANNELS if ch not in CONTINUOUS_SERVO_CHANNELS]
        try:
            angles = [int(part) for part in raw.split(",")]
        except ValueError:
            self.pose_note.setText(f"Pose {pose_idx} is corrupted; save it again.")
            return
        if len(angles) != len(positional):
            self.pose_note.setText(f"Pose {pose_idx} mismatch; save it again.")
            return
        for ch, angle in zip(positional, angles):
            if ch in self.cards:
                self.cards[ch].set_angle(angle)
        self.pose_note.setText(
            f"Loaded Pose {pose_idx}: {', '.join(f'{a}°' for a in angles)}"
        )

    def _grip_hold_action(self, action: str) -> None:
        if not self.arduino_ready or not self.worker:
            if action in ("CLOSE_HOLD", "OPEN_HOLD"):
                self.grip_master_status.setText("CONNECT THE ARDUINO BEFORE DRIVING FINGERS.")
            return
        self._grip_sync_active = action in ("CLOSE_HOLD", "OPEN_HOLD")
        for ch in CONTINUOUS_SERVO_CHANNELS:
            self.pending.pop(ch, None)
            if action in ("STOP", "RELEASE_HOLD"):
                self.cards[ch].sync_continuous_state(DEFAULT_ANGLE)
                self._update_simple_finger_drive_label(ch, DEFAULT_ANGLE)
        self.worker.send(grip_command(action))
        if action == "CLOSE_HOLD":
            self.grip_master_status.setText(
                "HOLDING CLOSE ALL 3 FINGERS (FSR auto-stop guard active)."
            )
        elif action == "OPEN_HOLD":
            self.grip_master_status.setText("HOLDING OPEN ALL 3 FINGERS.")
        elif action == "RELEASE_HOLD":
            if self.force_hold_checkbox.isChecked() or self.slip_detection_checkbox.isChecked():
                self.grip_master_status.setText(
                    "MANUAL CLOSE RELEASED: Checking FSR contact to engage Force Hold / Slip Detection …"
                )
            else:
                self.grip_master_status.setText("ALL 3 FINGERS STOPPED.")
        else:
            self.grip_master_status.setText("ALL 3 FINGERS STOPPED.")

    def _on_card_continuous_released(self, channel: int, previous_angle: int) -> None:
        inverted = (
            channel in self.fsr_invert_boxes
            and self.fsr_invert_boxes[channel].isChecked()
        )
        closing = (
            previous_angle < DEFAULT_ANGLE
            if inverted
            else previous_angle > DEFAULT_ANGLE
        )
        if closing and (
            self.force_hold_checkbox.isChecked()
            or self.slip_detection_checkbox.isChecked()
        ):
            self.pending.pop(channel, None)
            self._grip_hold_action("RELEASE_HOLD")

    def _stop_all_fingers(self) -> None:
        self._grip_sync_active = False
        self._set_ctrl_banner(0, 0, clear_note=True)
        for ch in CONTINUOUS_SERVO_CHANNELS:
            self.pending.pop(ch, None)
            self.cards[ch].sync_continuous_state(DEFAULT_ANGLE)
            self._update_simple_finger_drive_label(ch, DEFAULT_ANGLE)
        if self.arduino_ready and self.worker:
            self.worker.send(grip_command("STOP"))
        self.grip_master_status.setText("ALL 3 FINGERS STOPPED.")

    def _reset_auto_grip_lock(self) -> None:
        if self.arduino_ready and self.worker:
            self.worker.send(grip_command("RESET"))
            self.worker.send(tare_fsr())
            self.grip_master_status.setText(
                "RESET + TARE SENT: Re-enabling Auto-Grip and zeroing FSRs (keep fingers unloaded) …"
            )
        else:
            self._set_auto_grip_locked(False)

    def _set_auto_grip_locked(self, locked: bool) -> None:
        self._auto_grip_locked = locked
        if hasattr(self, "reset_lock_btn"):
            self.reset_lock_btn.setEnabled(locked)
            self.reset_lock_btn.setObjectName("Primary" if locked else "Quick")
            self.reset_lock_btn.style().unpolish(self.reset_lock_btn)
            self.reset_lock_btn.style().polish(self.reset_lock_btn)

    def _toggle_fsr_guard(self, enabled: bool) -> None:
        self.settings.setValue("fsr/guard_enabled", enabled)
        self.settings.sync()
        if self.arduino_ready and self.worker:
            self.worker.send(set_fsr_guard(enabled))
        self.grip_master_status.setText(
            "FSR Auto-Stop Guard ENABLED: fingers stop automatically at their grip limit."
            if enabled
            else "WARNING: FSR Auto-Stop Guard DISABLED (manual pressure monitoring only)."
        )

    def _tare_fsrs(self) -> None:
        if not self.arduino_ready or not self.worker:
            self.grip_master_status.setText("CONNECT THE ARDUINO TO ZERO / TARE FSR SENSORS.")
            return
        self.worker.send(tare_fsr())
        self.grip_master_status.setText("ZERO / TARE SENT (KEEP ALL FINGERS UNLOADED) …")

    def _reset_optical_defaults(self) -> None:
        self.opt_motion_spin.setValue(DEFAULT_OPTICAL_MOTION_THRESHOLD)
        self.opt_squal_spin.setValue(DEFAULT_OPTICAL_SQUAL_THRESHOLD)
        self.opt_window_spin.setValue(DEFAULT_OPTICAL_WINDOW_SAMPLES)
        self.opt_divisor_spin.setValue(DEFAULT_OPTICAL_DIVISOR)
        self.opt_smoothing_spin.setValue(DEFAULT_OPTICAL_SMOOTHING_PCT)
        self.opt_creep_spin.setValue(DEFAULT_OPTICAL_CREEP_COUNTS)
        self.opt_min_trust_spin.setValue(DEFAULT_OPT_MIN_TRUST_PCT)
        self._sync_opt_min_trust_spins(
            DEFAULT_OPT_MIN_TRUST_PCT, self.opt_min_trust_spin
        )
        self.opt_cal_note.setText(
            f"DEFAULTS LOADED (Mag ≥ {DEFAULT_OPTICAL_MOTION_THRESHOLD}, "
            f"Win {DEFAULT_OPTICAL_WINDOW_SAMPLES} smp, ÷{DEFAULT_OPTICAL_DIVISOR}, "
            f"Smooth {DEFAULT_OPTICAL_SMOOTHING_PCT}%, SQUAL ≥ {DEFAULT_OPTICAL_SQUAL_THRESHOLD}, "
            f"Min Opt Trust {DEFAULT_OPT_MIN_TRUST_PCT}%). "
            "CLICK SAVE / APPLY OPTICAL TO PERSIST."
        )

    def _apply_optical_calibration(self) -> None:
        motion_thr = self.opt_motion_spin.value()
        squal_thr = self.opt_squal_spin.value()
        win_samples = self.opt_window_spin.value()
        divisor = self.opt_divisor_spin.value()
        smoothing_pct = self.opt_smoothing_spin.value()
        creep_counts = self.opt_creep_spin.value()
        min_trust = max(
            MIN_OPT_MIN_TRUST_PCT,
            min(MAX_OPT_MIN_TRUST_PCT, self.opt_min_trust_spin.value()),
        )
        self._sync_opt_min_trust_spins(min_trust, self.opt_min_trust_spin)
        self.settings.setValue("optical/motion_threshold_v4", motion_thr)
        self.settings.setValue("optical/squal_threshold_v4", squal_thr)
        self.settings.setValue("optical/window_samples", win_samples)
        self.settings.setValue("optical/divisor", divisor)
        self.settings.setValue("optical/smoothing_pct", smoothing_pct)
        self.settings.setValue("optical/creep_counts", creep_counts)
        self.settings.setValue("loop/opt_min_trust_pct_v2", min_trust)
        self.settings.sync()
        if self.settings.status() != QSettings.Status.NoError:
            self.opt_cal_note.setText("COULD NOT SAVE OPTICAL SETTINGS.")
            return
        self._applied_opt_motion_thr = motion_thr
        self._applied_opt_squal_thr = squal_thr
        self._applied_opt_window = win_samples
        self._applied_opt_divisor = divisor
        self._applied_opt_smoothing_pct = smoothing_pct
        self._applied_opt_creep_counts = creep_counts
        self._applied_opt_min_trust_pct = min_trust
        self.opt_mag_bar.setRange(0, max(1, motion_thr))
        self._refresh_slip_summary_labels()
        filter_desc = (
            f"Win {win_samples} smp, ÷{divisor}, Smooth {smoothing_pct}%"
            + (f", SQUAL ≥ {squal_thr}" if squal_thr > 0 else "")
            + (f", Creep ≥ {creep_counts} cnt" if creep_counts > 0 else "")
            + f", Min Opt Trust {min_trust}%"
        )
        if self.arduino_ready and self.worker:
            self.worker.send(
                set_optical_calibration(
                    motion_thr, squal_thr, win_samples, divisor, smoothing_pct,
                    creep_counts,
                )
            )
            self.worker.send(
                set_slip_evidence_config(
                    self._applied_slip_evidence_mode,
                    self._applied_slip_hits,
                    self._applied_slip_window_ms,
                    self._applied_lidar_slip_enabled,
                    self._applied_opt_min_trust_pct,
                )
            )
            self.opt_cal_note.setText(f"ACTIVE: Trigger Mag ≥ {motion_thr} ({filter_desc}).")
        else:
            self.opt_cal_note.setText(
                f"SAVED: Trigger Mag ≥ {motion_thr} ({filter_desc}). Sent on next connect."
            )

    def _toggle_optical_led(self, enabled: bool) -> None:
        self.settings.setValue("optical/led_enabled", enabled)
        self.settings.sync()
        if self.arduino_ready and self.worker:
            self.worker.send(set_optical_led(enabled))

    def _zero_optical(self) -> None:
        if not self.arduino_ready or not self.worker:
            self.opt_cal_note.setText("CONNECT THE ARDUINO TO ZERO TOTAL X / Y.")
            return
        self.worker.send(zero_optical())

    @staticmethod
    def _format_optical_readout(
        dx: int,
        dy: int,
        mag: int,
        total_x: int,
        total_y: int,
        motion_thr: int,
        squal_thr: int,
        squal: int | None = None,
    ) -> str:
        trigger = f"Mag ≥ {motion_thr}" + (f", SQUAL ≥ {squal_thr}" if squal_thr > 0 else "")
        squal_part = f"SQUAL: {squal}  |  " if squal is not None else ""
        return (
            f"X: {dx}  |  Y: {dy}  |  Mag: {mag}  |  {squal_part}Total: {total_x}, {total_y}  |  "
            f"Trigger: {trigger}"
        )

    def _update_optical_display(
        self,
        dx: int,
        dy: int,
        mag: int,
        total_x: int,
        total_y: int,
        state: int,
        squal: int | None = None,
    ) -> None:
        motion_thr = max(1, self._applied_opt_motion_thr)
        squal_thr = self._applied_opt_squal_thr
        self._last_opt_squal = squal
        clamped_state = state if state in OPTICAL_STATE_LABELS else 3
        self.opt_mag_bar.setRange(0, motion_thr)
        self.opt_mag_bar.setValue(max(0, min(mag, motion_thr)))
        if clamped_state != self._opt_state:
            self._opt_state = clamped_state
            self.opt_state_badge.setObjectName(f"OptState{clamped_state}")
            self.opt_state_badge.setText(OPTICAL_STATE_LABELS[clamped_state])
            self._repolish(self.opt_state_badge)
            self.opt_mag_bar.setProperty("optState", str(clamped_state))
            self._repolish(self.opt_mag_bar)
        self.opt_value_label.setText(
            self._format_optical_readout(
                dx, dy, mag, total_x, total_y, motion_thr, squal_thr, squal
            )
        )
        if clamped_state == 3:
            self.opt_cal_note.setText(
                f"Sensor offline: check PAA5100JE SPI wiring ({OPTICAL_SPI_PINS}) and power."
            )
        else:
            squal_txt = f", SQUAL {squal}" if squal is not None else ""
            self.opt_cal_note.setText(
                f"Live PAA5100JE ({OPTICAL_STATE_LABELS[clamped_state]}): "
                f"X {dx}, Y {dy}, Mag {mag}{squal_txt}, Total {total_x}, {total_y}"
            )

    def _set_ctrl_banner(
        self,
        ctrl_state: int,
        slip_boost: int,
        extra_note: str | None = None,
        *,
        clear_note: bool = False,
    ) -> None:
        clamped = ctrl_state if ctrl_state in GRIP_CONTROLLER_LABELS else 0
        if clear_note or clamped != self._banner_sticky_state:
            self._banner_sticky_note = None
            self._banner_sticky_until = 0.0
        if extra_note:
            self._banner_sticky_note = extra_note
            self._banner_sticky_until = time.monotonic() + 4.0
            self._banner_sticky_state = clamped
        effective_note = (
            extra_note
            if extra_note
            else (
                self._banner_sticky_note
                if (
                    self._banner_sticky_note
                    and clamped == self._banner_sticky_state
                    and time.monotonic() < self._banner_sticky_until
                )
                else None
            )
        )
        prev_boost = self._slip_force_boost
        prev_ctrl_state = self._ctrl_state
        self._slip_force_boost = max(0, int(slip_boost))
        if clamped != self._ctrl_state:
            self._ctrl_state = clamped
            self.simple_ctrl_banner.setProperty("ctrlState", str(clamped))
            self._repolish(self.simple_ctrl_banner)
        text = f"{GRIP_CONTROLLER_LABELS[clamped]}   |   Force Boost: +{self._slip_force_boost} ADC"
        if effective_note:
            text = f"{text}   |   {effective_note}"
        self.simple_ctrl_banner.setText(text)
        self.simple_boost_label.setText(self._boost_label_text())
        if self._slip_force_boost != prev_boost:
            self._refresh_fsr_target_limits()
        elif clamped != prev_ctrl_state:
            self._refresh_slip_summary_labels()

    def _update_slip_display(
        self, confidence: int, state: int, optical_active: bool, lidar_active: bool
    ) -> None:
        clamped_conf = max(0, min(100, int(confidence)))
        clamped_state = state if state in SLIP_STATE_LABELS else 0
        self._slip_confidence = clamped_conf
        self._slip_state = clamped_state
        self._slip_optical_active = bool(optical_active)
        self._slip_lidar_active = bool(lidar_active)

        label_text = SLIP_STATE_LABELS[clamped_state]

        for badge, bar in (
            (self.simple_slip_badge, self.simple_slip_bar),
            (self.adv_slip_badge, self.adv_slip_bar),
        ):
            bar.setValue(clamped_conf)
            if badge.objectName() != f"SlipState{clamped_state}":
                badge.setObjectName(f"SlipState{clamped_state}")
                badge.setText(label_text)
                self._repolish(badge)
                bar.setProperty("slipState", str(clamped_state))
                self._repolish(bar)
        self._refresh_slip_summary_labels()

    def _update_lidar_and_loop_display(
        self, dist_mm: int, vel_mm_s: int, lidar_state: int, ctrl_state: int, slip_boost: int
    ) -> None:
        clamped_lidar = lidar_state if lidar_state in LIDAR_STATE_LABELS else 3
        if clamped_lidar == 3 or dist_mm <= 0:
            self._last_lidar_dist_mm = 0
            dist_text = "--"
        else:
            self._last_lidar_dist_mm = dist_mm
            dist_text = str(dist_mm)
            self.simple_lidar_plot.add_sample(dist_mm)
        if clamped_lidar != self._lidar_state:
            self._lidar_state = clamped_lidar
            self.simple_lidar_badge.setObjectName(f"LidarState{clamped_lidar}")
            self.simple_lidar_badge.setText(LIDAR_STATE_LABELS[clamped_lidar])
            self._repolish(self.simple_lidar_badge)
        self._refresh_slip_summary_labels()
        vel_text = f"{vel_mm_s:+d}" if vel_mm_s != 0 else "0"
        self.simple_lidar_label.setText(f"Distance: {dist_text} mm, Vel: {vel_text} mm/s")
        self.simple_lidar_label.setToolTip(
            f"Auto-Grip triggers at <= {self.loop_trigger_spin.value()} mm"
        )
        if clamped_lidar == 3:
            self.lidar_cal_note.setText(
                f"{LIDAR_I2C_BUS} offline: check VL53L4CD Qwiic connection and power."
            )
        else:
            self.lidar_cal_note.setText(
                f"Live VL53L4CD: {dist_text} mm, Vel {vel_text} mm/s, "
                f"{LIDAR_STATE_LABELS[clamped_lidar]}, Loop: {GRIP_CONTROLLER_LABELS.get(ctrl_state, 'IDLE')}"
            )
        self._set_ctrl_banner(ctrl_state, slip_boost)

    def _test_calibration_point(self, channel: int, angle: int) -> None:
        if not self.arduino_ready or not self.worker:
            self.cal_notes[channel].setText("CONNECT THE ARDUINO BEFORE TESTING.")
            return
        low, center, high = self._calibration_values(channel)
        error = ServoCalibration(low, center, high).validate()
        if error:
            self.cal_notes[channel].setText(f"ERROR: {error}")
            return
        self.worker.send(set_calibration(channel, low, center, high))
        self.cards[channel].set_angle(angle)
        self.pending[channel] = angle
        self.cal_notes[channel].setText(
            f"TESTING {self._servo_command_label(channel, angle)}. ACTIVE MAP: {low} / {center} / {high} µs."
        )

    def _cancel_calibration(self, channel: int) -> None:
        self.cards[channel].set_angle(DEFAULT_ANGLE)
        if self.arduino_ready:
            self.pending[channel] = DEFAULT_ANGLE
        self.cal_notes[channel].setText("TEST CANCELLED. CHANNEL COMMANDED TO 90° / STOP.")

    def _servo_changed(self, channel: int, angle: int) -> None:
        self.pending[channel] = angle
        if channel not in CONTINUOUS_SERVO_CHANNELS:
            self.settings.setValue(f"servo/{channel}/last_angle", angle)

    def _flush_pending(self) -> None:
        if not self.arduino_ready or not self.worker:
            return
        queued = self.pending
        self.pending = {}
        for channel, angle in queued.items():
            self.worker.send(set_angle(channel, angle))

    def _received(self, message: str) -> None:
        if message == "PONG":
            self._last_pong = time.monotonic()
            if self.worker and self.arduino_ready and self.status.objectName() == "Bad":
                self.arduino_ready = True
                self._set_status("Good", "Connected")
                self.connection_note.setText("Arduino is responding again.")
            return
        kind, values = parse_line(message)
        if kind == "ACK" and len(values) == 2:
            try:
                channel, angle = map(int, values)
            except ValueError:
                return
            if channel in self.cards:
                self.cards[channel].set_ack(angle)
                if channel in CONTINUOUS_SERVO_CHANNELS and (
                    self._grip_sync_active or angle == DEFAULT_ANGLE
                ):
                    self.cards[channel].sync_continuous_state(angle)
            if channel in CONTINUOUS_SERVO_CHANNELS:
                self._update_simple_finger_drive_label(channel, angle)
        elif kind == "SYNC" and len(values) == 2:
            try:
                channel, angle = map(int, values)
            except ValueError:
                return
            if channel in self.cards and channel not in CONTINUOUS_SERVO_CHANNELS:
                self._synced_channels.add(channel)
                self.pending.pop(channel, None)
                self.cards[channel].set_angle_silent(angle)
                self.cards[channel].set_ack(angle)
                self._sync_simple_slider(channel, angle)
                self.settings.setValue(f"servo/{channel}/last_angle", angle)
        elif kind == "FSR" and len(values) == 9:
            try:
                parsed = [int(v) for v in values]
            except ValueError:
                return
            nets, raws, states = parsed[:3], parsed[3:6], parsed[6:9]
            for finger_index, ch in enumerate(CONTINUOUS_SERVO_CHANNELS):
                self._latest_fsr[ch] = (
                    nets[finger_index], raws[finger_index], states[finger_index]
                )
                max_thr = self._max_fsr_threshold(ch)
                active_limit = min(
                    max_thr,
                    self._active_fsr_limit_for_channel(ch) + self._slip_force_boost,
                )
                f_state = states[finger_index] if states[finger_index] in FSR_STATE_LABELS else 0
                disabled = (f_state == 5) or (not self._is_fsr_enabled(ch))
                eff_state = 5 if disabled else f_state
                if ch in self.cards:
                    self.cards[ch].update_fsr(
                        nets[finger_index], raws[finger_index], eff_state, active_limit
                    )
                if ch in self.simple_fsr_bars and ch in self.simple_fsr_labels:
                    bar = self.simple_fsr_bars[ch]
                    bar.setRange(0, max(1, active_limit))
                    bar.setValue(0 if disabled else max(0, min(nets[finger_index], active_limit)))
                    if bar.property("fsrState") != str(eff_state):
                        bar.setProperty("fsrState", str(eff_state))
                        self._repolish(bar)
                    self.simple_fsr_labels[ch].setText(
                        "FSR OFF" if disabled else f"{nets[finger_index]} / {active_limit}"
                    )
                if ch in self.fsr_cal_notes:
                    pin = FSR_PINS.get(ch, "FSR")
                    label = FSR_STATE_LABELS.get(eff_state, "UNKNOWN")
                    if disabled:
                        self.fsr_cal_notes[ch].setText(f"Live {pin}: {label}")
                    else:
                        self.fsr_cal_notes[ch].setText(
                            f"Live {pin}: Net {nets[finger_index]} · Raw {raws[finger_index]} · {label}"
                        )
            self._refresh_slip_summary_labels()
        elif kind == "ACKFSRCAL" and len(values) in (5, 6):
            try:
                finger, contact, grip, max_thr, invert = map(int, values[:5])
                fsr_on = int(values[5]) == 1 if len(values) == 6 else True
            except ValueError:
                return
            if 0 <= finger < len(CONTINUOUS_SERVO_CHANNELS):
                ch = CONTINUOUS_SERVO_CHANNELS[finger]
                if self._is_valid_fsr_thresholds(contact, grip, max_thr):
                    self._applied_fsr_thresholds[ch] = (contact, grip, max_thr)
                    self._refresh_fsr_target_limits()
                if ch in self.fsr_cal_notes:
                    suffix = (
                        (" (Inverted close)" if invert else "")
                        + ("" if fsr_on else " (FSR OFF — follow)")
                    )
                    self.fsr_cal_notes[ch].setText(
                        f"ARDUINO CONFIRMED FSR: Contact {contact} / Stop {grip} / Max {max_thr}{suffix}"
                    )
        elif kind == "ACKFSRGUARD" and len(values) == 1:
            enabled = values[0] == "1"
            self.grip_master_status.setText(
                "ARDUINO CONFIRMED: FSR Auto-Stop Guard ENABLED."
                if enabled
                else "ARDUINO CONFIRMED: FSR Auto-Stop Guard DISABLED."
            )
        elif kind == "ACKFSRTARE" and len(values) == 3:
            self.grip_master_status.setText(
                f"FSRs ZEROED (unloaded baselines: {values[0]} / {values[1]} / {values[2]})."
            )
        elif kind == "GRIPSTATE" and len(values) == 1:
            state = values[0]
            slip_on = self.slip_detection_checkbox.isChecked()
            force_on = self.force_hold_checkbox.isChecked()
            if state == "DONE":
                self._grip_sync_active = False
                self._set_ctrl_banner(0, 0, clear_note=True)
                if slip_on or force_on:
                    self.grip_master_status.setText(
                        "GRIP COMPLETE (Closed-loop hold stopped)."
                    )
                else:
                    self.grip_master_status.setText(
                        "AUTO-GRIP COMPLETE: Reached Grip Stop Thr (Force Hold & Slip OFF)."
                    )
            elif state == "HOLDING":
                self._grip_sync_active = True
                self._set_ctrl_banner(3, self._slip_force_boost)
                self._refresh_holding_status_text()
            elif state == "NO_CONTACT":
                self._grip_sync_active = False
                self._set_ctrl_banner(0, 0, "NO FSR CONTACT")
                for ch in CONTINUOUS_SERVO_CHANNELS:
                    if ch in self.cards:
                        self.cards[ch].sync_continuous_state(DEFAULT_ANGLE)
                self.grip_master_status.setText(
                    "NO FSR CONTACT: At least one enabled FSR needs object contact before arming hold."
                )
            elif state == "STALL":
                self._grip_sync_active = False
                self._set_ctrl_banner(0, 0, "SAFETY STALL STOP")
                for ch in CONTINUOUS_SERVO_CHANNELS:
                    if ch in self.cards:
                        self.cards[ch].sync_continuous_state(DEFAULT_ANGLE)
                self.grip_master_status.setText(
                    "SAFETY STALL STOP: Finger motors stopped safely due to missing FSR progress or tendon stroke limit."
                )
            elif state == "DWELL":
                self._set_ctrl_banner(1, 0)
                self.grip_master_status.setText(
                    "PALM LiDAR OBJECT DETECTED: Confirming dwell before closing …"
                )
            elif state == "IDLE":
                self._grip_sync_active = False
                self._set_ctrl_banner(0, 0, clear_note=True)
                self.grip_master_status.setText("CONTROLLER IDLE / READY.")
            elif state == "RELEASING":
                self._grip_sync_active = True
                self._set_ctrl_banner(4, 0)
                self.grip_master_status.setText("TIMED RELEASE: Opening all 3 fingers …")
            elif state == "RELEASED":
                self._grip_sync_active = False
                self._set_ctrl_banner(0, 0, "RELEASED")
                for ch in CONTINUOUS_SERVO_CHANNELS:
                    if ch in self.cards:
                        self.cards[ch].sync_continuous_state(DEFAULT_ANGLE)
                self.grip_master_status.setText(
                    "OBJECT RELEASED. Move object clear of palm LiDAR to re-arm auto-grip."
                )
            elif state == "TIMEOUT":
                self._grip_sync_active = False
                self._set_ctrl_banner(0, 0, "TIMEOUT")
                self.grip_master_status.setText(
                    f"AUTO-GRIP TIMEOUT ({self._applied_grip_timeout_s:.1f}s): "
                    "Stopped fingers without full FSR contact."
                )
            elif state == "STOPPED":
                self._grip_sync_active = False
                self._set_ctrl_banner(0, 0, clear_note=True)
                self.grip_master_status.setText("ALL 3 FINGERS STOPPED.")
            elif state == "CLOSING":
                self._set_ctrl_banner(2, self._slip_force_boost)
                if slip_on:
                    self.grip_master_status.setText(
                        "AUTO-GRIP CLOSING: Reaching Contact Thr softly before arming hold …"
                    )
                elif force_on:
                    self.grip_master_status.setText(
                        "AUTO-GRIP CLOSING: Micro-pulsing to Grip Stop Thr before arming FSR Force Hold …"
                    )
                else:
                    self.grip_master_status.setText(
                        "AUTO-GRIP CLOSING: Slowing on contact, stopping at Grip Stop Thr …"
                    )
            elif state == "CLOSE_HOLD":
                self.grip_master_status.setText("CLOSING ALL 3 FINGERS (FSR guard active) …")
            elif state == "OPEN_HOLD":
                self.grip_master_status.setText("OPENING ALL 3 FINGERS …")
            if state in ("NO_CONTACT", "STALL", "RELEASED", "STOPPED", "DONE", "IDLE"):
                for ch in CONTINUOUS_SERVO_CHANNELS:
                    self._update_simple_finger_drive_label(ch, DEFAULT_ANGLE)
        elif kind == "LIDAR" and len(values) == 5:
            try:
                dist_mm, vel_mm_s, lidar_state, ctrl_state, slip_boost = map(int, values)
            except ValueError:
                return
            self._update_lidar_and_loop_display(
                dist_mm, vel_mm_s, lidar_state, ctrl_state, slip_boost
            )
        elif kind == "SLIP" and len(values) in (4, 5):
            try:
                confidence, slip_state, opt_flag, lidar_flag = map(int, values[:4])
                opt_trust = (
                    max(0, min(100, int(values[4]))) if len(values) == 5 else None
                )
            except ValueError:
                return
            self._firmware_opt_trust_pct = opt_trust
            self._update_slip_display(
                confidence, slip_state, bool(opt_flag), bool(lidar_flag)
            )
        elif kind == "SLIP" and len(values) == 2:
            source = values[0]
            try:
                boost = int(values[1])
            except ValueError:
                return
            self._set_ctrl_banner(3, boost, f"SLIP ({source})!")
            self.grip_master_status.setText(
                f"SLIP DETECTED ({source}): Force target boosted +{boost} ADC."
            )
        elif kind == "ACKLOOPCAL" and len(values) in (6, 7, 8, 9, 10):
            try:
                trig, dwell, vel, rel_ms, boost, deadband = map(int, values[:6])
                timeout_ms = (
                    int(values[6])
                    if len(values) >= 7
                    else int(round(self.loop_grip_timeout_spin.value() * 1000))
                )
                slip_speed = (
                    int(values[7])
                    if len(values) >= 8
                    else self.loop_slip_speed_spin.value()
                )
                palm_zone_mm = (
                    int(values[9])
                    if len(values) >= 10
                    else self.loop_palm_zone_spin.value()
                )
            except ValueError:
                return
            if len(values) >= 10:
                self._on_palm_zone_changed(palm_zone_mm)
            self.lidar_cal_note.setText(
                f"ARDUINO CONFIRMED LOOP: Auto-Grip ≤ {trig} mm after {dwell} ms, "
                f"Range ±{deadband} ADC, Increase Step +{boost}, Tighten Speed {slip_speed}%, "
                f"Max Closing {timeout_ms / 1000.0:.1f} s, Release {rel_ms} ms, "
                f"LiDAR Slip ≥ {vel} mm/s beyond {palm_zone_mm} mm."
            )
        elif kind == "ACKBOOSTCAL" and len(values) in (2, 5, 7, 8, 9):
            try:
                nums = [int(v) for v in values]
            except ValueError:
                return
            interval_ms, max_total = nums[0], nums[1]
            cap = f"max +{max_total} ADC" if max_total > 0 else "capped by Max Safety Thr"
            decay = ""
            if len(nums) >= 5:
                decay = (
                    f" Decrease −{nums[2]} ADC every {nums[3]} ms after {nums[4]} ms slip-free."
                    if nums[2] > 0
                    else " Decrease off."
                )
            fast = ""
            if len(nums) >= 7:
                fast = (
                    f" Fast slip up to {nums[5]}×" if nums[5] > 1 else " Fast slip off"
                ) + (f", repeat +{nums[6]}%." if nums[6] > 0 else ", repeat off.")
            if len(nums) >= 8:
                fast += (
                    f" Keeps found force until wrist moves {nums[7]}°."
                    if nums[7] > 0
                    else " Found-force lock off."
                )
            if len(nums) == 9:
                fast += (
                    f" Pauses arm on slip, resumes after {nums[8]} ms."
                    if nums[8] > 0
                    else " Arm pause off."
                )
            self.lidar_cal_note.setText(
                f"ARDUINO CONFIRMED SLIP RESPONSE: +{self.loop_boost_spin.value()} ADC per step, "
                f"every ≥ {interval_ms} ms, {cap}.{decay}{fast}"
            )
        elif kind == "BOOSTDECAY" and len(values) == 1:
            try:
                self._slip_force_boost = max(0, int(values[0]))
            except ValueError:
                return
            if hasattr(self, "simple_boost_label"):
                self.simple_boost_label.setText(self._boost_label_text())
        elif kind == "ARMPAUSE" and len(values) == 1:
            self._arm_paused_by_slip = values[0] == "1"
            if self._arm_paused_by_slip:
                self.grip_master_status.setText(
                    "SLIP WHILE MOVING: Wrist/arm paused while the grip tightens …"
                )
            else:
                self.grip_master_status.setText("GRIP RE-ESTABLISHED: Wrist/arm motion resumed.")
        elif kind == "DECAYLOCK" and len(values) == 1:
            self._decay_locked = values[0] == "1"
            if hasattr(self, "simple_boost_label"):
                self.simple_boost_label.setText(self._boost_label_text())
                self.simple_boost_label.setToolTip(
                    "Force locked at the level where slip happened; it lowers again after "
                    "the wrist/arm moves"
                    if self._decay_locked
                    else "Current slip boost above the base target"
                )
        elif kind == "ACKSLIPCAL" and len(values) in (4, 5):
            try:
                ev_mode, hits, win_ms, lidar_flag = map(int, values[:4])
                min_opt_trust = (
                    max(
                        MIN_OPT_MIN_TRUST_PCT,
                        min(MAX_OPT_MIN_TRUST_PCT, int(values[4])),
                    )
                    if len(values) == 5
                    else self._applied_opt_min_trust_pct
                )
            except ValueError:
                return
            self._applied_slip_evidence_mode = ev_mode if ev_mode in SLIP_EVIDENCE_MODES else 0
            self._applied_slip_hits = hits
            self._applied_slip_window_ms = win_ms
            self._applied_lidar_slip_enabled = lidar_flag == 1
            self._applied_opt_min_trust_pct = min_opt_trust
            self._refresh_slip_summary_labels()
            self.lidar_cal_note.setText(
                f"ARDUINO CONFIRMED SLIP SENSORS: LiDAR Slip {'ON' if lidar_flag == 1 else 'OFF'}, "
                f"Min Opt Trust {min_opt_trust}%."
            )
        elif kind == "ACKAUTOMODE" and len(values) in (2, 3, 4):
            auto_lidar = values[0] == "1"
            slip_on = values[1] == "1"
            force_hold_on = values[2] == "1" if len(values) >= 3 else slip_on
            if len(values) >= 4:
                try:
                    sensor_mode = int(values[3])
                except ValueError:
                    return
                if sensor_mode not in SLIP_SENSOR_MODES:
                    sensor_mode = self._slip_sensor_mode()
            else:
                sensor_mode = self._slip_sensor_mode()
            mode_name = SLIP_SENSOR_MODES.get(sensor_mode, SLIP_SENSOR_MODES[0])
            self.lidar_cal_note.setText(
                f"ARDUINO CONFIRMED MODES: Auto-LiDAR {'ON' if auto_lidar else 'OFF'}, "
                f"Force Hold {'ON' if force_hold_on else 'OFF'}, "
                f"Slip Detection {'ON' if slip_on else 'OFF'}, "
                f"Slip Sensor {mode_name}."
            )
        elif kind == "STALL" and len(values) == 2:
            try:
                finger, net = map(int, values)
            except ValueError:
                return
            if 0 <= finger < len(CONTINUOUS_SERVO_CHANNELS):
                ch = CONTINUOUS_SERVO_CHANNELS[finger]
                if ch in self.cards:
                    self.cards[ch].sync_continuous_state(DEFAULT_ANGLE)
                self._update_simple_finger_drive_label(ch, DEFAULT_ANGLE)
                self.grip_master_status.setText(
                    f"SAFETY STALL STOP: {SERVO_CHANNELS[ch]} stopped "
                    f"(no FSR progress / stroke limit, pressure: {net})."
                )
        elif kind == "GRIPSTOP" and len(values) == 2:
            try:
                finger, net = map(int, values)
            except ValueError:
                return
            if 0 <= finger < len(CONTINUOUS_SERVO_CHANNELS):
                ch = CONTINUOUS_SERVO_CHANNELS[finger]
                if ch in self.cards:
                    self.cards[ch].sync_continuous_state(DEFAULT_ANGLE)
                self._update_simple_finger_drive_label(ch, DEFAULT_ANGLE)
                self.grip_master_status.setText(
                    f"{SERVO_CHANNELS[ch]} stopped at FSR limit (pressure: {net})."
                )
        elif kind == "OPT" and len(values) in (6, 7):
            try:
                dx, dy, mag, total_x, total_y, state = map(int, values[:6])
                squal = int(values[6]) if len(values) == 7 else None
            except ValueError:
                return
            self._update_optical_display(dx, dy, mag, total_x, total_y, state, squal)
        elif kind == "ACKOPTZERO":
            self.opt_cal_note.setText("ARDUINO CONFIRMED: Total X / Y reset to 0.")
        elif kind == "ACKOPTCAL" and len(values) in (2, 5, 6):
            try:
                motion_thr, squal_thr = map(int, values[:2])
                if len(values) == 6:
                    self._applied_opt_creep_counts = max(0, int(values[5]))
                if len(values) >= 5:
                    win_samples, divisor, smoothing_pct = map(int, values[2:5])
                else:
                    win_samples = self._applied_opt_window
                    divisor = self._applied_opt_divisor
                    smoothing_pct = self._applied_opt_smoothing_pct
            except ValueError:
                return
            self._applied_opt_motion_thr = max(1, motion_thr)
            self._applied_opt_squal_thr = max(0, squal_thr)
            self._applied_opt_window = max(
                MIN_OPTICAL_WINDOW_SAMPLES, min(MAX_OPTICAL_WINDOW_SAMPLES, win_samples)
            )
            self._applied_opt_divisor = max(
                MIN_OPTICAL_DIVISOR, min(MAX_OPTICAL_DIVISOR, divisor)
            )
            self._applied_opt_smoothing_pct = max(
                MIN_OPTICAL_SMOOTHING_PCT, min(MAX_OPTICAL_SMOOTHING_PCT, smoothing_pct)
            )
            self.opt_mag_bar.setRange(0, self._applied_opt_motion_thr)
            self.opt_cal_note.setText(
                f"ARDUINO CONFIRMED OPTICAL: Mag ≥ {motion_thr} "
                f"(Win {self._applied_opt_window} smp, ÷{self._applied_opt_divisor}, "
                f"Smooth {self._applied_opt_smoothing_pct}%"
                + (
                    f", Creep ≥ {self._applied_opt_creep_counts} cnt"
                    if self._applied_opt_creep_counts > 0
                    else ", Creep off"
                )
                + (f", SQUAL ≥ {squal_thr})" if squal_thr > 0 else ", SQUAL filter off)")
            )
        elif kind == "ACKOPTLED" and len(values) == 1:
            led_on = values[0] == "1"
            self.opt_cal_note.setText(
                f"ARDUINO CONFIRMED: Optical sensor LED {'ON' if led_on else 'OFF'}."
            )
        elif kind == "ACKCAL" and len(values) == 4:
            try:
                channel, low, center, high = map(int, values)
            except ValueError:
                return
            if channel in self.cal_notes:
                self.cal_notes[channel].setText(
                    f"ARDUINO CONFIRMED: {low} / {center} / {high} µs."
                )
        elif kind == "ACKMOTION" and len(values) == 4:
            try:
                channel, enabled, speed, acceleration = map(int, values)
            except ValueError:
                return
            if channel in self.motion_notes:
                self.motion_notes[channel].setText(self._motion_profile_message(
                    channel, bool(enabled), speed, acceleration, active=True
                ))
        elif kind == "AUTOLOCK" and len(values) == 1:
            locked = values[0] == "1"
            self._set_auto_grip_locked(locked)
            if locked:
                self.grip_master_status.setText(
                    "STOPPED — AUTO-GRIP LOCKED. Remove the object, then click Reset & Tare [X]."
                )
            else:
                self.grip_master_status.setText("AUTO-GRIP RESET: Controller ready.")
        elif kind == "READY" and values:
            try:
                reported_count = int(values[0])
            except ValueError:
                return
            self._reported_servo_count = reported_count
            if reported_count != len(SERVO_CHANNELS):
                self.connection_note.setText(
                    f"Warning: Arduino reports {reported_count} servos, "
                    f"app expects {len(SERVO_CHANNELS)}. Re-upload firmware."
                )
        elif kind == "ERR":
            self.connection_note.setText(f"Arduino: {','.join(values)}")

    def _failed(self, reason: str) -> None:
        self._last_error = reason
        self.connection_note.setText(f"Connection error: {reason}")
        self._set_status("Bad", "Error")

    def _worker_finished(self) -> None:
        self.arduino_ready = False
        self._decay_locked = False
        self._arm_paused_by_slip = False
        self._grip_sync_active = False
        self._synced_channels.clear()
        self.pending.clear()
        for card in self.cards.values():
            card.reset_continuous_state()
            card.set_offline()
        for ch, note in self.fsr_cal_notes.items():
            note.setText(f"Live {FSR_PINS.get(ch, 'FSR')}: waiting for Arduino connection …")
        self._latest_fsr = {
            ch: (0, 0, 0 if self._is_fsr_enabled(ch) else 5)
            for ch in CONTINUOUS_SERVO_CHANNELS
        }
        self._slip_force_boost = 0
        self._last_lidar_dist_mm = 0
        self._slip_optical_active = False
        self._slip_lidar_active = False
        self._firmware_opt_trust_pct = None
        self._opt_trust_pct = 100
        self._last_opt_squal = None
        self._update_optical_display(0, 0, 0, 0, 0, 3)
        self._update_lidar_and_loop_display(0, 0, 3, 0, 0)
        self._set_ctrl_banner(0, 0, clear_note=True)
        self._update_slip_display(
            0, 0 if self.slip_detection_checkbox.isChecked() else 7, False, False
        )
        self.simple_lidar_plot.clear()
        for ch in CONTINUOUS_SERVO_CHANNELS:
            if ch in self.simple_fsr_bars:
                self.simple_fsr_bars[ch].setProperty(
                    "fsrState", "0" if self._is_fsr_enabled(ch) else "5"
                )
                self._repolish(self.simple_fsr_bars[ch])
            self._update_simple_finger_drive_label(ch, DEFAULT_ANGLE)
        self._refresh_fsr_target_limits()
        self.opt_cal_note.setText(
            f"SPI pins: {OPTICAL_SPI_PINS}. Connect Arduino and move a surface 15–35 mm below the lens to tune."
        )
        self.lidar_cal_note.setText(
            f"{LIDAR_I2C_BUS}: Connect Arduino to monitor live VL53L4CD distance and closed-loop status."
        )
        self.grip_master_status.setText(
            "Connect Arduino to control all 3 fingers together with live FSR pressure limits."
        )
        self._set_status("Bad" if self._last_error else "Off",
                         "Error" if self._last_error else "Offline")
        if not self._last_error:
            self.connection_note.setText("Disconnected. Servo targets are kept in memory.")
        self.connect_button.setText("Connect")
        self.connect_button.setObjectName("ConnectAction")
        self._repolish(self.connect_button)
        self.ports.setEnabled(True)
        self.refresh_button.setEnabled(True)
        if self.worker:
            self.worker.deleteLater()
            self.worker = None
        self.refresh_ports()

    def _home_positional_servos(self) -> None:
        positional = [
            ch for ch in SERVO_CHANNELS if ch not in CONTINUOUS_SERVO_CHANNELS
        ]
        for ch in positional:
            if ch in self.cards:
                self.cards[ch].set_angle(DEFAULT_ANGLE)
        self.pose_note.setText("Homed Wrist & Arm (Ch 0–4) to 90°.")

    def _center_all(self) -> None:
        self._grip_sync_active = False
        self._set_ctrl_banner(0, 0, clear_note=True)
        for card in self.cards.values():
            card.set_angle(DEFAULT_ANGLE)
        for ch in CONTINUOUS_SERVO_CHANNELS:
            self._update_simple_finger_drive_label(ch, DEFAULT_ANGLE)
        if self.arduino_ready and self.worker:
            self.pending.clear()
            self.worker.send("CENTER\n")
            self.grip_master_status.setText("CENTER ALL SENT: All 3 fingers stopped.")

    @staticmethod
    def _servo_command_label(channel: int, angle: int) -> str:
        if channel in CONTINUOUS_SERVO_CHANNELS:
            return {
                MIN_ANGLE: "REVERSE",
                DEFAULT_ANGLE: "STOP",
                MAX_ANGLE: "FORWARD",
            }.get(angle, f"{angle}°")
        return f"{angle}°"

    def _continuous_stop_commands(self) -> tuple[str, ...]:
        if not self.arduino_ready:
            return ()
        return tuple(set_angle(channel, DEFAULT_ANGLE) for channel in CONTINUOUS_SERVO_CHANNELS)

    def _set_status(self, style: str, text: str) -> None:
        self.status.setObjectName(style)
        self.status.setText(text)
        self._repolish(self.status)

    @staticmethod
    def _repolish(widget: QWidget) -> None:
        widget.style().unpolish(widget)
        widget.style().polish(widget)

    def closeEvent(self, event) -> None:
        self.settings.sync()
        if self.worker is not None:
            self.worker.stop(self._continuous_stop_commands())
            self.worker.wait(2000)
        super().closeEvent(event)
