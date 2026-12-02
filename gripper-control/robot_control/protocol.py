"""Small text protocol shared by the desktop UI and Arduino firmware."""

from __future__ import annotations


def set_angle(channel: int, angle: int) -> str:
    return f"SET,{channel},{angle}\n"


def set_calibration(channel: int, min_us: int, center_us: int, max_us: int) -> str:
    return f"CAL,{channel},{min_us},{center_us},{max_us}\n"


def set_motion_profile(
    channel: int,
    enabled: bool,
    max_speed_deg_s: int,
    acceleration_deg_s2: int,
) -> str:
    return f"MOTION,{channel},{int(enabled)},{max_speed_deg_s},{acceleration_deg_s2}\n"


def set_fsr_calibration(
    finger_index: int,
    contact_threshold: int,
    grip_threshold: int,
    max_threshold: int,
    invert_close: bool = False,
    fsr_enabled: bool = True,
) -> str:
    return (
        f"FSRCAL,{finger_index},{contact_threshold},"
        f"{grip_threshold},{max_threshold},{int(invert_close)},{int(fsr_enabled)}\n"
    )


def set_fsr_guard(enabled: bool) -> str:
    return f"FSRGUARD,{int(enabled)}\n"


def tare_fsr() -> str:
    return "FSRTARE\n"


def grip_command(action: str) -> str:
    return f"GRIP,{action.upper()}\n"


def set_optical_calibration(
    motion_threshold: int,
    squal_threshold: int,
    window_samples: int | None = None,
    divisor: int | None = None,
    smoothing_pct: int | None = None,
    creep_counts: int | None = None,
) -> str:
    base = f"OPTCAL,{int(motion_threshold)},{int(squal_threshold)}"
    if (
        window_samples is not None
        and divisor is not None
        and smoothing_pct is not None
    ):
        base = f"{base},{int(window_samples)},{int(divisor)},{int(smoothing_pct)}"
        if creep_counts is not None:
            base = f"{base},{int(creep_counts)}"
    return f"{base}\n"


def set_optical_led(enabled: bool) -> str:
    return f"OPTLED,{int(enabled)}\n"


def zero_optical() -> str:
    return "OPTZERO\n"


def set_lidar_and_loop_config(
    trigger_mm: int,
    dwell_ms: int,
    slip_vel_mm_s: int,
    release_ms: int,
    boost_step: int,
    hold_deadband: int,
    grip_timeout_ms: int = 2200,
    slip_speed_pct: int = 14,
    slip_confirm_ms: int = 350,
    palm_zone_mm: int = 45,
) -> str:
    return (
        f"LOOPCAL,{trigger_mm},{dwell_ms},{slip_vel_mm_s},"
        f"{release_ms},{boost_step},{hold_deadband},"
        f"{grip_timeout_ms},{slip_speed_pct},{slip_confirm_ms},{palm_zone_mm}\n"
    )


def set_auto_modes(
    auto_lidar_grip: bool,
    slip_detection: bool,
    force_hold: bool = True,
    slip_sensor_mode: int = 0,
) -> str:
    return (
        f"AUTOMODE,{int(auto_lidar_grip)},{int(slip_detection)},"
        f"{int(force_hold)},{int(slip_sensor_mode)}\n"
    )


def set_slip_evidence_config(
    evidence_mode: int = 0,
    required_hits: int = 3,
    window_ms: int = 600,
    lidar_slip_enabled: bool = False,
    min_opt_trust_pct: int | None = None,
) -> str:
    base = (
        f"SLIPCAL,{int(evidence_mode)},{int(required_hits)},"
        f"{int(window_ms)},{int(lidar_slip_enabled)}"
    )
    if min_opt_trust_pct is not None:
        return f"{base},{int(min_opt_trust_pct)}\n"
    return f"{base}\n"


def set_slip_boost_config(
    interval_ms: int,
    max_total_boost: int,
    decay_step: int | None = None,
    decay_interval_ms: int | None = None,
    decay_delay_ms: int | None = None,
    fast_slip_max_mult: int | None = None,
    repeat_bonus_pct: int | None = None,
    relock_move_deg: int | None = None,
    arm_pause_resume_ms: int | None = None,
) -> str:
    base = f"BOOSTCAL,{int(interval_ms)},{int(max_total_boost)}"
    if decay_step is not None and decay_interval_ms is not None and decay_delay_ms is not None:
        base = f"{base},{int(decay_step)},{int(decay_interval_ms)},{int(decay_delay_ms)}"
        if fast_slip_max_mult is not None and repeat_bonus_pct is not None:
            base = f"{base},{int(fast_slip_max_mult)},{int(repeat_bonus_pct)}"
            if relock_move_deg is not None:
                base = f"{base},{int(relock_move_deg)}"
                if arm_pause_resume_ms is not None:
                    base = f"{base},{int(arm_pause_resume_ms)}"
    return f"{base}\n"


def parse_line(line: str) -> tuple[str, list[str]]:
    parts = line.strip().split(",")
    return (parts[0].upper(), parts[1:]) if parts and parts[0] else ("", [])
