"""Pre-optimized A2212 1000KV presets for 6-Step Sensorless and FOC SVPWM."""
from __future__ import annotations

from dataclasses import dataclass

from esc_gui.protocol import (
    FOC_SENSOR_HYBRID,
    FOC_SENSOR_MT6701,
    FOC_SENSOR_OBSERVER,
    FOC_SENSOR_SMO,
    build_foc_adv,
    build_foc_cfg,
    build_foc_pi,
    build_foc_v4,
    build_foc_v5,
    build_sl_cfg,
    build_sl_pi,
)


@dataclass(frozen=True)
class Optimized6StepPreset:
    pole_pairs: int = 7
    align_duty_pm: int = 75
    align_ms: int = 250
    ramp_duty_pm: int = 90
    ramp_start_us: int = 13000
    ramp_end_us: int = 1400
    blanking_pct: int = 10
    zcd_filter: int = 2
    advance_deg: int = 10
    kp_milli: int = 28
    ki_milli: int = 145
    default_rpm: int = 2500
    default_duty_pm: int = 180
    rpm_presets: tuple[int, ...] = (1800, 2500, 3500, 4500)
    duty_presets_pm: tuple[int, ...] = (120, 180, 240, 320)


@dataclass(frozen=True)
class OptimizedFocPreset:
    pole_pairs: int = 7
    default_rs_mohm: int = 105
    default_ls_uh: int = 25
    default_flux_uwb: int = 895
    curr_bw_hz: int = 250
    iq_max_ma: int = 6000
    obs_bw_rads: int = 2000
    spd_kp_ua_per_rpm: int = 2000
    spd_ki_ua_per_rpms: int = 12000
    slew_rpm_s: int = 6000
    fw_max_ma: int = 0
    regen_start_mv: int = 12800
    regen_max_mv: int = 13600
    fly_en: bool = True
    dob_bw_hz: int = 15
    j_0p1_ukgm2: int = 45
    mod_max_pm: int = 900
    deadtime_pm: int = 12
    h6_kr_mohm: int = 700
    delay_comp_en: bool = True
    default_rpm: int = 2500
    default_iq_ma: int = 1000
    rpm_presets: tuple[int, ...] = (1000, 2500, 4000, 6000)
    iq_presets_ma: tuple[int, ...] = (500, 1000, 1800, 2500)


OPT_6STEP = Optimized6StepPreset()
OPT_FOC = OptimizedFocPreset()

FOC_OBSERVER_CHOICES: tuple[tuple[str, int], ...] = (
    ("Hybrid (SMO + Ortega)", FOC_SENSOR_HYBRID),
    ("SMO (Sliding-Mode)", FOC_SENSOR_SMO),
    ("Ortega Flux Observer", FOC_SENSOR_OBSERVER),
    ("Encoder MT6701 (I2C1)", FOC_SENSOR_MT6701),
)


def build_optimized_6step_frames() -> list[str]:
    """Return pre-tuned 6-Step IMC commands for A2212 1000KV."""
    return [
        build_sl_cfg(
            OPT_6STEP.pole_pairs,
            OPT_6STEP.align_duty_pm,
            OPT_6STEP.align_ms,
            OPT_6STEP.ramp_duty_pm,
            OPT_6STEP.ramp_start_us,
            OPT_6STEP.ramp_end_us,
            OPT_6STEP.blanking_pct,
            OPT_6STEP.zcd_filter,
            OPT_6STEP.advance_deg,
        ),
        build_sl_pi(OPT_6STEP.kp_milli, OPT_6STEP.ki_milli),
    ]


def build_optimized_foc_frames(
    rs_mohm: int,
    ls_uh: int,
    flux_uwb: int,
    include_cfg: bool = True,
) -> list[str]:
    """Return pre-tuned FOC v3.4/v3.5 commands using identified motor parameters."""
    frames: list[str] = []
    if include_cfg:
        rs_safe = max(10, min(20000, int(rs_mohm)))
        ls_safe = max(3, min(50000, int(ls_uh)))
        fl_safe = max(50, min(200000, int(flux_uwb)))
        frames.append(
            build_foc_cfg(
                OPT_FOC.pole_pairs,
                rs_safe,
                ls_safe,
                fl_safe,
                OPT_FOC.curr_bw_hz,
                OPT_FOC.iq_max_ma,
                OPT_FOC.obs_bw_rads,
            )
        )
    frames.extend(
        [
            build_foc_pi(OPT_FOC.spd_kp_ua_per_rpm, OPT_FOC.spd_ki_ua_per_rpms),
            build_foc_adv(
                OPT_FOC.slew_rpm_s,
                OPT_FOC.fw_max_ma,
                OPT_FOC.regen_start_mv,
                OPT_FOC.regen_max_mv,
                OPT_FOC.fly_en,
            ),
            build_foc_v4(OPT_FOC.dob_bw_hz, OPT_FOC.j_0p1_ukgm2, OPT_FOC.mod_max_pm),
            build_foc_v5(OPT_FOC.deadtime_pm, OPT_FOC.h6_kr_mohm, OPT_FOC.delay_comp_en),
        ]
    )
    return frames
