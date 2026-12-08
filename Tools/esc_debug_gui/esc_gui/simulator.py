"""Physics-accurate Mock ESC_BTL_01122026 board simulator for offline testing & TDD.

Models:
  - Exact nodal circuit of R27/R29, R31/R33, R32/R34 (10k / 2.4k) + R39/R40/R41 (10k star)
  - LM339DR ZCD comparators (U_x vs V_N)
  - INA240A1DR (Gain 20, Rshunt 2 mOhm, Vref = VDDA/2) with schematic-accurate polarities:
      I_Total = +40 mV/A, I_U/V/W = -40 mV/A (out to motor)
  - Identical safety interlock, watchdog, pulse timer, OCP/UVP/OVP, and fault latch to C99 firmware
"""
from __future__ import annotations

from enum import Enum
import math
import random
from typing import Optional

from esc_gui.protocol import (
    ADC_MAX_RAW,
    CURR_SENS_MV_PER_A,
    ESC_FAULT_NONE,
    ESC_FAULT_OCP_PHASE,
    ESC_FAULT_OCP_TOTAL,
    ESC_FAULT_OVP,
    ESC_FAULT_SHOOT_THROUGH_REQ,
    ESC_FAULT_UVP,
    ESC_FAULT_WATCHDOG,
    ESC_MODE_FAULT,
    ESC_MODE_FOC,
    ESC_MODE_IDLE,
    ESC_MODE_PWM,
    ESC_MODE_SENSORLESS,
    ESC_MODE_STATIC,
    ESC_MODE_STEP6,
    FOC_SENSOR_HYBRID,
    FOC_SENSOR_MT6701,
    FOC_SENSOR_OBSERVER,
    FOC_SENSOR_OPEN_LOOP,
    FOC_SENSOR_SMO,
    SCOPE_LEN,
    FOC_STATE_ALIGN,
    FOC_STATE_ALIGN_ENC,
    FOC_STATE_CLOSED_IQ,
    FOC_STATE_CLOSED_POS,
    FOC_STATE_CLOSED_RPM,
    FOC_STATE_FLYING_START,
    FOC_STATE_IDENT_FLUX,
    FOC_STATE_IDENT_RS,
    FOC_STATE_IDLE,
    FOC_STATE_IF_RAMP,
    FOC_STATE_OPEN_VQ,
    SL_STATE_ALIGN,
    SL_STATE_CLOSED,
    SL_STATE_IDLE,
    SL_STATE_RAMP,
    STEP6_PAIRS,
    VALID_PHASES,
    VDIV_INV_RATIO,
    VDIV_RATIO,
    verify_frame,
    wrap_frame,
)


class LoadPreset(str, Enum):
    NO_LOAD = "No Load (Open Motor Terminals)"
    PULLUP_1K_U = "1 kOhm Pull-up (+12V -> MOTOR_U)"
    PULLUP_1K_V = "1 kOhm Pull-up (+12V -> MOTOR_V)"
    PULLUP_1K_W = "1 kOhm Pull-up (+12V -> MOTOR_W)"
    LOAD_10OHM_UV = "10 Ohm Test Load (U <-> V, ~1.2A)"
    LOAD_10OHM_VW = "10 Ohm Test Load (V <-> W, ~1.2A)"
    LOAD_10OHM_WU = "10 Ohm Test Load (W <-> U, ~1.2A)"
    LOAD_4OHM_UV = "4 Ohm Heavy Load (U <-> V, ~3.0A OCP Test)"
    A2212_MOTOR = "Motor A2212 1000KV (7 PP Sensorless)"


class EscBoardSimulator:
    def __init__(
        self,
        v_bus_v: float = 12.0,
        vdda_mv: int = 3300,
        load: LoadPreset = LoadPreset.NO_LOAD,
        noise_lsb: float = 1.5,
    ) -> None:
        self.v_bus_v = v_bus_v
        self.vdda_mv = vdda_mv
        self.load = load
        self.noise_lsb = noise_lsb
        self.t_ms = 0

        self.mode = ESC_MODE_IDLE
        self.fault_mask = ESC_FAULT_NONE
        self.static_phase = ["OFF", "OFF", "OFF"]
        self.pwm_phase_mask = 0
        self.pwm_duty_pm = 0
        self.pwm_freq_hz = 16000
        self.pwm_dt_ns = 1000
        self.step6_idx = 0
        self.step6_dir = 0
        self.step6_period_ms = 50
        self.step6_elapsed_ms = 0

        self.imax_ma = 2000
        self.vmin_mv = 9000
        self.vmax_mv = 15500
        self.max_duty_pm = 600
        self.hb_timeout_ms = 600
        self.stream_ms = 50

        # Sensorless 6-Step virtual A2212 1000KV state
        self.sl_state = SL_STATE_IDLE
        self.sl_step_idx = 0
        self.sl_dir = 0
        self.sl_pi_mode = False
        self.sl_target_duty_pm = 0
        self.sl_active_duty_pm = 0.0
        self.sl_target_rpm = 0
        self.sl_rpm_f = 0.0
        self.sl_t_step_us = 20000
        self.sl_elapsed_ms = 0
        self.sl_zcd_locks = 0
        self.sl_zcd_misses = 0
        self.sl_pi_int = 120.0
        self.sl_par = {
            "pole_pairs": 7,
            "align_duty_pm": 75,
            "align_ms": 250,
            "ramp_duty_pm": 90,
            "ramp_start_us": 13000,
            "ramp_end_us": 1400,
            "blanking_pct": 10,
            "zcd_filter": 2,
            "advance_deg": 10,
            "kp_milli": 28,
            "ki_milli": 145,
        }

        # FOC v3.0 virtual A2212 1000KV (bench-identified 2026-12-06) + virtual MT6701 state
        self.foc_state = FOC_STATE_IDLE
        self.foc_sensor = FOC_SENSOR_OBSERVER
        self.foc_target_mode = FOC_STATE_CLOSED_RPM
        self.foc_dir = 0
        self.foc_theta_rad = 0.0
        self.foc_rpm_f = 0.0
        self.foc_target_rpm = 0.0
        self.foc_open_vq_v = 0.0
        self.foc_open_erpm = 0.0
        self.foc_id_a = 0.0
        self.foc_iq_a = 0.0
        self.foc_iq_ref_a = 0.0
        self.foc_vd_v = 0.0
        self.foc_vq_v = 0.0
        self.foc_obs_locked = False
        self.foc_elapsed_ms = 0
        self.foc_spd_int = 0.0
        self.foc_pos_hold_a = 0.0
        self.foc_enc_present = True
        self.foc_enc_cal = False
        self.foc_enc_zero_mdeg = 0
        self.foc_enc_dir = 1
        self.foc_pos_mech_rad = 0.0
        self.foc_pos_target_rad = 0.0
        self.foc_pos_hold_a = 0.0
        self.foc_ident_done = False
        self.foc_ident_ls_done = False
        self.foc_ident_flux_done = False
        self.foc_par = {
            "pole_pairs": 7,
            "rs_mohm": 105,
            "ls_uh": 25,
            "flux_uwb": 895,
            "obs_dt_pm": 21,
            "curr_bw_hz": 350,
            "iq_max_ma": 6000,
            "obs_bw_rads": 2000,
            "spd_kp_ua": 2000,
            "spd_ki_ua": 12000,
            "slew_rpm_s": 6000,
            "fw_max_ma": 0,
            "regen_start_mv": 12800,
            "regen_max_mv": 13600,
            "fly_en": 1,
            "dob_bw_hz": 15,
            "j_0p1_ukgm2": 45,
            "mod_max_pm": 900,
            "deadtime_pm": 12,
            "h6_kr_mohm": 700,
            "delay_comp_en": 1,
            "pos_kp_mrpm": 6000,
            "pos_ki_mrpm": 45000,
            "pos_kd_milli": 150,
            "pos_max_rpm": 1500,
        }
        # v3.5 Scope (512 samples + coherent averaging), ISR DWT profiler & Sector-5 Flash NVM
        self.scope_state = 0  # 0=IDLE, 3=READY
        self.scope_decim = 1
        self.scope_trig = 0
        self.scope_avg = 1
        self.scope_samples: list[tuple[int, int, int, int, int, int, int, int, int, int]] = []
        self._pending_lines: list[str] = []
        self.isr_last_0p1us = 238
        self.isr_max_0p1us = 264
        self.isr_overruns = 0
        self.isr_count = 16000
        self.nvm_seq = 0
        self.nvm_slot = 0
        self.nvm_saved: Optional[dict[str, object]] = None

        self.pulse_active = False
        self.pulse_rem_ms = 0
        self.last_hb_ms = 0
        self.hb_seen = False

        # Slight realistic per-channel zero-offset drift (0..6 mV)
        self.hw_zero_mv = [vdda_mv / 2.0, vdda_mv / 2.0, vdda_mv / 2.0, vdda_mv / 2.0]
        self.cal_zero_mv = [vdda_mv // 2] * 4
        self.calibrated = False
        self._rng = random.Random(42)

    def drain_pending_lines(self) -> list[str]:
        out = self._pending_lines
        self._pending_lines = []
        return out

    def _populate_scope_capture(self, decim: int, trig: int, avg: int = 1) -> None:
        self.scope_decim = decim
        self.scope_trig = trig
        self.scope_avg = avg
        fs = 16000.0 / float(decim)
        dt = 1.0 / fs
        pp = max(1, int(self.foc_par["pole_pairs"]))
        rpm = self.foc_rpm_f if abs(self.foc_rpm_f) > 50.0 else 3000.0
        iq_a = self.foc_iq_a if abs(self.foc_iq_a) > 0.05 else 1.5
        id_a = self.foc_id_a
        vd_mv = int(round(self.foc_vd_v * 1000.0))
        vq_mv = int(round((self.foc_vq_v if abs(self.foc_vq_v) > 0.1 else 2.4) * 1000.0))
        vbus_mv = int(round(self.v_bus_v * 1000.0))
        w_e = rpm * pp * (2.0 * math.pi / 60.0)
        th = 0.0 if trig == 1 else self.foc_theta_rad
        if self.foc_par["mod_max_pm"] > 950:
            ovm_h5 = 0.14
        elif self.foc_par["h6_kr_mohm"] >= 300:
            ovm_h5 = 0.025
        elif self.foc_par["deadtime_pm"] > 0:
            ovm_h5 = 0.08
        else:
            ovm_h5 = 0.13
        noise_sigma = 0.032 / math.sqrt(float(max(1, avg)))
        buf: list[tuple[int, int, int, int, int, int, int, int, int, int]] = []
        for k in range(SCOPE_LEN):
            t = k * dt
            ang = (th + w_e * t) % (2.0 * math.pi)
            c, s = math.cos(ang), math.sin(ang)
            ia = id_a * c - iq_a * s + ovm_h5 * iq_a * math.sin(5.0 * ang) + self._rng.gauss(0.0, noise_sigma)
            ib = id_a * s + iq_a * c - ovm_h5 * iq_a * math.cos(5.0 * ang) + self._rng.gauss(0.0, noise_sigma)
            iu = ia
            iv = -0.5 * ia + 0.8660254 * ib
            iw = -0.5 * ia - 0.8660254 * ib
            th_cdeg = int(round(ang * (18000.0 / math.pi))) % 36000
            buf.append((
                int(round(iu * 1000.0)),
                int(round(iv * 1000.0)),
                int(round(iw * 1000.0)),
                int(round(id_a * 1000.0)),
                int(round(iq_a * 1000.0)),
                vd_mv,
                vq_mv,
                th_cdeg,
                vbus_mv,
                int(round(rpm)),
            ))
        self.scope_samples = buf
        self.scope_state = 3

    def _clear_outputs(self) -> None:
        self.static_phase = ["OFF", "OFF", "OFF"]
        self.pwm_phase_mask = 0
        self.pwm_duty_pm = 0
        self.pulse_active = False
        self.pulse_rem_ms = 0
        self.step6_elapsed_ms = 0
        self.sl_state = SL_STATE_IDLE
        self.sl_pi_mode = False
        self.sl_target_duty_pm = 0
        self.sl_active_duty_pm = 0.0
        self.sl_target_rpm = 0
        self.sl_rpm_f = 0.0
        self.sl_zcd_locks = 0
        self.sl_zcd_misses = 0
        self.foc_state = FOC_STATE_IDLE
        self.foc_rpm_f = 0.0
        self.foc_id_a = 0.0
        self.foc_iq_a = 0.0
        self.foc_iq_ref_a = 0.0
        self.foc_vd_v = 0.0
        self.foc_vq_v = 0.0
        self.foc_obs_locked = False
        self.foc_elapsed_ms = 0
        self.foc_spd_int = 0.0
        self.foc_pos_hold_a = 0.0

    def _latch_fault(self, bit: int) -> None:
        self._clear_outputs()
        self.fault_mask |= bit
        self.mode = ESC_MODE_FAULT

    def _is_active(self) -> bool:
        return self.mode in (
            ESC_MODE_STATIC,
            ESC_MODE_PWM,
            ESC_MODE_STEP6,
            ESC_MODE_SENSORLESS,
            ESC_MODE_FOC,
        )

    def _solve_physics(self) -> tuple[list[int], int, list[int], int, int, list[int]]:
        """Solve exact nodal voltages & currents for current drive state and load preset."""
        vbus = max(0.0, self.v_bus_v)
        # Determine effective phase voltages (None = floating) & motor phase currents (A, + out to motor)
        phase_v: list[Optional[float]] = [None, None, None]
        phase_i_a = [0.0, 0.0, 0.0]

        if self.mode == ESC_MODE_STATIC:
            for i in range(3):
                if self.static_phase[i] == "HI":
                    phase_v[i] = vbus
                elif self.static_phase[i] == "LO":
                    phase_v[i] = 0.0
        elif self.mode == ESC_MODE_PWM:
            duty = self.pwm_duty_pm / 1000.0
            for i in range(3):
                if (self.pwm_phase_mask >> i) & 1:
                    phase_v[i] = vbus * duty
        elif self.mode == ESC_MODE_STEP6:
            hi_name, lo_name = STEP6_PAIRS[self.step6_idx % 6]
            hi_i = VALID_PHASES.index(hi_name)
            lo_i = VALID_PHASES.index(lo_name)
            phase_v[hi_i] = vbus * (self.pwm_duty_pm / 1000.0)
            phase_v[lo_i] = 0.0
        elif self.mode == ESC_MODE_SENSORLESS and self.sl_state != SL_STATE_IDLE:
            hi_name, lo_name = STEP6_PAIRS[self.sl_step_idx % 6]
            hi_i = VALID_PHASES.index(hi_name)
            lo_i = VALID_PHASES.index(lo_name)
            duty = self.sl_active_duty_pm / 1000.0
            phase_v[hi_i] = vbus * duty
            phase_v[lo_i] = 0.0
            # Virtual A2212 no-load motor current (~0.35 A base + 1.1 A * duty)
            i_motor = 0.35 + 1.1 * duty
            phase_i_a[hi_i] += i_motor
            phase_i_a[lo_i] -= i_motor
        elif self.mode == ESC_MODE_FOC and self.foc_state not in (FOC_STATE_IDLE, FOC_STATE_FLYING_START):
            c = math.cos(self.foc_theta_rad)
            s = math.sin(self.foc_theta_rad)
            i_alpha = self.foc_id_a * c - self.foc_iq_a * s
            i_beta = self.foc_id_a * s + self.foc_iq_a * c
            phase_i_a[0] = i_alpha
            phase_i_a[1] = -0.5 * i_alpha + 0.8660254 * i_beta
            phase_i_a[2] = -0.5 * i_alpha - 0.8660254 * i_beta
            v_alpha = self.foc_vd_v * c - self.foc_vq_v * s
            v_beta = self.foc_vd_v * s + self.foc_vq_v * c
            v_mid = 0.5 * vbus
            phase_v[0] = max(0.0, min(vbus, v_mid + v_alpha))
            phase_v[1] = max(0.0, min(vbus, v_mid - 0.5 * v_alpha + 0.8660254 * v_beta))
            phase_v[2] = max(0.0, min(vbus, v_mid - 0.5 * v_alpha - 0.8660254 * v_beta))

        # Apply external test load effects
        extra_i_bus_a = 0.0
        pullup_map = {
            LoadPreset.PULLUP_1K_U: 0,
            LoadPreset.PULLUP_1K_V: 1,
            LoadPreset.PULLUP_1K_W: 2,
        }
        if self.load in pullup_map:
            p = pullup_map[self.load]
            if phase_v[p] is None:
                # 1 kOhm pull-up vs ~12.09 kOhm divider+star load -> ~11.08V
                phase_v[p] = vbus * (12090.0 / 13090.0)
            elif phase_v[p] < 0.5:
                # FET N sinks 12V / 1k = 12 mA from pull-up (into phase -> negative motor current)
                i_pu = vbus / 1000.0
                phase_i_a[p] -= i_pu
                extra_i_bus_a += i_pu

        load_pair_map = {
            LoadPreset.LOAD_10OHM_UV: (0, 1, 10.0),
            LoadPreset.LOAD_10OHM_VW: (1, 2, 10.0),
            LoadPreset.LOAD_10OHM_WU: (2, 0, 10.0),
            LoadPreset.LOAD_4OHM_UV: (0, 1, 4.0),
        }
        if self.load in load_pair_map:
            a, b, r_load = load_pair_map[self.load]
            va, vb = phase_v[a], phase_v[b]
            if va is not None and vb is not None:
                i_ab = (va - vb) / r_load
                phase_i_a[a] += i_ab
                phase_i_a[b] -= i_ab
                extra_i_bus_a += abs(i_ab)
            elif va is not None and vb is None:
                phase_v[b] = va * (12090.0 / (12090.0 + r_load))
            elif vb is not None and va is None:
                phase_v[a] = vb * (12090.0 / (12090.0 + r_load))

        # Exact 4-node Gauss elimination for [U_U, U_V, U_W, V_N] with Rtop=10k, Rbot=2.4k, Rstar=10k
        # Analytical closed-form since V_N = (U_U + U_V + U_W)/3:
        # For each phase i: g_i * U_i - (1/10k) * V_N = src_i
        # => U_i = (src_i + V_N/10k) / g_i
        # Sum over i -> 3*V_N = sum(src_i/g_i) + V_N * sum(1/(10k*g_i))
        g_bot = 1.0 / 2400.0
        g_top = 1.0 / 10000.0
        g_star = 1.0 / 10000.0

        g = []
        src = []
        for i in range(3):
            if phase_v[i] is not None:
                g.append(g_bot + g_star + g_top)
                src.append(phase_v[i] * g_top)
            else:
                g.append(g_bot + g_star)
                src.append(0.0)

        denom = 3.0 - sum(g_star / gi for gi in g)
        v_n = sum(si / gi for si, gi in zip(src, g)) / denom
        u_pin_v = [(src[i] + g_star * v_n) / g[i] for i in range(3)]

        # LM339 ZCD comparator outputs (active HIGH when U_x > V_N + 5 mV margin)
        zcd_mask = 0
        for i in range(3):
            if u_pin_v[i] > v_n + 0.005:
                zcd_mask |= 1 << i

        # Bus current: 20 mA idle (if vbus > 6V) + PWM gate charge + load current
        i_idle_a = 0.020 if vbus >= 6.0 else 0.0
        i_pwm_a = 0.035 if self.mode in (ESC_MODE_PWM, ESC_MODE_STEP6, ESC_MODE_SENSORLESS, ESC_MODE_FOC) else 0.0
        if self.mode == ESC_MODE_SENSORLESS and self.sl_state != SL_STATE_IDLE:
            extra_i_bus_a += 0.35 + 1.1 * (self.sl_active_duty_pm / 1000.0)
        elif self.mode == ESC_MODE_FOC and self.foc_state != FOC_STATE_IDLE:
            p_elec = 1.5 * (self.foc_vd_v * self.foc_id_a + self.foc_vq_v * self.foc_iq_a)
            extra_i_bus_a += max(0.05, p_elec / max(vbus, 6.0))
        i_total_a = i_idle_a + i_pwm_a + extra_i_bus_a

        # Pin voltages (mV) matching schematic polarities
        pin_mv = [0.0] * 8
        for i in range(3):
            # Phase INA240: IN- at FET, IN+ at MOTOR => -40 mV/A for positive motor current!
            pin_mv[i] = self.hw_zero_mv[i] - phase_i_a[i] * CURR_SENS_MV_PER_A
        pin_mv[3] = self.hw_zero_mv[3] + i_total_a * CURR_SENS_MV_PER_A
        pin_mv[4] = vbus * 1000.0 * VDIV_RATIO
        for i in range(3):
            pin_mv[5 + i] = u_pin_v[i] * 1000.0

        raw = []
        for mv in pin_mv:
            val = mv * ADC_MAX_RAW / self.vdda_mv
            if self.noise_lsb > 0.0:
                val += self._rng.gauss(0.0, self.noise_lsb)
            raw.append(int(min(max(round(val), 0), ADC_MAX_RAW)))

        # Firmware-equivalent conversions using cal_zero_mv
        conv_pin_mv = [int(round(r * self.vdda_mv / ADC_MAX_RAW)) for r in raw]
        i_ph_ma = [int(round(-(conv_pin_mv[i] - self.cal_zero_mv[i]) * 1000.0 / 40.0)) for i in range(3)]
        i_tot_ma = int(round((conv_pin_mv[3] - self.cal_zero_mv[3]) * 1000.0 / 40.0))
        v_bus_mv = int(round(conv_pin_mv[4] * VDIV_INV_RATIO))
        v_ph_mv = [int(round(conv_pin_mv[5 + i] * VDIV_INV_RATIO)) for i in range(3)]

        return raw, zcd_mask, i_ph_ma, i_tot_ma, v_bus_mv, v_ph_mv

    def _check_faults(self, check_uvp: bool) -> int:
        _, _, i_ph_ma, i_tot_ma, v_bus_mv, _ = self._solve_physics()
        f = ESC_FAULT_NONE
        if abs(i_tot_ma) > self.imax_ma:
            f |= ESC_FAULT_OCP_TOTAL
        if any(abs(x) > self.imax_ma for x in i_ph_ma):
            f |= ESC_FAULT_OCP_PHASE
        if v_bus_mv > self.vmax_mv:
            f |= ESC_FAULT_OVP
        if check_uvp and v_bus_mv < self.vmin_mv:
            f |= ESC_FAULT_UVP
        return f

    def _fet_mask(self) -> int:
        if self.mode in (ESC_MODE_IDLE, ESC_MODE_FAULT):
            return 0
        mask = 0
        if self.mode == ESC_MODE_STATIC:
            for i, dr in enumerate(self.static_phase):
                if dr == "HI":
                    mask |= 1 << (i * 2)
                elif dr == "LO":
                    mask |= 1 << (i * 2 + 1)
        elif self.mode == ESC_MODE_PWM:
            for i in range(3):
                if (self.pwm_phase_mask >> i) & 1:
                    mask |= (1 << (i * 2)) | (1 << (i * 2 + 1))
        elif self.mode == ESC_MODE_STEP6:
            hi_name, lo_name = STEP6_PAIRS[self.step6_idx % 6]
            mask |= 1 << (VALID_PHASES.index(hi_name) * 2)
            mask |= 1 << (VALID_PHASES.index(lo_name) * 2 + 1)
        elif self.mode == ESC_MODE_SENSORLESS and self.sl_state != SL_STATE_IDLE:
            hi_name, lo_name = STEP6_PAIRS[self.sl_step_idx % 6]
            mask |= 1 << (VALID_PHASES.index(hi_name) * 2)
            mask |= 1 << (VALID_PHASES.index(lo_name) * 2 + 1)
        elif self.mode == ESC_MODE_FOC and self.foc_state not in (FOC_STATE_IDLE, FOC_STATE_FLYING_START):
            mask = 0x3F
        return mask

    def step(self, dt_ms: int) -> None:
        """Advance simulator clock by dt_ms in 5 ms control steps."""
        remaining = max(0, int(dt_ms))
        while remaining > 0:
            inc = min(5, remaining)
            self.t_ms += inc
            remaining -= inc

            active = self._is_active()
            f = self._check_faults(check_uvp=active)
            if f != ESC_FAULT_NONE:
                self._latch_fault(f)
                continue

            if not active:
                continue

            if self.hb_seen and (self.t_ms - self.last_hb_ms) > self.hb_timeout_ms:
                self._latch_fault(ESC_FAULT_WATCHDOG)
                continue

            if self.mode == ESC_MODE_STATIC and self.pulse_active:
                if inc >= self.pulse_rem_ms:
                    self._clear_outputs()
                    self.mode = ESC_MODE_IDLE
                    continue
                self.pulse_rem_ms -= inc

            if self.mode == ESC_MODE_STEP6:
                self.step6_elapsed_ms += inc
                if self.step6_elapsed_ms >= self.step6_period_ms:
                    self.step6_elapsed_ms %= self.step6_period_ms
                    delta = 1 if self.step6_dir == 0 else 5
                    self.step6_idx = (self.step6_idx + delta) % 6

            if self.mode == ESC_MODE_SENSORLESS and self.sl_state != SL_STATE_IDLE:
                self._step_sensorless(inc)

            if self.mode == ESC_MODE_FOC and self.foc_state != FOC_STATE_IDLE:
                self._step_foc(inc)

    def _step_sensorless(self, dt_ms: int) -> None:
        self.sl_elapsed_ms += dt_ms
        pp = max(1, int(self.sl_par["pole_pairs"]))
        delta_step = 1 if self.sl_dir == 0 else 5

        if self.sl_state == SL_STATE_ALIGN:
            self.sl_active_duty_pm = float(min(self.sl_par["align_duty_pm"], self.max_duty_pm))
            self.sl_rpm_f = 0.0
            if self.sl_elapsed_ms >= int(self.sl_par["align_ms"]):
                self.sl_state = SL_STATE_RAMP
                self.sl_elapsed_ms = 0
                self.sl_t_step_us = int(self.sl_par["ramp_start_us"])
                self.sl_active_duty_pm = float(min(self.sl_par["ramp_duty_pm"], self.max_duty_pm))
        elif self.sl_state == SL_STATE_RAMP:
            self.sl_step_idx = (self.sl_step_idx + delta_step) % 6
            self.sl_t_step_us = max(int(self.sl_par["ramp_end_us"]), int(self.sl_t_step_us * 0.94))
            self.sl_rpm_f = 10_000_000.0 / (self.sl_t_step_us * pp)
            self.sl_zcd_locks += 1
            if self.sl_t_step_us <= int(self.sl_par["ramp_end_us"]) and self.sl_zcd_locks >= 6:
                self.sl_state = SL_STATE_CLOSED
                self.sl_pi_int = self.sl_active_duty_pm
        elif self.sl_state == SL_STATE_CLOSED:
            self.sl_step_idx = (self.sl_step_idx + delta_step) % 6
            self.sl_zcd_locks = min(60000, self.sl_zcd_locks + 1)
            if self.sl_pi_mode:
                err = self.sl_target_rpm - self.sl_rpm_f
                kp = self.sl_par["kp_milli"] / 1000.0
                ki = self.sl_par["ki_milli"] / 1000.0
                self.sl_pi_int = min(
                    float(self.max_duty_pm),
                    max(80.0, self.sl_pi_int + err * ki * (dt_ms / 1000.0)),
                )
                desired = min(float(self.max_duty_pm), max(80.0, self.sl_pi_int + err * kp))
            else:
                desired = float(min(self.sl_target_duty_pm, self.max_duty_pm))
            max_delta = 600.0 * (dt_ms / 1000.0)
            diff = desired - self.sl_active_duty_pm
            if abs(diff) > max_delta:
                self.sl_active_duty_pm += max_delta if diff > 0 else -max_delta
            else:
                self.sl_active_duty_pm = desired

            # A2212 1000KV mechanical inertia: steady RPM ~ duty * Vbus * 1000 * 0.90
            target_mech_rpm = (self.sl_active_duty_pm / 1000.0) * max(self.v_bus_v, 0.0) * 900.0
            alpha = min(1.0, dt_ms / 90.0)
            self.sl_rpm_f += (target_mech_rpm - self.sl_rpm_f) * alpha
            erpm = max(100.0, self.sl_rpm_f * pp)
            self.sl_t_step_us = max(100, min(50000, int(round(10_000_000.0 / erpm))))

    def _step_foc(self, dt_ms: int) -> None:
        dt_s = dt_ms * 0.001
        self.foc_elapsed_ms += dt_ms
        pp = max(1, int(self.foc_par["pole_pairs"]))
        rs = self.foc_par["rs_mohm"] * 0.001
        flux = self.foc_par["flux_uwb"] * 1.0e-6
        iq_max = min(self.foc_par["iq_max_ma"] * 0.001, max(0.5, (self.imax_ma - 100) * 0.001))
        sign = -1.0 if self.foc_dir else 1.0

        if self.foc_state == FOC_STATE_OPEN_VQ:
            self.foc_id_a = 0.0
            self.foc_iq_a = min(0.8, self.foc_open_vq_v / max(rs * 8.0, 0.5)) * sign
            self.foc_vd_v = 0.0
            self.foc_vq_v = self.foc_open_vq_v * sign
            self.foc_rpm_f = (self.foc_open_erpm / pp) * sign
            self.foc_obs_locked = abs(self.foc_open_erpm) >= 3500.0
        elif self.foc_state == FOC_STATE_IDENT_RS:
            self.foc_id_a = 1.5
            self.foc_iq_a = 0.0
            self.foc_iq_ref_a = 0.0
            self.foc_vd_v = 1.5 * rs
            self.foc_vq_v = 0.0
            self.foc_rpm_f = 0.0
            if self.foc_elapsed_ms >= 350:
                self.foc_ident_done = True
                self.foc_ident_ls_done = True
                self.foc_state = FOC_STATE_IDLE
                self.mode = ESC_MODE_IDLE
                self._clear_outputs()
                return
        elif self.foc_state == FOC_STATE_IDENT_FLUX:
            self.foc_id_a = 0.0
            self.foc_iq_a = 1.5
            self.foc_iq_ref_a = 1.5
            self.foc_rpm_f = 1500.0 * min(1.0, self.foc_elapsed_ms / 300.0)
            w_e = self.foc_rpm_f * pp * (2.0 * math.pi / 60.0)
            self.foc_vd_v = 0.0
            self.foc_vq_v = 1.5 * rs + flux * w_e
            if self.foc_elapsed_ms >= 500:
                self.foc_ident_flux_done = True
                self.foc_state = FOC_STATE_IDLE
                self.mode = ESC_MODE_IDLE
                self._clear_outputs()
                return
        elif self.foc_state == FOC_STATE_FLYING_START:
            self.foc_id_a = 0.0
            self.foc_iq_a = 0.0
            self.foc_vd_v = 0.0
            self.foc_vq_v = 0.0
            if self.foc_elapsed_ms >= 35:
                self.foc_state = FOC_STATE_ALIGN
                self.foc_elapsed_ms = 0
        elif self.foc_state == FOC_STATE_ALIGN_ENC:
            self.foc_id_a = 1.5
            self.foc_iq_a = 0.0
            self.foc_vd_v = 1.5 * rs
            self.foc_vq_v = 0.0
            self.foc_rpm_f = 0.0
            if self.foc_elapsed_ms >= 450:
                self.foc_enc_cal = True
                self.foc_enc_zero_mdeg = 12345
                self.foc_enc_dir = 1
                self.foc_state = FOC_STATE_IDLE
                self.mode = ESC_MODE_IDLE
                self._clear_outputs()
                return
        elif self.foc_state == FOC_STATE_ALIGN:
            self.foc_id_a = 1.2
            self.foc_iq_a = 0.0
            self.foc_vd_v = 1.2 * rs
            self.foc_vq_v = 0.0
            self.foc_rpm_f = 0.0
            self.foc_obs_locked = False
            if self.foc_elapsed_ms >= 180:
                self.foc_state = FOC_STATE_IF_RAMP
                self.foc_elapsed_ms = 0
        elif self.foc_state == FOC_STATE_IF_RAMP:
            frac = min(1.0, self.foc_elapsed_ms / 350.0)
            self.foc_id_a = 0.25 * (1.0 - frac)
            self.foc_iq_a = 1.2 * sign
            self.foc_rpm_f = (200.0 + 1300.0 * frac) * sign
            w_e = self.foc_rpm_f * pp * (2.0 * math.pi / 60.0)
            self.foc_vd_v = self.foc_id_a * rs
            self.foc_vq_v = self.foc_iq_a * rs + flux * w_e
            if frac >= 1.0:
                self.foc_obs_locked = True
                self.foc_state = self.foc_target_mode
                self.foc_spd_int = 0.35 * sign
        elif self.foc_state == FOC_STATE_CLOSED_IQ:
            self.foc_obs_locked = self.foc_sensor in (FOC_SENSOR_OBSERVER, FOC_SENSOR_SMO, FOC_SENSOR_HYBRID)
            self.foc_id_a = 0.0
            self.foc_iq_a += (self.foc_iq_ref_a - self.foc_iq_a) * min(1.0, dt_s * 40.0)
            # No-load equilibrium: iq_nl ~ 0.25 + 0.00012 * |rpm|
            target_rpm = max(-6000.0, min(6000.0, self.foc_iq_a * 2800.0))
            self.foc_rpm_f += (target_rpm - self.foc_rpm_f) * min(1.0, dt_s * 6.0)
            w_e = self.foc_rpm_f * pp * (2.0 * math.pi / 60.0)
            self.foc_vd_v = 0.0
            self.foc_vq_v = self.foc_iq_a * rs + flux * w_e
        elif self.foc_state == FOC_STATE_CLOSED_RPM:
            self.foc_obs_locked = self.foc_sensor in (FOC_SENSOR_OBSERVER, FOC_SENSOR_SMO, FOC_SENSOR_HYBRID)
            ref_rpm = self.foc_target_rpm * sign
            err = ref_rpm - self.foc_rpm_f
            kp = self.foc_par["spd_kp_ua"] * 1.0e-6
            ki = self.foc_par["spd_ki_ua"] * 1.0e-6
            self.foc_spd_int = max(-iq_max, min(iq_max, self.foc_spd_int + err * ki * dt_s))
            self.foc_iq_ref_a = max(-iq_max, min(iq_max, self.foc_spd_int + err * kp))
            self.foc_id_a = 0.0
            self.foc_iq_a += (self.foc_iq_ref_a - self.foc_iq_a) * min(1.0, dt_s * 50.0)
            # First-order A2212 mechanical response (tau ~ 160 ms)
            steady_rpm = (self.foc_iq_a - 0.12 * sign) * 6500.0
            self.foc_rpm_f += (steady_rpm - self.foc_rpm_f) * min(1.0, dt_s * 6.5)
            w_e = self.foc_rpm_f * pp * (2.0 * math.pi / 60.0)
            self.foc_vd_v = 0.0
            self.foc_vq_v = self.foc_iq_a * rs + flux * w_e
        elif self.foc_state == FOC_STATE_CLOSED_POS:
            self.foc_obs_locked = False
            err_deg = (self.foc_pos_target_rad - self.foc_pos_mech_rad) * (180.0 / math.pi)
            pos_kp = self.foc_par["pos_kp_mrpm"] * 0.001
            pos_max = float(self.foc_par["pos_max_rpm"])
            brake_rpm = math.sqrt(max(0.0, 3900.0 * abs(err_deg) / 3.0))
            lim_rpm = min(pos_max, max(brake_rpm, min(pos_max, pos_kp * 15.0)))
            vel_cmd = max(-lim_rpm, min(lim_rpm, pos_kp * err_deg))
            self.foc_rpm_f += (vel_cmd - self.foc_rpm_f) * min(1.0, dt_s * 18.0)
            self.foc_id_a = 0.0
            self.foc_iq_ref_a = max(-iq_max, min(iq_max, (vel_cmd - self.foc_rpm_f) * 0.0045))
            self.foc_iq_a += (self.foc_iq_ref_a - self.foc_iq_a) * min(1.0, dt_s * 50.0)
            w_e = self.foc_rpm_f * pp * (2.0 * math.pi / 60.0)
            self.foc_vd_v = 0.0
            self.foc_vq_v = self.foc_iq_a * rs + flux * w_e

        w_m_now = self.foc_rpm_f * (2.0 * math.pi / 60.0)
        self.foc_pos_mech_rad += w_m_now * dt_s
        w_e_now = w_m_now * pp
        self.foc_theta_rad = (self.foc_theta_rad + w_e_now * dt_s) % (2.0 * math.pi)

    def handle_command(self, line: str) -> str:
        try:
            return self._handle_command_inner(line)
        except ValueError:
            return wrap_frame("ERR,PARAM")

    def _handle_command_inner(self, line: str) -> str:
        stripped = line.strip()
        if stripped == "STOP":
            payload = "STOP"
        else:
            payload = verify_frame(stripped)
            if payload is None:
                return wrap_frame("ERR,CRC")

        tok = payload.split(",")
        cmd = tok[0]

        if cmd == "STOP":
            self._clear_outputs()
            if self.mode != ESC_MODE_FAULT:
                self.mode = ESC_MODE_IDLE
            return wrap_frame("OK,STOP")

        if cmd == "PING":
            self.last_hb_ms = self.t_ms
            self.hb_seen = True
            return wrap_frame("OK,PING")

        if cmd == "CLEAR":
            if self._check_faults(check_uvp=False) != ESC_FAULT_NONE:
                return wrap_frame("ERR,CLEAR_UNSAFE")
            self._clear_outputs()
            self.fault_mask = ESC_FAULT_NONE
            self.mode = ESC_MODE_IDLE
            self.last_hb_ms = self.t_ms
            self.hb_seen = True
            return wrap_frame("OK,CLEAR")

        if cmd == "INFO":
            return wrap_frame(
                f"OK,INFO,3.9.0-foc-sensorless-sim,{self.imax_ma},{self.vmin_mv},{self.vmax_mv},"
                f"{self.max_duty_pm},{int(self.calibrated)},"
                f"{self.cal_zero_mv[0]},{self.cal_zero_mv[1]},{self.cal_zero_mv[2]},{self.cal_zero_mv[3]}"
            )

        if cmd == "PHASE" and len(tok) == 4:
            ph, dr = tok[1].upper(), tok[2].upper()
            if ph not in VALID_PHASES or dr not in ("OFF", "HI", "LO"):
                return wrap_frame("ERR,PHASE_PARAM")
            ms = int(tok[3])
            idx = VALID_PHASES.index(ph)
            if self.mode == ESC_MODE_FAULT:
                return wrap_frame("ERR,PHASE_REJECT")
            if dr == "OFF":
                if self.mode != ESC_MODE_STATIC:
                    self._clear_outputs()
                    self.mode = ESC_MODE_IDLE
                else:
                    self.static_phase[idx] = "OFF"
                    if all(x == "OFF" for x in self.static_phase):
                        self._clear_outputs()
                        self.mode = ESC_MODE_IDLE
                return wrap_frame("OK,PHASE")
            if self._check_faults(check_uvp=True) != ESC_FAULT_NONE:
                return wrap_frame("ERR,PHASE_REJECT")
            if self.mode != ESC_MODE_STATIC:
                self._clear_outputs()
            self.static_phase[idx] = dr
            self.mode = ESC_MODE_STATIC
            self.pulse_active = ms > 0
            self.pulse_rem_ms = ms
            self.last_hb_ms = self.t_ms
            self.hb_seen = True
            return wrap_frame("OK,PHASE")

        if cmd == "PAIR" and len(tok) == 4:
            hi, lo = tok[1].upper(), tok[2].upper()
            if hi not in VALID_PHASES or lo not in VALID_PHASES:
                return wrap_frame("ERR,PAIR_PARAM")
            if hi == lo:
                self._latch_fault(ESC_FAULT_SHOOT_THROUGH_REQ)
                return wrap_frame("ERR,PAIR_REJECT")
            if self.mode == ESC_MODE_FAULT or self._check_faults(check_uvp=True) != ESC_FAULT_NONE:
                return wrap_frame("ERR,PAIR_REJECT")
            ms = int(tok[3])
            self._clear_outputs()
            self.static_phase[VALID_PHASES.index(hi)] = "HI"
            self.static_phase[VALID_PHASES.index(lo)] = "LO"
            self.mode = ESC_MODE_STATIC
            self.pulse_active = ms > 0
            self.pulse_rem_ms = ms
            self.last_hb_ms = self.t_ms
            self.hb_seen = True
            return wrap_frame("OK,PAIR")

        if cmd == "PWM" and len(tok) == 5:
            tgt = tok[1].upper()
            duty, freq, dt = int(tok[2]), int(tok[3]), int(tok[4])
            if self.mode == ESC_MODE_FAULT:
                return wrap_frame("ERR,PWM_REJECT")
            if tgt == "OFF" or duty == 0:
                self._clear_outputs()
                self.mode = ESC_MODE_IDLE
                return wrap_frame("OK,PWM")
            mask = 0x07 if tgt == "ALL" else (1 << VALID_PHASES.index(tgt)) if tgt in VALID_PHASES else 0
            if (
                mask == 0
                or duty > self.max_duty_pm
                or not (5000 <= freq <= 25000)
                or not (500 <= dt <= 4000)
                or self._check_faults(check_uvp=True) != ESC_FAULT_NONE
            ):
                return wrap_frame("ERR,PWM_REJECT")
            self._clear_outputs()
            self.mode = ESC_MODE_PWM
            self.pwm_phase_mask = mask
            self.pwm_duty_pm = duty
            self.pwm_freq_hz = freq
            self.pwm_dt_ns = dt
            self.last_hb_ms = self.t_ms
            self.hb_seen = True
            return wrap_frame("OK,PWM")

        if cmd == "STEP6" and len(tok) == 4:
            duty, step_ms, direction = int(tok[1]), int(tok[2]), int(tok[3])
            if self.mode == ESC_MODE_FAULT:
                return wrap_frame("ERR,STEP6_REJECT")
            if duty == 0:
                self._clear_outputs()
                self.mode = ESC_MODE_IDLE
                return wrap_frame("OK,STEP6")
            if (
                duty > self.max_duty_pm
                or not (5 <= step_ms <= 1000)
                or self._check_faults(check_uvp=True) != ESC_FAULT_NONE
            ):
                return wrap_frame("ERR,STEP6_REJECT")
            self._clear_outputs()
            self.mode = ESC_MODE_STEP6
            self.pwm_duty_pm = duty
            self.step6_period_ms = step_ms
            self.step6_dir = 1 if direction else 0
            self.last_hb_ms = self.t_ms
            self.hb_seen = True
            return wrap_frame("OK,STEP6")

        if cmd == "LIMIT" and len(tok) == 5:
            imax, vmin, vmax, max_duty = int(tok[1]), int(tok[2]), int(tok[3]), int(tok[4])
            if not (200 <= imax <= 30000 and 4000 <= vmin < vmax <= 17000 and 50 <= max_duty <= 950):
                return wrap_frame("ERR,LIMIT_RANGE")
            self.imax_ma = imax
            self.vmin_mv = vmin
            self.vmax_mv = vmax
            self.max_duty_pm = max_duty
            return wrap_frame("OK,LIMIT")

        if cmd == "CAL_ZERO":
            if self.mode != ESC_MODE_IDLE:
                return wrap_frame("ERR,CAL_NOT_IDLE")
            self.cal_zero_mv = [int(round(v)) for v in self.hw_zero_mv]
            self.calibrated = True
            return wrap_frame(
                f"OK,CAL_DONE,{self.cal_zero_mv[0]},{self.cal_zero_mv[1]},"
                f"{self.cal_zero_mv[2]},{self.cal_zero_mv[3]}"
            )

        if cmd == "STREAM" and len(tok) == 2:
            period = int(tok[1])
            if period != 0 and not (20 <= period <= 1000):
                return wrap_frame("ERR,STREAM_RANGE")
            self.stream_ms = period
            return wrap_frame("OK,STREAM")

        if cmd == "SL_START" and len(tok) == 3:
            duty, direction = int(tok[1]), int(tok[2])
            if self.mode == ESC_MODE_FAULT or direction not in (0, 1):
                return wrap_frame("ERR,SL_START_REJECT")
            if duty == 0:
                self._clear_outputs()
                self.mode = ESC_MODE_IDLE
                return wrap_frame("OK,SL_START")
            if duty < 80 or duty > self.max_duty_pm or self._check_faults(check_uvp=True) != ESC_FAULT_NONE:
                return wrap_frame("ERR,SL_START_REJECT")
            if self.mode == ESC_MODE_SENSORLESS and self.sl_state != SL_STATE_IDLE:
                if direction != self.sl_dir:
                    return wrap_frame("ERR,SL_START_REJECT")
                self.sl_pi_mode = False
                self.sl_target_duty_pm = duty
                self.sl_target_rpm = 0
            else:
                self._clear_outputs()
                self.mode = ESC_MODE_SENSORLESS
                self.sl_state = SL_STATE_ALIGN
                self.sl_dir = direction
                self.sl_pi_mode = False
                self.sl_target_duty_pm = duty
                self.sl_active_duty_pm = float(self.sl_par["align_duty_pm"])
                self.sl_elapsed_ms = 0
                self.sl_t_step_us = int(self.sl_par["ramp_start_us"])
            self.last_hb_ms = self.t_ms
            self.hb_seen = True
            return wrap_frame("OK,SL_START")

        if cmd == "SL_RPM" and len(tok) == 3:
            rpm, direction = int(tok[1]), int(tok[2])
            if self.mode == ESC_MODE_FAULT or direction not in (0, 1):
                return wrap_frame("ERR,SL_RPM_REJECT")
            if rpm == 0:
                self._clear_outputs()
                self.mode = ESC_MODE_IDLE
                return wrap_frame("OK,SL_RPM")
            if not (500 <= rpm <= 15000) or self._check_faults(check_uvp=True) != ESC_FAULT_NONE:
                return wrap_frame("ERR,SL_RPM_REJECT")
            if self.mode == ESC_MODE_SENSORLESS and self.sl_state != SL_STATE_IDLE:
                if direction != self.sl_dir:
                    return wrap_frame("ERR,SL_RPM_REJECT")
                if not self.sl_pi_mode:
                    self.sl_pi_int = self.sl_active_duty_pm
                self.sl_pi_mode = True
                self.sl_target_rpm = rpm
            else:
                self._clear_outputs()
                self.mode = ESC_MODE_SENSORLESS
                self.sl_state = SL_STATE_ALIGN
                self.sl_dir = direction
                self.sl_pi_mode = True
                self.sl_target_rpm = rpm
                self.sl_target_duty_pm = int(self.sl_par["ramp_duty_pm"])
                self.sl_active_duty_pm = float(self.sl_par["align_duty_pm"])
                self.sl_elapsed_ms = 0
                self.sl_t_step_us = int(self.sl_par["ramp_start_us"])
            self.last_hb_ms = self.t_ms
            self.hb_seen = True
            return wrap_frame("OK,SL_RPM")

        if cmd == "SL_CFG" and len(tok) == 10:
            vals = [int(x) for x in tok[1:]]
            pp, ad, ams, rd, rs, re, blk, flt, adv = vals
            if not (
                1 <= pp <= 24
                and 30 <= ad <= 350
                and 50 <= ams <= 2000
                and 50 <= rd <= 400
                and 2000 <= rs <= 50000
                and 400 <= re < rs
                and 5 <= blk <= 40
                and 1 <= flt <= 8
                and 0 <= adv <= 15
            ):
                return wrap_frame("ERR,SL_CFG_RANGE")
            self.sl_par.update(
                {
                    "pole_pairs": pp,
                    "align_duty_pm": ad,
                    "align_ms": ams,
                    "ramp_duty_pm": rd,
                    "ramp_start_us": rs,
                    "ramp_end_us": re,
                    "blanking_pct": blk,
                    "zcd_filter": flt,
                    "advance_deg": adv,
                }
            )
            return wrap_frame("OK,SL_CFG")

        if cmd == "SL_PI" and len(tok) == 3:
            kp, ki = int(tok[1]), int(tok[2])
            if not (0 <= kp <= 5000 and 0 <= ki <= 20000):
                return wrap_frame("ERR,SL_PI_RANGE")
            self.sl_par["kp_milli"] = kp
            self.sl_par["ki_milli"] = ki
            return wrap_frame("OK,SL_PI")

        if cmd == "FOC_OPEN" and len(tok) == 4:
            vq_mv, erpm, direction = int(tok[1]), int(tok[2]), int(tok[3])
            if self.mode == ESC_MODE_FAULT or direction not in (0, 1):
                return wrap_frame("ERR,FOC_OPEN_REJECT")
            if vq_mv == 0:
                self._clear_outputs()
                self.mode = ESC_MODE_IDLE
                return wrap_frame("OK,FOC_OPEN")
            if vq_mv > 4000 or not (60 <= erpm <= 30000) or self._check_faults(check_uvp=True) != ESC_FAULT_NONE:
                return wrap_frame("ERR,FOC_OPEN_REJECT")
            if self.mode == ESC_MODE_FOC and self.foc_state != FOC_STATE_IDLE:
                if self.foc_state != FOC_STATE_OPEN_VQ or direction != self.foc_dir:
                    return wrap_frame("ERR,FOC_OPEN_REJECT")
            else:
                self._clear_outputs()
            self.mode = ESC_MODE_FOC
            self.foc_state = FOC_STATE_OPEN_VQ
            self.foc_sensor = FOC_SENSOR_OPEN_LOOP
            self.foc_open_vq_v = vq_mv * 0.001
            self.foc_open_erpm = float(erpm)
            self.foc_dir = direction
            self.last_hb_ms = self.t_ms
            self.hb_seen = True
            return wrap_frame("OK,FOC_OPEN")

        if cmd == "FOC_IQ" and len(tok) == 3:
            iq_ma, sensor = int(tok[1]), int(tok[2])
            if self.mode == ESC_MODE_FAULT or sensor not in (
                FOC_SENSOR_OBSERVER,
                FOC_SENSOR_MT6701,
                FOC_SENSOR_SMO,
                FOC_SENSOR_HYBRID,
            ):
                return wrap_frame("ERR,FOC_IQ_REJECT")
            if abs(iq_ma) < 10:
                self._clear_outputs()
                self.mode = ESC_MODE_IDLE
                return wrap_frame("OK,FOC_IQ")
            if abs(iq_ma) > self.foc_par["iq_max_ma"] or self._check_faults(check_uvp=True) != ESC_FAULT_NONE:
                return wrap_frame("ERR,FOC_IQ_REJECT")
            iq_a = iq_ma * 0.001
            new_dir = 1 if iq_a < 0 else 0
            is_sl = sensor in (FOC_SENSOR_OBSERVER, FOC_SENSOR_SMO, FOC_SENSOR_HYBRID)
            if self.mode != ESC_MODE_FOC or self.foc_state == FOC_STATE_IDLE:
                self._clear_outputs()
                self.mode = ESC_MODE_FOC
                self.foc_sensor = sensor
                self.foc_dir = new_dir
                self.foc_iq_ref_a = iq_a
                self.foc_target_mode = FOC_STATE_CLOSED_IQ
                if sensor == FOC_SENSOR_MT6701:
                    self.foc_state = FOC_STATE_CLOSED_IQ
                else:
                    self.foc_state = FOC_STATE_FLYING_START if self.foc_par["fly_en"] else FOC_STATE_ALIGN
            else:
                if (
                    self.foc_state in (FOC_STATE_OPEN_VQ, FOC_STATE_IDENT_RS, FOC_STATE_IDENT_FLUX, FOC_STATE_ALIGN_ENC)
                    or self.foc_sensor != sensor
                    or (is_sl and new_dir != self.foc_dir)
                ):
                    return wrap_frame("ERR,FOC_IQ_REJECT")
                self.foc_iq_ref_a = iq_a
                self.foc_target_mode = FOC_STATE_CLOSED_IQ
                if self.foc_state in (FOC_STATE_CLOSED_RPM, FOC_STATE_CLOSED_POS):
                    self.foc_state = FOC_STATE_CLOSED_IQ
            self.last_hb_ms = self.t_ms
            self.hb_seen = True
            return wrap_frame("OK,FOC_IQ")

        if cmd == "FOC_RPM" and len(tok) == 4:
            rpm, direction, sensor = int(tok[1]), int(tok[2]), int(tok[3])
            if (
                self.mode == ESC_MODE_FAULT
                or direction not in (0, 1)
                or sensor not in (FOC_SENSOR_OBSERVER, FOC_SENSOR_MT6701, FOC_SENSOR_SMO, FOC_SENSOR_HYBRID)
            ):
                return wrap_frame("ERR,FOC_RPM_REJECT")
            if rpm == 0:
                self._clear_outputs()
                self.mode = ESC_MODE_IDLE
                return wrap_frame("OK,FOC_RPM")
            min_rpm = 1 if sensor == FOC_SENSOR_MT6701 else 300
            if not (min_rpm <= rpm <= 14000) or self._check_faults(check_uvp=True) != ESC_FAULT_NONE:
                return wrap_frame("ERR,FOC_RPM_REJECT")
            is_sl = sensor in (FOC_SENSOR_OBSERVER, FOC_SENSOR_SMO, FOC_SENSOR_HYBRID)
            if self.mode != ESC_MODE_FOC or self.foc_state == FOC_STATE_IDLE:
                self._clear_outputs()
                self.mode = ESC_MODE_FOC
                self.foc_dir = direction
                self.foc_sensor = sensor
                self.foc_target_rpm = float(rpm)
                self.foc_target_mode = FOC_STATE_CLOSED_RPM
                if sensor == FOC_SENSOR_MT6701:
                    self.foc_state = FOC_STATE_CLOSED_RPM
                else:
                    self.foc_state = FOC_STATE_FLYING_START if self.foc_par["fly_en"] else FOC_STATE_ALIGN
            else:
                if (
                    self.foc_state in (FOC_STATE_OPEN_VQ, FOC_STATE_IDENT_RS, FOC_STATE_IDENT_FLUX, FOC_STATE_ALIGN_ENC)
                    or self.foc_sensor != sensor
                    or (is_sl and direction != self.foc_dir)
                ):
                    return wrap_frame("ERR,FOC_RPM_REJECT")
                self.foc_dir = direction
                self.foc_target_rpm = float(rpm)
                self.foc_target_mode = FOC_STATE_CLOSED_RPM
                if self.foc_state in (FOC_STATE_CLOSED_IQ, FOC_STATE_CLOSED_POS):
                    self.foc_state = FOC_STATE_CLOSED_RPM
            self.last_hb_ms = self.t_ms
            self.hb_seen = True
            return wrap_frame("OK,FOC_RPM")

        if cmd == "FOC_POS" and len(tok) == 2:
            target_mdeg = int(tok[1])
            if (
                self.mode == ESC_MODE_FAULT
                or not self.foc_enc_present
                or not self.foc_enc_cal
                or not (-360_000_000 <= target_mdeg <= 360_000_000)
                or self._check_faults(check_uvp=True) != ESC_FAULT_NONE
            ):
                return wrap_frame("ERR,FOC_POS_REJECT")
            target_rad = target_mdeg * (math.pi / 180000.0)
            if self.mode != ESC_MODE_FOC or self.foc_state == FOC_STATE_IDLE:
                self._clear_outputs()
                self.mode = ESC_MODE_FOC
                self.foc_sensor = FOC_SENSOR_MT6701
                self.foc_dir = 0
                self.foc_pos_target_rad = target_rad
                self.foc_target_mode = FOC_STATE_CLOSED_POS
                self.foc_state = FOC_STATE_CLOSED_POS
            else:
                if (
                    self.foc_sensor != FOC_SENSOR_MT6701
                    or self.foc_state not in (FOC_STATE_CLOSED_POS, FOC_STATE_CLOSED_RPM, FOC_STATE_CLOSED_IQ)
                ):
                    return wrap_frame("ERR,FOC_POS_REJECT")
                self.foc_pos_target_rad = target_rad
                self.foc_target_mode = FOC_STATE_CLOSED_POS
                self.foc_state = FOC_STATE_CLOSED_POS
            self.last_hb_ms = self.t_ms
            self.hb_seen = True
            return wrap_frame("OK,FOC_POS")

        if cmd == "FOC_POS_ZERO":
            if self.mode == ESC_MODE_FAULT:
                return wrap_frame("ERR,FOC_POS_ZERO_REJECT")
            self.foc_pos_mech_rad = 0.0
            if self.foc_state == FOC_STATE_CLOSED_POS:
                self.foc_pos_target_rad = 0.0
                self.foc_pos_hold_a = 0.0
            self.last_hb_ms = self.t_ms
            self.hb_seen = True
            return wrap_frame("OK,FOC_POS_ZERO")

        if cmd == "FOC_POS_CFG" and len(tok) == 5:
            kp_m, ki_m, kd_m, max_rpm = [int(x) for x in tok[1:]]
            if not (0 <= kp_m <= 50000 and 0 <= ki_m <= 50000 and 0 <= kd_m <= 1000 and 100 <= max_rpm <= 6000):
                return wrap_frame("ERR,FOC_POS_CFG_RANGE")
            self.foc_par.update({
                "pos_kp_mrpm": kp_m,
                "pos_ki_mrpm": ki_m,
                "pos_kd_milli": kd_m,
                "pos_max_rpm": max_rpm,
            })
            return wrap_frame("OK,FOC_POS_CFG")

        if cmd == "FOC_POS_INFO":
            pos_mdeg = int(round(self.foc_pos_mech_rad * (180000.0 / math.pi)))
            tgt_mdeg = int(round(self.foc_pos_target_rad * (180000.0 / math.pi)))
            err_mdeg = tgt_mdeg - pos_mdeg
            return wrap_frame(
                f"OK,POS_INFO,{pos_mdeg},{tgt_mdeg},{err_mdeg},"
                f"{self.foc_par['pos_kp_mrpm']},{self.foc_par['pos_ki_mrpm']},"
                f"{self.foc_par['pos_kd_milli']},{self.foc_par['pos_max_rpm']}"
            )

        if cmd == "FOC_CFG" and len(tok) == 8:
            if self.foc_state != FOC_STATE_IDLE:
                return wrap_frame("ERR,FOC_CFG_BUSY")
            pp, rs_m, ls_u, fl_u, bw, iq_m, obw = [int(x) for x in tok[1:]]
            if not (
                1 <= pp <= 24
                and 10 <= rs_m <= 20000
                and 3 <= ls_u <= 50000
                and 50 <= fl_u <= 200000
                and 50 <= bw <= 2000
                and 500 <= iq_m <= 15000
                and 100 <= obw <= 10000
            ):
                return wrap_frame("ERR,FOC_CFG_RANGE")
            self.foc_par.update(
                {
                    "pole_pairs": pp,
                    "rs_mohm": rs_m,
                    "ls_uh": ls_u,
                    "flux_uwb": fl_u,
                    "curr_bw_hz": bw,
                    "iq_max_ma": iq_m,
                    "obs_bw_rads": obw,
                }
            )
            return wrap_frame("OK,FOC_CFG")

        if cmd == "FOC_PI" and len(tok) == 3:
            kp_ua, ki_ua = int(tok[1]), int(tok[2])
            if not (0 <= kp_ua <= 100000 and 0 <= ki_ua <= 1000000):
                return wrap_frame("ERR,FOC_PI_RANGE")
            self.foc_par["spd_kp_ua"] = kp_ua
            self.foc_par["spd_ki_ua"] = ki_ua
            return wrap_frame("OK,FOC_PI")

        if cmd == "FOC_IDENT":
            if (
                self.mode == ESC_MODE_FAULT
                or (self.mode == ESC_MODE_FOC and self.foc_state != FOC_STATE_IDLE)
                or self._check_faults(check_uvp=True) != ESC_FAULT_NONE
            ):
                return wrap_frame("ERR,FOC_IDENT_REJECT")
            self._clear_outputs()
            self.mode = ESC_MODE_FOC
            self.foc_state = FOC_STATE_IDENT_RS
            self.last_hb_ms = self.t_ms
            self.hb_seen = True
            return wrap_frame("OK,FOC_IDENT")

        if cmd == "FOC_IDENT_FLUX":
            if (
                self.mode == ESC_MODE_FAULT
                or (self.mode == ESC_MODE_FOC and self.foc_state != FOC_STATE_IDLE)
                or self._check_faults(check_uvp=True) != ESC_FAULT_NONE
            ):
                return wrap_frame("ERR,FOC_IDENT_FLUX_REJECT")
            self._clear_outputs()
            self.mode = ESC_MODE_FOC
            self.foc_state = FOC_STATE_IDENT_FLUX
            self.last_hb_ms = self.t_ms
            self.hb_seen = True
            return wrap_frame("OK,FOC_IDENT_FLUX")

        if cmd == "FOC_ADV" and len(tok) == 6:
            slew, fw_ma, r_start, r_max, fly_en = [int(x) for x in tok[1:]]
            if not (
                0 <= slew <= 50000
                and 0 <= fw_ma <= 6000
                and fw_ma <= int(0.85 * self.foc_par["iq_max_ma"])
                and 10000 <= r_start
                and r_max >= r_start + 100
                and r_max <= 18000
                and fly_en in (0, 1)
            ):
                return wrap_frame("ERR,FOC_ADV_RANGE")
            self.foc_par.update(
                {
                    "slew_rpm_s": slew,
                    "fw_max_ma": fw_ma,
                    "regen_start_mv": r_start,
                    "regen_max_mv": r_max,
                    "fly_en": fly_en,
                }
            )
            return wrap_frame("OK,FOC_ADV")

        if cmd == "FOC_GET_ID":
            flags = (
                (1 if self.foc_ident_done else 0)
                | (2 if self.foc_ident_ls_done else 0)
                | (4 if self.foc_ident_flux_done else 0)
            )
            return wrap_frame(
                f"OK,FOC_ID,{self.foc_par['rs_mohm']},{self.foc_par['ls_uh']},"
                f"{self.foc_par['flux_uwb']},{self.foc_par['obs_dt_pm']},{flags:02X}"
            )

        if cmd == "FOC_V4" and len(tok) == 4:
            dob_hz, j_tenth, mod_pm = int(tok[1]), int(tok[2]), int(tok[3])
            if not (0 <= dob_hz <= 100 and 1 <= j_tenth <= 500000 and 700 <= mod_pm <= 1050):
                return wrap_frame("ERR,FOC_V4_RANGE")
            self.foc_par["dob_bw_hz"] = dob_hz
            self.foc_par["j_0p1_ukgm2"] = j_tenth
            self.foc_par["mod_max_pm"] = mod_pm
            return wrap_frame("OK,FOC_V4")

        if cmd == "FOC_V5" and len(tok) == 4:
            dt_pm, kr_m, dc_en = int(tok[1]), int(tok[2]), int(tok[3])
            if not (0 <= dt_pm <= 40 and 0 <= kr_m <= 2000 and dc_en in (0, 1)):
                return wrap_frame("ERR,FOC_V5_RANGE")
            self.foc_par["deadtime_pm"] = dt_pm
            self.foc_par["h6_kr_mohm"] = kr_m
            self.foc_par["delay_comp_en"] = dc_en
            return wrap_frame("OK,FOC_V5")

        if cmd == "FOC_PERF" and len(tok) in (1, 2):
            if len(tok) == 2:
                arg = int(tok[1])
                if arg not in (0, 1):
                    return wrap_frame("ERR,FOC_PERF_PARAM")
                if arg == 0:
                    self.isr_max_0p1us = self.isr_last_0p1us
                    self.isr_overruns = 0
            return wrap_frame(
                f"OK,FOC_PERF,{self.isr_last_0p1us},{self.isr_max_0p1us},{self.isr_overruns},{self.isr_count}"
            )

        if cmd == "FOC_CAP" and len(tok) in (3, 4):
            decim, trig = int(tok[1]), int(tok[2])
            avg = int(tok[3]) if len(tok) == 4 else 1
            if not (1 <= decim <= 16 and 0 <= trig <= 2 and avg in (1, 2, 4, 8)):
                return wrap_frame("ERR,FOC_CAP_PARAM")
            if avg > 1 and trig != 1:
                return wrap_frame("ERR,FOC_CAP_PARAM")
            self._populate_scope_capture(decim, trig, avg)
            return wrap_frame("OK,FOC_CAP")

        if cmd == "FOC_CAP_STAT":
            fs_hz = 16000 // max(1, self.scope_decim)
            return wrap_frame(
                f"OK,CAP_STAT,{self.scope_state},{len(self.scope_samples)},{self.scope_decim},{fs_hz},{self.scope_avg}"
            )

        if cmd == "FOC_CAP_GET" and len(tok) == 2:
            idx = int(tok[1])
            if not (0 <= idx < SCOPE_LEN):
                return wrap_frame("ERR,CAP_GET_IDX")
            if self.scope_state != 3 or idx >= len(self.scope_samples):
                return wrap_frame("ERR,CAP_NOT_READY")
            s = self.scope_samples[idx]
            return wrap_frame(
                f"OK,CAP,{idx},{s[0]},{s[1]},{s[2]},{s[3]},{s[4]},{s[5]},{s[6]},{s[7]},{s[8]},{s[9]}"
            )

        if cmd == "FOC_CAP_DUMP":
            if self.scope_state != 3 or not self.scope_samples:
                return wrap_frame("ERR,CAP_NOT_READY")
            self._pending_lines = [
                wrap_frame(
                    f"CAP,{i},{s[0]},{s[1]},{s[2]},{s[3]},{s[4]},{s[5]},{s[6]},{s[7]},{s[8]},{s[9]}"
                )
                for i, s in enumerate(self.scope_samples)
            ]
            self._pending_lines.append(wrap_frame(f"OK,CAP_DONE,{len(self.scope_samples)}"))
            return wrap_frame(f"OK,CAP_DUMP,{len(self.scope_samples)}")

        if cmd == "FOC_SAVE":
            if self.mode != ESC_MODE_IDLE or self.foc_state != FOC_STATE_IDLE:
                return wrap_frame("ERR,NVM_BUSY")
            self.nvm_seq += 1
            self.nvm_slot = (self.nvm_seq - 1) % 1024
            self.nvm_saved = {
                "foc_par": dict(self.foc_par),
                "cal_zero_mv": list(self.cal_zero_mv),
                "calibrated": self.calibrated,
                "ident_done": self.foc_ident_done,
                "ident_ls_done": self.foc_ident_ls_done,
                "ident_flux_done": self.foc_ident_flux_done,
                "enc_cal": self.foc_enc_cal,
                "enc_zero_mdeg": self.foc_enc_zero_mdeg,
                "enc_dir": self.foc_enc_dir,
            }
            return wrap_frame(f"OK,FOC_SAVE,{self.nvm_seq},{self.nvm_slot}")

        if cmd == "FOC_LOAD":
            if self.mode != ESC_MODE_IDLE or self.foc_state != FOC_STATE_IDLE:
                return wrap_frame("ERR,NVM_BUSY")
            if self.nvm_saved is None:
                return wrap_frame("ERR,NVM_EMPTY")
            self.foc_par.update(self.nvm_saved["foc_par"])  # type: ignore[arg-type]
            self.cal_zero_mv = list(self.nvm_saved["cal_zero_mv"])  # type: ignore[arg-type]
            self.calibrated = bool(self.nvm_saved["calibrated"])
            self.foc_ident_done = bool(self.nvm_saved["ident_done"])
            self.foc_ident_ls_done = bool(self.nvm_saved["ident_ls_done"])
            self.foc_ident_flux_done = bool(self.nvm_saved["ident_flux_done"])
            self.foc_enc_cal = bool(self.nvm_saved["enc_cal"])
            self.foc_enc_zero_mdeg = int(self.nvm_saved["enc_zero_mdeg"])  # type: ignore[arg-type]
            self.foc_enc_dir = int(self.nvm_saved["enc_dir"])  # type: ignore[arg-type]
            return wrap_frame(f"OK,FOC_LOAD,{self.nvm_seq},{self.nvm_slot}")

        if cmd == "FOC_NVM_RESET":
            if self.mode != ESC_MODE_IDLE or self.foc_state != FOC_STATE_IDLE:
                return wrap_frame("ERR,NVM_BUSY")
            self.nvm_saved = None
            self.nvm_seq = 0
            self.nvm_slot = 0
            self.foc_ident_done = False
            self.foc_ident_ls_done = False
            self.foc_ident_flux_done = False
            self.foc_enc_cal = False
            self.foc_enc_zero_mdeg = 0
            self.foc_enc_dir = 1
            self.calibrated = False
            self.cal_zero_mv = [self.vdda_mv // 2] * 4
            self.foc_par.update({
                "pole_pairs": 7, "rs_mohm": 105, "ls_uh": 25, "flux_uwb": 895,
                "obs_dt_pm": 21, "curr_bw_hz": 350, "iq_max_ma": 6000, "obs_bw_rads": 2000,
                "spd_kp_ua": 2000, "spd_ki_ua": 12000, "slew_rpm_s": 6000, "fw_max_ma": 0,
                "regen_start_mv": 12800, "regen_max_mv": 13600, "fly_en": 1,
                "dob_bw_hz": 15, "j_0p1_ukgm2": 45, "mod_max_pm": 900,
                "deadtime_pm": 12, "h6_kr_mohm": 700, "delay_comp_en": 1,
                "pos_kp_mrpm": 6000, "pos_ki_mrpm": 45000, "pos_kd_milli": 150, "pos_max_rpm": 1500,
            })
            return wrap_frame("OK,FOC_NVM_RESET")

        if cmd == "FOC_ALIGN":
            if (
                self.mode == ESC_MODE_FAULT
                or (self.mode == ESC_MODE_FOC and self.foc_state != FOC_STATE_IDLE)
                or self._check_faults(check_uvp=True) != ESC_FAULT_NONE
            ):
                return wrap_frame("ERR,FOC_ALIGN_REJECT")
            self._clear_outputs()
            self.mode = ESC_MODE_FOC
            self.foc_state = FOC_STATE_ALIGN_ENC
            self.last_hb_ms = self.t_ms
            self.hb_seen = True
            return wrap_frame("OK,FOC_ALIGN")

        if cmd == "ENC_INFO":
            pp = max(1, int(self.foc_par["pole_pairs"]))
            mech_rad = (self.foc_theta_rad / pp) % (2.0 * math.pi)
            raw_14b = int(round(mech_rad * 16384.0 / (2.0 * math.pi))) & 0x3FFF
            mdeg = int(round(mech_rad * (180000.0 / math.pi)))
            return wrap_frame(
                f"OK,ENC_INFO,{int(self.foc_enc_present)},{raw_14b},{mdeg},"
                f"{int(self.foc_enc_cal)},{self.foc_enc_zero_mdeg},{self.foc_enc_dir}"
            )

        return wrap_frame("ERR,UNKNOWN")

    def format_foc(self) -> str:
        theta_mdeg = int(round((self.foc_theta_rad % (2.0 * math.pi)) * (180000.0 / math.pi)))
        payload = (
            f"FOC,{self.t_ms},{self.foc_state},{self.foc_sensor},{theta_mdeg},"
            f"{int(round(self.foc_rpm_f))},{int(round(self.foc_id_a * 1000.0))},"
            f"{int(round(self.foc_iq_a * 1000.0))},{int(round(self.foc_iq_ref_a * 1000.0))},"
            f"{int(round(self.foc_vd_v * 1000.0))},{int(round(self.foc_vq_v * 1000.0))},"
            f"{int(self.foc_obs_locked)}"
        )
        return wrap_frame(payload)

    def format_sensorless(self) -> str:
        pp = max(1, int(self.sl_par["pole_pairs"]))
        rpm = int(round(self.sl_rpm_f)) if self.sl_state in (SL_STATE_RAMP, SL_STATE_CLOSED) else 0
        erpm = rpm * pp
        payload = (
            f"SL,{self.t_ms},{self.sl_state},{self.sl_step_idx % 6},{self.sl_dir},"
            f"{int(round(self.sl_active_duty_pm))},{self.sl_t_step_us},{erpm},{rpm},"
            f"{self.sl_target_rpm},{self.sl_zcd_locks},{self.sl_zcd_misses},{int(self.sl_pi_mode)}"
        )
        return wrap_frame(payload)

    def format_telemetry(self) -> str:
        raw, zcd_mask, i_ph_ma, i_tot_ma, v_bus_mv, v_ph_mv = self._solve_physics()
        fet_mask = self._fet_mask()
        payload = (
            f"TEL,{self.t_ms},{self.mode},{self.fault_mask:02X},{fet_mask:02X},{zcd_mask:02X},"
            f"{raw[0]},{raw[1]},{raw[2]},{raw[3]},{raw[4]},{raw[5]},{raw[6]},{raw[7]},{self.vdda_mv},"
            f"{i_ph_ma[0]},{i_ph_ma[1]},{i_ph_ma[2]},{i_tot_ma},"
            f"{v_bus_mv},{v_ph_mv[0]},{v_ph_mv[1]},{v_ph_mv[2]}"
        )
        return wrap_frame(payload)
