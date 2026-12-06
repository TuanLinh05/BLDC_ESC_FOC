"""ESC_BTL_01122026 ASCII+CRC8 protocol codec, constants, and Bring-Up evaluators."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

# Hardware constants verified from ESC_BTL_01122026.SchDoc / .NET
ADC_MAX_RAW = 4095
DEFAULT_VDDA_MV = 3300
SHUNT_OHM = 0.002
INA240_GAIN = 20.0
CURR_SENS_MV_PER_A = 40.0  # 2 mOhm * 20 V/V
VDIV_R_TOP = 10_000.0
VDIV_R_BOT = 2_400.0
VDIV_RATIO = VDIV_R_BOT / (VDIV_R_TOP + VDIV_R_BOT)  # 0.193548...
VDIV_INV_RATIO = (VDIV_R_TOP + VDIV_R_BOT) / VDIV_R_BOT  # 5.16667

ESC_MODE_IDLE = 0
ESC_MODE_STATIC = 1
ESC_MODE_PWM = 2
ESC_MODE_STEP6 = 3
ESC_MODE_FAULT = 4
ESC_MODE_SENSORLESS = 5
ESC_MODE_FOC = 6

MODE_NAMES = {
    ESC_MODE_IDLE: "IDLE (ALL OFF)",
    ESC_MODE_STATIC: "STATIC FET",
    ESC_MODE_PWM: "TIM1 PWM",
    ESC_MODE_STEP6: "6-STEP OPEN",
    ESC_MODE_FAULT: "FAULT LATCHED",
    ESC_MODE_SENSORLESS: "SENSORLESS 6-STEP",
    ESC_MODE_FOC: "FOC (16 kHz SVPWM)",
}

FOC_STATE_IDLE = 0
FOC_STATE_OPEN_VQ = 1
FOC_STATE_ALIGN = 2
FOC_STATE_IF_RAMP = 3
FOC_STATE_CLOSED_IQ = 4
FOC_STATE_CLOSED_RPM = 5
FOC_STATE_IDENT_RS = 6
FOC_STATE_ALIGN_ENC = 7
FOC_STATE_FLYING_START = 8
FOC_STATE_IDENT_FLUX = 9

FOC_STATE_NAMES = {
    FOC_STATE_IDLE: "IDLE",
    FOC_STATE_OPEN_VQ: "OPEN_VQ (Quay hở SVPWM)",
    FOC_STATE_ALIGN: "ALIGN (Định vị trục d)",
    FOC_STATE_IF_RAMP: "IF_RAMP (Tăng tốc I-F)",
    FOC_STATE_CLOSED_IQ: "CLOSED_IQ (Vòng kín Mô-men)",
    FOC_STATE_CLOSED_RPM: "CLOSED_RPM (Vòng kín Tốc độ)",
    FOC_STATE_IDENT_RS: "IDENT_RS (Đo Rs / DT / Ls)",
    FOC_STATE_ALIGN_ENC: "ALIGN_ENC (Hiệu chuẩn MT6701)",
    FOC_STATE_FLYING_START: "FLYING_START (Bắt trớn BEMF)",
    FOC_STATE_IDENT_FLUX: "IDENT_FLUX (Nhận dạng ψf)",
}

FOC_SENSOR_OPEN_LOOP = 0
FOC_SENSOR_OBSERVER = 1
FOC_SENSOR_MT6701 = 2
FOC_SENSOR_SMO = 3

FOC_SENSOR_NAMES = {
    FOC_SENSOR_OPEN_LOOP: "Open-Loop",
    FOC_SENSOR_OBSERVER: "Ortega Observer",
    FOC_SENSOR_MT6701: "MT6701 (I2C1)",
    FOC_SENSOR_SMO: "SMO Observer",
}

SL_STATE_IDLE = 0
SL_STATE_ALIGN = 1
SL_STATE_RAMP = 2
SL_STATE_CLOSED = 3

SL_STATE_NAMES = {
    SL_STATE_IDLE: "IDLE",
    SL_STATE_ALIGN: "ALIGN (Định vị rotor)",
    SL_STATE_RAMP: "RAMP (Tăng tốc mở vòng)",
    SL_STATE_CLOSED: "CLOSED_LOOP (Khóa BEMF)",
}

ESC_FAULT_NONE = 0x00
ESC_FAULT_OCP_TOTAL = 1 << 0
ESC_FAULT_OCP_PHASE = 1 << 1
ESC_FAULT_UVP = 1 << 2
ESC_FAULT_OVP = 1 << 3
ESC_FAULT_WATCHDOG = 1 << 4
ESC_FAULT_SHOOT_THROUGH_REQ = 1 << 5
ESC_FAULT_SENSOR = 1 << 6
ESC_FAULT_STALL = 1 << 7

FAULT_NAMES = (
    (ESC_FAULT_OCP_TOTAL, "OCP_TOTAL"),
    (ESC_FAULT_OCP_PHASE, "OCP_PHASE"),
    (ESC_FAULT_UVP, "UVP"),
    (ESC_FAULT_OVP, "OVP"),
    (ESC_FAULT_WATCHDOG, "WATCHDOG"),
    (ESC_FAULT_SHOOT_THROUGH_REQ, "SHOOT_THROUGH_REQ"),
    (ESC_FAULT_SENSOR, "SENSOR_ERR"),
    (ESC_FAULT_STALL, "STALL"),
)

VALID_PHASES = ("U", "V", "W")
VALID_DRIVES = ("OFF", "HI", "LO")
STEP6_PAIRS = (("U", "V"), ("U", "W"), ("V", "W"), ("V", "U"), ("W", "U"), ("W", "V"))

ADC_CHANNEL_META = (
    ("I_U", "PA0 (IN0)", "U1 INA240 (-40 mV/A, nút KEY!)"),
    ("I_V", "PA1 (IN1)", "U3 INA240 (-40 mV/A)"),
    ("I_W", "PA2 (IN2)", "U4 INA240 (-40 mV/A)"),
    ("I_Total", "PA3 (IN3)", "U6 INA240 (+40 mV/A)"),
    ("U_12V", "PA4 (IN4)", "12V_MBUS (10k / 2.4k)"),
    ("U_U", "PA5 (IN5)", "MOTOR_U (10k / 2.4k + R39)"),
    ("U_V", "PA6 (IN6)", "MOTOR_V (10k / 2.4k + R40)"),
    ("U_W", "PA7 (IN7)", "MOTOR_W (10k / 2.4k + R41)"),
)


@dataclass(frozen=True)
class TelemetryFrame:
    t_ms: int
    mode: int
    fault_mask: int
    fet_mask: int
    zcd_mask: int
    raw: tuple[int, ...]          # 8 channels (PA0..PA7)
    vdda_mv: int
    i_phase_ma: tuple[int, int, int]
    i_total_ma: int
    v_bus_mv: int
    v_phase_mv: tuple[int, int, int]

    @property
    def v_pin_mv(self) -> tuple[int, ...]:
        vdda = self.vdda_mv if 2500 <= self.vdda_mv <= 3800 else DEFAULT_VDDA_MV
        return tuple(int(round(min(max(r, 0), ADC_MAX_RAW) * vdda / ADC_MAX_RAW)) for r in self.raw)

    @property
    def kirchhoff_err_ma(self) -> int:
        return self.i_phase_ma[0] + self.i_phase_ma[1] + self.i_phase_ma[2]

    def zcd_bits(self) -> tuple[int, int, int]:
        return (
            (self.zcd_mask >> 0) & 1,
            (self.zcd_mask >> 1) & 1,
            (self.zcd_mask >> 2) & 1,
        )

    def fet_bit(self, phase_idx: int, high_side: bool) -> bool:
        bit = phase_idx * 2 + (0 if high_side else 1)
        return bool((self.fet_mask >> bit) & 1)


@dataclass(frozen=True)
class SensorlessFrame:
    t_ms: int
    state: int
    step_idx: int
    direction: int
    duty_pm: int
    t_step_us: int
    erpm: int
    rpm: int
    target_rpm: int
    zcd_locks: int
    zcd_misses: int
    pi_mode: bool


@dataclass(frozen=True)
class FocFrame:
    t_ms: int
    state: int
    sensor_mode: int
    theta_mdeg: int
    rpm: int
    id_ma: int
    iq_ma: int
    iq_ref_ma: int
    vd_mv: int
    vq_mv: int
    obs_locked: bool

    @property
    def theta_deg(self) -> float:
        return self.theta_mdeg / 1000.0


def crc8(data: bytes) -> int:
    """CRC-8/SMBUS (poly 0x07, init 0x00) matching core/esc_protocol.c."""
    crc = 0x00
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def wrap_frame(payload: str) -> str:
    c = crc8(payload.encode("ascii"))
    return f"{payload}*{c:02X}\n"


def verify_frame(line: str) -> Optional[str]:
    clean = line.strip()
    if len(clean) < 4 or clean[-3] != "*":
        return None
    payload = clean[:-3]
    try:
        expected = int(clean[-2:], 16)
    except ValueError:
        return None
    if crc8(payload.encode("ascii")) != expected:
        return None
    return payload


def decode_faults(fault_mask: int) -> list[str]:
    if fault_mask == 0:
        return ["NONE"]
    return [name for bit, name in FAULT_NAMES if fault_mask & bit] or [f"0x{fault_mask:02X}"]


def build_ping() -> str:
    return wrap_frame("PING")


def build_stop() -> str:
    return wrap_frame("STOP")


def build_clear() -> str:
    return wrap_frame("CLEAR")


def build_cal_zero() -> str:
    return wrap_frame("CAL_ZERO")


def build_info() -> str:
    return wrap_frame("INFO")


def build_stream(period_ms: int) -> str:
    if period_ms != 0 and not (20 <= period_ms <= 1000):
        raise ValueError("Stream period must be 0 or 20..1000 ms")
    return wrap_frame(f"STREAM,{int(period_ms)}")


def build_phase(phase: str, drive: str, pulse_ms: int) -> str:
    ph = phase.upper()
    dr = drive.upper()
    if ph not in VALID_PHASES:
        raise ValueError(f"Invalid phase: {phase}")
    if dr not in VALID_DRIVES:
        raise ValueError(f"Invalid drive state: {drive}")
    if pulse_ms < 0:
        raise ValueError("pulse_ms must be >= 0")
    return wrap_frame(f"PHASE,{ph},{dr},{int(pulse_ms)}")


def build_pair(hi_phase: str, lo_phase: str, pulse_ms: int) -> str:
    hi = hi_phase.upper()
    lo = lo_phase.upper()
    if hi not in VALID_PHASES or lo not in VALID_PHASES:
        raise ValueError("Invalid phase name")
    if hi == lo:
        raise ValueError(f"Shoot-through blocked: HI and LO cannot both be phase {hi}")
    if pulse_ms < 0:
        raise ValueError("pulse_ms must be >= 0")
    return wrap_frame(f"PAIR,{hi},{lo},{int(pulse_ms)}")


def build_pwm(target: str, duty_permille: int, freq_hz: int, dt_ns: int) -> str:
    tgt = target.upper()
    if tgt not in (*VALID_PHASES, "ALL", "OFF"):
        raise ValueError(f"Invalid PWM target: {target}")
    return wrap_frame(f"PWM,{tgt},{int(duty_permille)},{int(freq_hz)},{int(dt_ns)}")


def build_step6(duty_permille: int, step_ms: int, direction: int) -> str:
    return wrap_frame(f"STEP6,{int(duty_permille)},{int(step_ms)},{1 if direction else 0}")


def build_limit(imax_ma: int, vmin_mv: int, vmax_mv: int, max_duty_permille: int) -> str:
    return wrap_frame(f"LIMIT,{int(imax_ma)},{int(vmin_mv)},{int(vmax_mv)},{int(max_duty_permille)}")


def build_sl_start(duty_pm: int, direction: int) -> str:
    if duty_pm < 0 or duty_pm > 950:
        raise ValueError("duty_pm must be in 0..950")
    return wrap_frame(f"SL_START,{int(duty_pm)},{1 if direction else 0}")


def build_sl_rpm(target_rpm: int, direction: int) -> str:
    if target_rpm < 0 or target_rpm > 15000:
        raise ValueError("target_rpm must be in 0..15000")
    return wrap_frame(f"SL_RPM,{int(target_rpm)},{1 if direction else 0}")


def build_sl_cfg(
    pole_pairs: int,
    align_duty_pm: int,
    align_ms: int,
    ramp_duty_pm: int,
    ramp_start_us: int,
    ramp_end_us: int,
    blanking_pct: int,
    zcd_filter: int,
    advance_deg: int,
) -> str:
    return wrap_frame(
        f"SL_CFG,{int(pole_pairs)},{int(align_duty_pm)},{int(align_ms)},"
        f"{int(ramp_duty_pm)},{int(ramp_start_us)},{int(ramp_end_us)},"
        f"{int(blanking_pct)},{int(zcd_filter)},{int(advance_deg)}"
    )


def build_sl_pi(kp_milli: int, ki_milli: int) -> str:
    if kp_milli < 0 or ki_milli < 0:
        raise ValueError("PI gains must be >= 0")
    return wrap_frame(f"SL_PI,{int(kp_milli)},{int(ki_milli)}")


def build_foc_open(vq_mv: int, erpm: int, direction: int) -> str:
    if vq_mv < 0 or vq_mv > 4000:
        raise ValueError("vq_mv must be in 0..4000")
    if erpm < 0 or erpm > 30000:
        raise ValueError("erpm must be in 0..30000")
    return wrap_frame(f"FOC_OPEN,{int(vq_mv)},{int(erpm)},{1 if direction else 0}")


def build_foc_iq(iq_ma: int, sensor: int = FOC_SENSOR_OBSERVER) -> str:
    if iq_ma < -15000 or iq_ma > 15000:
        raise ValueError("iq_ma must be in -15000..15000")
    if sensor not in (FOC_SENSOR_OBSERVER, FOC_SENSOR_MT6701, FOC_SENSOR_SMO):
        raise ValueError("sensor must be OBSERVER (1), MT6701 (2), or SMO (3)")
    return wrap_frame(f"FOC_IQ,{int(iq_ma)},{int(sensor)}")


def build_foc_rpm(target_rpm: int, direction: int, sensor: int = FOC_SENSOR_OBSERVER) -> str:
    if target_rpm < 0 or target_rpm > 14000:
        raise ValueError("target_rpm must be in 0..14000")
    if sensor not in (FOC_SENSOR_OBSERVER, FOC_SENSOR_MT6701, FOC_SENSOR_SMO):
        raise ValueError("sensor must be OBSERVER (1), MT6701 (2), or SMO (3)")
    return wrap_frame(f"FOC_RPM,{int(target_rpm)},{1 if direction else 0},{int(sensor)}")


def build_foc_cfg(
    pole_pairs: int,
    rs_mohm: int,
    ls_uh: int,
    flux_uwb: int,
    curr_bw_hz: int,
    iq_max_ma: int,
    obs_bw_rads: int,
) -> str:
    if not (1 <= pole_pairs <= 24):
        raise ValueError("pole_pairs must be in 1..24")
    if not (10 <= rs_mohm <= 20000):
        raise ValueError("rs_mohm must be in 10..20000")
    if not (3 <= ls_uh <= 50000):
        raise ValueError("ls_uh must be in 3..50000")
    if not (50 <= flux_uwb <= 200000):
        raise ValueError("flux_uwb must be in 50..200000")
    if not (50 <= curr_bw_hz <= 2000):
        raise ValueError("curr_bw_hz must be in 50..2000")
    if not (500 <= iq_max_ma <= 15000):
        raise ValueError("iq_max_ma must be in 500..15000")
    if not (100 <= obs_bw_rads <= 10000):
        raise ValueError("obs_bw_rads must be in 100..10000")
    return wrap_frame(
        f"FOC_CFG,{int(pole_pairs)},{int(rs_mohm)},{int(ls_uh)},{int(flux_uwb)},"
        f"{int(curr_bw_hz)},{int(iq_max_ma)},{int(obs_bw_rads)}"
    )


def build_foc_pi(kp_ua_per_rpm: int, ki_ua_per_rpms: int) -> str:
    if kp_ua_per_rpm < 0 or ki_ua_per_rpms < 0:
        raise ValueError("FOC Speed PI gains must be >= 0")
    return wrap_frame(f"FOC_PI,{int(kp_ua_per_rpm)},{int(ki_ua_per_rpms)}")


def build_foc_ident() -> str:
    return wrap_frame("FOC_IDENT")


def build_foc_ident_flux() -> str:
    return wrap_frame("FOC_IDENT_FLUX")


def build_foc_adv(
    slew_rpm_s: int,
    fw_max_ma: int,
    regen_start_mv: int,
    regen_max_mv: int,
    fly_en: bool,
) -> str:
    if slew_rpm_s < 0 or slew_rpm_s > 50000:
        raise ValueError("slew_rpm_s must be in 0..50000")
    if fw_max_ma < 0 or fw_max_ma > 6000:
        raise ValueError("fw_max_ma must be in 0..6000")
    if not (10000 <= regen_start_mv and regen_max_mv > regen_start_mv + 100 and regen_max_mv <= 18000):
        raise ValueError("regen voltage band must satisfy 10000 <= start, max > start+100, max <= 18000 mV")
    return wrap_frame(
        f"FOC_ADV,{int(slew_rpm_s)},{int(fw_max_ma)},"
        f"{int(regen_start_mv)},{int(regen_max_mv)},{1 if fly_en else 0}"
    )


def build_foc_get_id() -> str:
    return wrap_frame("FOC_GET_ID")


def build_foc_align() -> str:
    return wrap_frame("FOC_ALIGN")


def build_enc_info() -> str:
    return wrap_frame("ENC_INFO")


def parse_telemetry(line: str) -> Optional[TelemetryFrame]:
    payload = verify_frame(line)
    if payload is None or not payload.startswith("TEL,"):
        return None
    parts = payload.split(",")
    if len(parts) != 23:
        return None
    try:
        t_ms = int(parts[1])
        mode = int(parts[2])
        fault_mask = int(parts[3], 16)
        fet_mask = int(parts[4], 16)
        zcd_mask = int(parts[5], 16)
        raw = tuple(int(x) for x in parts[6:14])
        vdda_mv = int(parts[14])
        i_phase_ma = (int(parts[15]), int(parts[16]), int(parts[17]))
        i_total_ma = int(parts[18])
        v_bus_mv = int(parts[19])
        v_phase_mv = (int(parts[20]), int(parts[21]), int(parts[22]))
    except ValueError:
        return None

    return TelemetryFrame(
        t_ms=t_ms,
        mode=mode,
        fault_mask=fault_mask,
        fet_mask=fet_mask,
        zcd_mask=zcd_mask,
        raw=raw,
        vdda_mv=vdda_mv,
        i_phase_ma=i_phase_ma,
        i_total_ma=i_total_ma,
        v_bus_mv=v_bus_mv,
        v_phase_mv=v_phase_mv,
    )


def parse_sensorless(line: str) -> Optional[SensorlessFrame]:
    payload = verify_frame(line)
    if payload is None or not payload.startswith("SL,"):
        return None
    parts = payload.split(",")
    if len(parts) != 13:
        return None
    try:
        return SensorlessFrame(
            t_ms=int(parts[1]),
            state=int(parts[2]),
            step_idx=int(parts[3]),
            direction=int(parts[4]),
            duty_pm=int(parts[5]),
            t_step_us=int(parts[6]),
            erpm=int(parts[7]),
            rpm=int(parts[8]),
            target_rpm=int(parts[9]),
            zcd_locks=int(parts[10]),
            zcd_misses=int(parts[11]),
            pi_mode=int(parts[12]) != 0,
        )
    except ValueError:
        return None


def parse_foc(line: str) -> Optional[FocFrame]:
    payload = verify_frame(line)
    if payload is None or not payload.startswith("FOC,"):
        return None
    parts = payload.split(",")
    if len(parts) != 12:
        return None
    try:
        return FocFrame(
            t_ms=int(parts[1]),
            state=int(parts[2]),
            sensor_mode=int(parts[3]),
            theta_mdeg=int(parts[4]),
            rpm=int(parts[5]),
            id_ma=int(parts[6]),
            iq_ma=int(parts[7]),
            iq_ref_ma=int(parts[8]),
            vd_mv=int(parts[9]),
            vq_mv=int(parts[10]),
            obs_locked=int(parts[11]) != 0,
        )
    except ValueError:
        return None


def parse_response(line: str) -> tuple[bool, str, list[str]]:
    payload = verify_frame(line)
    if payload is None:
        return False, "BAD_CRC", []
    parts = payload.split(",")
    if len(parts) < 2:
        return False, payload, []
    return parts[0] == "OK", parts[1], parts[2:]


def evaluate_idle_sensors(frame: TelemetryFrame) -> dict[str, bool]:
    """Evaluate Stage 1 (Read-Only) idle sensor health at 12V no-load."""
    pins = frame.v_pin_mv
    vdda = frame.vdda_mv if 2700 <= frame.vdda_mv <= 3600 else DEFAULT_VDDA_MV
    half_v = vdda / 2.0

    vbus_ok = 10500 <= frame.v_bus_mv <= 13500
    ina240_ok = all(abs(pins[i] - half_v) <= 120.0 for i in range(4))
    phases_zero_ok = all(pins[5 + i] <= 120 for i in range(3))
    no_fault = frame.fault_mask == 0

    return {
        "vbus_ok": vbus_ok,
        "ina240_ok": ina240_ok,
        "phases_zero_ok": phases_zero_ok,
        "no_fault": no_fault,
        "all_pass": vbus_ok and ina240_ok and phases_zero_ok and no_fault,
    }


def evaluate_hi_phase_check(frame: TelemetryFrame, phase: str) -> dict[str, object]:
    """Evaluate Stage 2A: single high-side P-FET ON (no motor).
    Accounts for R39/R40/R41 (10k) virtual-neutral star loading (~2.075V @ 12V bus)
    and verifies LM339 ZCD output pattern (1,0,0) / (0,1,0) / (0,0,1).
    """
    idx = VALID_PHASES.index(phase.upper())
    pins = frame.v_pin_mv
    expected_pin_mv = frame.v_bus_mv * (2075.0 / 12000.0)
    v_ok = abs(pins[5 + idx] - expected_pin_mv) <= 220.0
    expected_zcd = 1 << idx
    zcd_ok = (frame.zcd_mask & 0x07) == expected_zcd
    no_short = abs(frame.i_total_ma) < 300
    return {
        "phase": phase.upper(),
        "expected_pin_mv": int(round(expected_pin_mv)),
        "actual_pin_mv": pins[5 + idx],
        "v_ok": v_ok,
        "zcd_ok": zcd_ok,
        "no_short": no_short,
        "pass": v_ok and zcd_ok and no_short and frame.fault_mask == 0,
    }
