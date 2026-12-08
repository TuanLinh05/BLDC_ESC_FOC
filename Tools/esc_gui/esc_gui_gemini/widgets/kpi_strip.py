"""Open horizontal KPI strip separated by 1px hairlines (sentence-case, zero card cages)."""
from __future__ import annotations

from typing import Optional

from PyQt6.QtWidgets import QFrame, QHBoxLayout, QLabel, QVBoxLayout, QWidget

from esc_gui.protocol import (
    ESC_MODE_FAULT,
    ESC_MODE_IDLE,
    FOC_SENSOR_MT6701,
    FOC_SENSOR_NAMES,
    FOC_STATE_CLOSED_IQ,
    FOC_STATE_CLOSED_RPM,
    FOC_STATE_IDLE,
    FOC_STATE_NAMES,
    SL_STATE_CLOSED,
    SL_STATE_IDLE,
    SL_STATE_NAMES,
    FocFrame,
    SensorlessFrame,
    TelemetryFrame,
)
from esc_gui_gemini.theme import SPACING_MD, SPACING_SM, set_status_badge


class _KpiColumn(QWidget):
    def __init__(self, title: str, initial_val: str, initial_sub: str, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(SPACING_SM, 2, SPACING_SM, 2)
        lay.setSpacing(2)

        self.title_label = QLabel(title)
        self.title_label.setProperty("role", "muted")
        lay.addWidget(self.title_label)

        self.value_label = QLabel(initial_val)
        self.value_label.setProperty("role", "kpiNum")
        lay.addWidget(self.value_label)

        self.sub_label = QLabel(initial_sub)
        self.sub_label.setProperty("role", "muted")
        lay.addWidget(self.sub_label)


class KpiStrip(QFrame):
    """Framed 4-column editorial KPI strip divided by crisp structural rules."""

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setProperty("role", "kpiBar")
        self.setFixedHeight(68)
        row = QHBoxLayout(self)
        row.setContentsMargins(SPACING_SM, 6, SPACING_SM, 6)
        row.setSpacing(SPACING_SM)

        self.speed_col = _KpiColumn("Tốc độ động cơ", "0 RPM", "Đặt: -- | eRPM: 0")
        self.bus_col = _KpiColumn("Điện áp & Công suất", "--.- V", "P: 0.0 W | VDDA: -- V")
        self.curr_col = _KpiColumn("Dòng nguồn tổng", "0.00 A", "Iq: +0.00 A | Id: +0.00 A")

        # 4th column: Status pill + context line
        state_col = QWidget()
        s_lay = QVBoxLayout(state_col)
        s_lay.setContentsMargins(SPACING_SM, 2, SPACING_SM, 2)
        s_lay.setSpacing(2)
        s_title = QLabel("Trạng thái điều khiển")
        s_title.setProperty("role", "muted")
        s_lay.addWidget(s_title)

        self.state_badge = QLabel("Chờ kết nối")
        self.state_badge.setProperty("status", "neutral")
        s_lay.addWidget(self.state_badge)

        self.state_sub_label = QLabel("Thuật toán: Chưa chạy")
        self.state_sub_label.setProperty("role", "muted")
        s_lay.addWidget(self.state_sub_label)

        cols = (self.speed_col, self.bus_col, self.curr_col, state_col)
        for idx, col in enumerate(cols):
            row.addWidget(col, 1)
            if idx < len(cols) - 1:
                vdiv = QFrame()
                vdiv.setProperty("role", "vHairline")
                vdiv.setFixedHeight(50)
                row.addWidget(vdiv)

    def reset(self) -> None:
        self.speed_col.value_label.setText("0 RPM")
        self.speed_col.sub_label.setText("Đặt: -- | eRPM: 0")
        self.bus_col.value_label.setText("--.- V")
        self.bus_col.sub_label.setText("P: 0.0 W | VDDA: -- V")
        self.curr_col.value_label.setText("0.00 A")
        self.curr_col.sub_label.setText("Iq: +0.00 A | Id: +0.00 A")
        set_status_badge(self.state_badge, "Chờ kết nối", "neutral")
        self.state_sub_label.setText("Thuật toán: Chưa chạy")

    def update_telemetry(self, tel: TelemetryFrame) -> None:
        vbus_v = tel.v_bus_mv / 1000.0
        itot_a = tel.i_total_ma / 1000.0
        power_w = vbus_v * itot_a
        self.bus_col.value_label.setText(f"{vbus_v:.2f} V")
        self.bus_col.sub_label.setText(f"P: {power_w:.1f} W | VDDA: {tel.vdda_mv / 1000.0:.2f} V")
        self.curr_col.value_label.setText(f"{itot_a:.2f} A")

        if tel.mode == ESC_MODE_FAULT:
            set_status_badge(self.state_badge, "Fault Latched", "danger")
            self.state_sub_label.setText("Đã ngắt công suất an toàn")
        elif tel.mode == ESC_MODE_IDLE:
            set_status_badge(self.state_badge, "IDLE (An toàn)", "success")
            self.state_sub_label.setText("Động cơ đang dừng")
            self.speed_col.value_label.setText("0 RPM")

    def update_sensorless(self, sl: SensorlessFrame, mode_is_6step: bool) -> None:
        if not mode_is_6step and sl.state == SL_STATE_IDLE:
            return
        self.speed_col.value_label.setText(f"{sl.rpm:,} RPM")
        tgt = f"{sl.target_rpm:,} RPM" if sl.pi_mode else f"Duty {sl.duty_pm / 10.0:.1f}%"
        self.speed_col.sub_label.setText(f"Đặt: {tgt} | eRPM: {sl.erpm:,}")
        self.curr_col.sub_label.setText(f"Duty: {sl.duty_pm / 10.0:.1f}% | Step: {sl.t_step_us} us")

        if sl.state != SL_STATE_IDLE:
            short_names = {1: "Align", 2: "Ramp", 3: "Khóa BEMF"}
            name = short_names.get(sl.state, SL_STATE_NAMES.get(sl.state, f"State {sl.state}"))
            st = "success" if sl.state == SL_STATE_CLOSED else "warning"
            set_status_badge(self.state_badge, f"6-Step: {name}", st)
            self.state_sub_label.setText(f"ZCD Lock: {sl.zcd_locks} | Miss: {sl.zcd_misses}")

    def update_foc(self, foc: FocFrame, mode_is_foc: bool, target_rpm: Optional[int] = None) -> None:
        if not mode_is_foc and foc.state == FOC_STATE_IDLE:
            return
        self.curr_col.sub_label.setText(f"Iq: {foc.iq_ma / 1000.0:+.2f} A | Id: {foc.id_ma / 1000.0:+.2f} A")
        if foc.state != FOC_STATE_IDLE:
            self.speed_col.value_label.setText(f"{foc.rpm:,} RPM")
            tgt_txt = f"{target_rpm:,} RPM" if (foc.state == FOC_STATE_CLOSED_RPM and target_rpm) else "--"
            self.speed_col.sub_label.setText(f"Đặt: {tgt_txt} | Theta: {foc.theta_deg:.1f} deg")
            short_foc = {
                1: "Open Vq",
                2: "Align",
                3: "I-F Ramp",
                4: "Vòng kín Iq",
                5: "Vòng kín RPM",
                6: "Auto-ID Rs/Ls",
                7: "Align Encoder",
                8: "Flying Start",
                9: "Auto-ID Flux",
            }
            name = short_foc.get(foc.state, FOC_STATE_NAMES.get(foc.state, f"State {foc.state}"))
            st = "success" if foc.state in (FOC_STATE_CLOSED_IQ, FOC_STATE_CLOSED_RPM) else "warning"
            set_status_badge(self.state_badge, f"FOC: {name}", st)
            short_sensors = {1: "Ortega", 2: "MT6701", 3: "SMO", 4: "Hybrid"}
            sensor_name = short_sensors.get(foc.sensor_mode, FOC_SENSOR_NAMES.get(foc.sensor_mode, "--"))
            lock_txt = "LOCKED" if (foc.obs_locked or foc.sensor_mode == FOC_SENSOR_MT6701) else "TRACKING"
            self.state_sub_label.setText(f"{sensor_name} - {lock_txt}")
