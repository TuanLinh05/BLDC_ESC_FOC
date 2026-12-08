"""Top KPI Summary Cards for Speed, Bus Power, Current, and Controller State."""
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
from esc_gui.theme import SPACING_MD, SPACING_SM, SPACING_XS, set_status_badge


class KpiStatCard(QFrame):
    """Single clean metric card with title, bold monospace value, and context subtitle."""

    def __init__(self, title: str, initial_value: str, initial_sub: str, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setProperty("class", "kpiCard")
        self.setFixedHeight(68)

        lay = QVBoxLayout(self)
        lay.setContentsMargins(SPACING_MD, SPACING_SM - 2, SPACING_MD, SPACING_SM - 2)
        lay.setSpacing(2)

        self.title_label = QLabel(title)
        self.title_label.setProperty("class", "label-md")
        lay.addWidget(self.title_label)

        self.value_label = QLabel(initial_value)
        self.value_label.setProperty("class", "kpiValue")
        lay.addWidget(self.value_label)

        self.sub_label = QLabel(initial_sub)
        self.sub_label.setProperty("class", "muted")
        lay.addWidget(self.sub_label)


class KpiRow(QWidget):
    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(SPACING_SM + 4)

        self.speed_card = KpiStatCard("TỐC ĐỘ ĐỘNG CƠ", "0 RPM", "Đặt: -- | eRPM: 0")
        self.bus_card = KpiStatCard("ĐIỆN ÁP & CÔNG SUẤT", "--.- V", "P: 0.0 W | VDDA: -- V")
        self.current_card = KpiStatCard("DÒNG NGUỒN (I_TOTAL)", "0.00 A", "Iq: +0.00 A | Id: +0.00 A")

        # Card 4 uses a clear status pill + detail line
        self.state_card = QFrame()
        self.state_card.setProperty("class", "kpiCard")
        self.state_card.setFixedHeight(68)
        s_lay = QVBoxLayout(self.state_card)
        s_lay.setContentsMargins(SPACING_MD, SPACING_SM - 2, SPACING_MD, SPACING_SM - 2)
        s_lay.setSpacing(2)

        s_title = QLabel("TRẠNG THÁI ĐIỀU KHIỂN")
        s_title.setProperty("class", "label-md")
        s_lay.addWidget(s_title)

        self.state_badge = QLabel("IDLE (CHỜ LỆNH)")
        self.state_badge.setProperty("status", "neutral")
        s_lay.addWidget(self.state_badge)

        self.state_sub_label = QLabel("Thuật toán: Chưa chạy")
        self.state_sub_label.setProperty("class", "muted")
        s_lay.addWidget(self.state_sub_label)

        row.addWidget(self.speed_card, 1)
        row.addWidget(self.bus_card, 1)
        row.addWidget(self.current_card, 1)
        row.addWidget(self.state_card, 1)

    def reset(self) -> None:
        self.speed_card.value_label.setText("0 RPM")
        self.speed_card.sub_label.setText("Đặt: -- | eRPM: 0")
        self.bus_card.value_label.setText("--.- V")
        self.bus_card.sub_label.setText("P: 0.0 W | VDDA: -- V")
        self.current_card.value_label.setText("0.00 A")
        self.current_card.sub_label.setText("Iq: +0.00 A | Id: +0.00 A")
        set_status_badge(self.state_badge, "CHƯA KẾT NỐI", "neutral")
        self.state_sub_label.setText("Thuật toán: Chờ kết nối")

    def update_telemetry(self, tel: TelemetryFrame) -> None:
        vbus_v = tel.v_bus_mv / 1000.0
        itot_a = tel.i_total_ma / 1000.0
        power_w = vbus_v * itot_a
        self.bus_card.value_label.setText(f"{vbus_v:.2f} V")
        self.bus_card.sub_label.setText(f"P: {power_w:.1f} W | VDDA: {tel.vdda_mv / 1000.0:.2f} V")
        self.current_card.value_label.setText(f"{itot_a:.2f} A")

        if tel.mode == ESC_MODE_FAULT:
            set_status_badge(self.state_badge, "FAULT LATCHED", "danger")
            self.state_sub_label.setText("Đã ngắt công suất an toàn")
        elif tel.mode == ESC_MODE_IDLE:
            set_status_badge(self.state_badge, "IDLE (AN TOÀN)", "success")
            self.state_sub_label.setText("Động cơ đang dừng")
            self.speed_card.value_label.setText("0 RPM")

    def update_sensorless(self, sl: SensorlessFrame, mode_is_6step: bool) -> None:
        if not mode_is_6step and sl.state == SL_STATE_IDLE:
            return
        self.speed_card.value_label.setText(f"{sl.rpm:,} RPM")
        tgt_str = f"{sl.target_rpm:,} RPM" if sl.pi_mode else f"Duty {sl.duty_pm / 10.0:.1f}%"
        self.speed_card.sub_label.setText(f"Đặt: {tgt_str} | eRPM: {sl.erpm:,}")
        self.current_card.sub_label.setText(f"Duty: {sl.duty_pm / 10.0:.1f}% | t_step: {sl.t_step_us} us")

        if sl.state != SL_STATE_IDLE:
            short_names = {1: "ALIGN", 2: "RAMP", 3: "Khóa BEMF"}
            name = short_names.get(sl.state, SL_STATE_NAMES.get(sl.state, f"STATE {sl.state}"))
            st = "success" if sl.state == SL_STATE_CLOSED else "warning"
            self._set_badge_text_sl(sl, name, st)
            self.state_sub_label.setText(f"ZCD Lock: {sl.zcd_locks} | Miss: {sl.zcd_misses}")

    def update_foc(self, foc: FocFrame, mode_is_foc: bool, target_rpm: Optional[int] = None) -> None:
        if not mode_is_foc and foc.state == FOC_STATE_IDLE:
            return
        self.current_card.sub_label.setText(
            f"Iq: {foc.iq_ma / 1000.0:+.2f} A | Id: {foc.id_ma / 1000.0:+.2f} A"
        )
        if foc.state != FOC_STATE_IDLE:
            self.speed_card.value_label.setText(f"{foc.rpm:,} RPM")
            tgt_txt = f"{target_rpm:,} RPM" if (foc.state == FOC_STATE_CLOSED_RPM and target_rpm) else "--"
            self.speed_card.sub_label.setText(f"Đặt: {tgt_txt} | Theta: {foc.theta_deg:.1f} deg")
            short_foc = {
                1: "Open-Loop Vq",
                2: "Align",
                3: "I-F Ramp",
                4: "Vòng kín Iq",
                5: "Vòng kín RPM",
                6: "Auto-ID Rs/Ls",
                7: "Align Encoder",
                8: "Flying Start",
                9: "Auto-ID Flux",
            }
            name = short_foc.get(foc.state, FOC_STATE_NAMES.get(foc.state, f"STATE {foc.state}"))
            st = "success" if foc.state in (FOC_STATE_CLOSED_IQ, FOC_STATE_CLOSED_RPM) else "warning"
            set_status_badge(self.state_badge, f"FOC: {name}", st)
            short_sensors = {1: "Ortega", 2: "MT6701", 3: "SMO", 4: "Hybrid"}
            sensor_name = short_sensors.get(foc.sensor_mode, FOC_SENSOR_NAMES.get(foc.sensor_mode, "--"))
            lock_txt = "LOCKED" if (foc.obs_locked or foc.sensor_mode == FOC_SENSOR_MT6701) else "TRACKING"
            self.state_sub_label.setText(f"{sensor_name} - {lock_txt}")

    def _set_badge_text_sl(self, sl: SensorlessFrame, name: str, st: str) -> None:
        set_status_badge(self.state_badge, f"6-Step: {name}", st)
        self.state_sub_label.setText(f"ZCD Lock: {sl.zcd_locks} | Miss: {sl.zcd_misses}")
