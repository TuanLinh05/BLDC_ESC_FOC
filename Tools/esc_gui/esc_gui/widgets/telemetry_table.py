"""Optimized compact 5-row Live Telemetry & Auto-Calib Summary Table."""
from __future__ import annotations

from typing import Optional

from PyQt6.QtCore import Qt
from PyQt6.QtGui import QFont
from PyQt6.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from esc_gui.auto_calib import CalibResult
from esc_gui.protocol import (
    ESC_MODE_FOC,
    ESC_MODE_SENSORLESS,
    FocFrame,
    SensorlessFrame,
    TelemetryFrame,
    decode_faults,
)
from esc_gui.theme import FONT_MONO, SPACING_MD, SPACING_SM, SPACING_XS


class TelemetryTable(QFrame):
    """Concise 5-row engineering summary table (zero raw ADC register clutter)."""

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setProperty("class", "card")

        lay = QVBoxLayout(self)
        lay.setContentsMargins(SPACING_MD, SPACING_SM + 4, SPACING_MD, SPACING_SM + 4)
        lay.setSpacing(SPACING_SM)

        hdr_row = QHBoxLayout()
        hdr = QLabel("Bảng thông số vận hành & hiệu chuẩn động cơ")
        hdr.setProperty("class", "headline-sm")
        hdr_row.addWidget(hdr)
        hdr_row.addStretch(1)
        sub = QLabel("Cập nhật 20 Hz")
        sub.setProperty("class", "muted")
        hdr_row.addWidget(sub)
        lay.addLayout(hdr_row)

        self.table = QTableWidget(5, 4)
        self.table.setHorizontalHeaderLabels(
            ["Thông số vận hành", "Giá trị đo", "Thông số động cơ (Calib)", "Giá trị nhận dạng"]
        )
        self.table.setAlternatingRowColors(True)
        self.table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.table.setSelectionMode(QTableWidget.SelectionMode.NoSelection)
        self.table.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.table.setShowGrid(True)
        self.table.verticalHeader().setVisible(False)
        self.table.verticalHeader().setDefaultSectionSize(38)

        hdr_view = self.table.horizontalHeader()
        if hdr_view is not None:
            hdr_view.setSectionResizeMode(QHeaderView.ResizeMode.Stretch)

        self.table.setMinimumHeight(228)

        left_labels = (
            "Tốc độ (Thực / Đặt)",
            "Nguồn Bus (V_bus / P_in)",
            "Dòng tổng & 3 pha (Iu/Iv/Iw)",
            "Điều khiển (Id/Iq hoặc Duty)",
            "Điện áp d-q hoặc ZCD",
        )
        right_labels = (
            "Điện trở pha (Rs)",
            "Điện cảm pha (Ls)",
            "Từ thông nam châm (psi_f)",
            "Offset 0A (INA240)",
            "MT6701 & Bảo vệ",
        )
        right_defaults = (
            "105 mOhm (Mặc định)",
            "25 uH (Mặc định)",
            "895 uWb (Mặc định)",
            "Chưa hiệu chuẩn",
            "Chưa kiểm tra - 0 lỗi",
        )

        mono_font = QFont(FONT_MONO.split(",")[0].strip("'"), 10)
        mono_font.setWeight(QFont.Weight.DemiBold)

        for r in range(5):
            self.table.setItem(r, 0, QTableWidgetItem(left_labels[r]))
            v_left = QTableWidgetItem("--")
            v_left.setTextAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            v_left.setFont(mono_font)
            self.table.setItem(r, 1, v_left)

            self.table.setItem(r, 2, QTableWidgetItem(right_labels[r]))
            v_right = QTableWidgetItem(right_defaults[r])
            v_right.setTextAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            v_right.setFont(mono_font)
            self.table.setItem(r, 3, v_right)

        self._enc_summary = "Chưa kiểm tra"
        lay.addWidget(self.table)

    def rowCount(self) -> int:
        return self.table.rowCount()

    def set_calib_result(self, res: CalibResult) -> None:
        tag = "Đo thực" if res.foc_ident_supported else "Tối ưu 6-Step"
        self.table.item(0, 3).setText(f"{res.rs_mohm} mOhm ({tag})")
        self.table.item(1, 3).setText(f"{res.ls_uh} uH ({tag})")
        self.table.item(2, 3).setText(f"{res.flux_uwb} uWb ({tag})")
        z = res.zero_mv
        self.table.item(3, 3).setText(f"{z[0]}/{z[1]}/{z[2]}/{z[3]} mV")
        self._enc_summary = "MT6701 OK" if res.enc_present else "Sensorless"
        self.table.item(4, 3).setText(f"{self._enc_summary} - 0 lỗi")

    def update_live(
        self,
        tel: TelemetryFrame,
        sl: Optional[SensorlessFrame],
        foc: Optional[FocFrame],
        active_algo: str,
        target_rpm_foc: Optional[int],
    ) -> None:
        vbus_v = tel.v_bus_mv / 1000.0
        itot_a = tel.i_total_ma / 1000.0
        power_w = vbus_v * itot_a

        self.table.item(1, 1).setText(f"{vbus_v:.2f} V / {power_w:.1f} W")
        self.table.item(2, 1).setText(
            f"{itot_a:.2f}A ({tel.i_phase_ma[0] / 1000.0:+.1f}/{tel.i_phase_ma[1] / 1000.0:+.1f}/{tel.i_phase_ma[2] / 1000.0:+.1f})"
        )

        if active_algo == "step6" and sl is not None and (tel.mode == ESC_MODE_SENSORLESS or sl.rpm > 0):
            tgt = f"{sl.target_rpm:,}" if sl.pi_mode else f"Duty {sl.duty_pm / 10.0:.1f}%"
            self.table.item(0, 1).setText(f"{sl.rpm:,} / {tgt} RPM")
            self.table.item(3, 1).setText(f"Duty: {sl.duty_pm / 10.0:.1f}% | Step: {sl.t_step_us} us")
            self.table.item(4, 1).setText(f"ZCD Lock: {sl.zcd_locks} | Miss: {sl.zcd_misses}")
        elif foc is not None and (tel.mode == ESC_MODE_FOC or active_algo == "foc"):
            tgt = f"{target_rpm_foc:,}" if target_rpm_foc else "--"
            self.table.item(0, 1).setText(f"{foc.rpm:,} / {tgt} RPM")
            self.table.item(3, 1).setText(
                f"Id:{foc.id_ma / 1000.0:+.2f} Iq:{foc.iq_ma / 1000.0:+.2f} A"
            )
            self.table.item(4, 1).setText(
                f"Vd:{foc.vd_mv / 1000.0:+.2f} Vq:{foc.vq_mv / 1000.0:+.2f} V"
            )
        else:
            self.table.item(0, 1).setText("0 / -- RPM")
            self.table.item(3, 1).setText("--")
            self.table.item(4, 1).setText("--")

        fault_txt = ", ".join(decode_faults(tel.fault_mask))
        status_txt = f"{self._enc_summary} - 0 lỗi" if tel.fault_mask == 0 else f"FAULT: {fault_txt}"
        self.table.item(4, 3).setText(status_txt)
