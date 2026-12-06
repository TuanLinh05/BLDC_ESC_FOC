"""Tab 1 — Stage 1: Read-Only Sensor Monitoring, Real-Time Plots, Zero Calibration & Limits."""
from __future__ import annotations

from collections import deque
import csv
from pathlib import Path
from typing import Optional

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import (
    QFileDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QPushButton,
    QSpinBox,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)
import pyqtgraph as pg

from esc_gui.protocol import (
    ADC_CHANNEL_META,
    ESC_MODE_FAULT,
    ESC_MODE_IDLE,
    ESC_MODE_SENSORLESS,
    TelemetryFrame,
    evaluate_idle_sensors,
)
from esc_gui.theme import (
    LIGHT_TOKENS,
    PLOT_COLORS,
    SPACING_MD,
    SPACING_SM,
    SPACING_XS,
    repolish,
)

PLOT_WINDOW = 250  # ~12.5 s at 20 Hz


class TabSensors(QWidget):
    cal_zero_clicked = pyqtSignal()
    limits_apply_clicked = pyqtSignal(int, int, int, int)  # imax_ma, vmin_mv, vmax_mv, max_duty_pm
    info_clicked = pyqtSignal()

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._paused = False
        self._log_rows: list[list[object]] = []
        self._t_buf: deque[float] = deque(maxlen=PLOT_WINDOW)
        self._i_bufs = [deque(maxlen=PLOT_WINDOW) for _ in range(4)]
        self._v_bufs = [deque(maxlen=PLOT_WINDOW) for _ in range(4)]

        root = QVBoxLayout(self)
        root.setContentsMargins(SPACING_MD, SPACING_MD, SPACING_MD, SPACING_MD)
        root.setSpacing(SPACING_MD)

        # Top banner: Stage 1 Read-Only status + ZCD indicators + VDDA
        top_card = QFrame()
        top_card.setProperty("class", "card")
        top_lay = QHBoxLayout(top_card)
        top_lay.setContentsMargins(SPACING_MD, SPACING_SM, SPACING_MD, SPACING_SM)
        top_lay.setSpacing(SPACING_MD)

        self.idle_badge = QLabel("GĐ 1 (Read-Only): Chờ dữ liệu...")
        self.idle_badge.setProperty("status", "neutral")
        top_lay.addWidget(self.idle_badge)

        self.vdda_label = QLabel("VDDA (VREFINT): ---- mV")
        self.vdda_label.setProperty("class", "mono")
        top_lay.addWidget(self.vdda_label)

        top_lay.addStretch(1)

        zcd_lbl = QLabel("LM339 ZCD:")
        zcd_lbl.setProperty("class", "label-md")
        top_lay.addWidget(zcd_lbl)

        self.zcd_badges: list[QLabel] = []
        for name, pin in (("U", "PB1"), ("V", "PB8"), ("W", "PB9")):
            b = QLabel(f"ZCD_{name} ({pin}): -")
            b.setProperty("status", "neutral")
            top_lay.addWidget(b)
            self.zcd_badges.append(b)

        root.addWidget(top_card)

        # Middle: 8-channel ADC table + Controls/Limits card
        mid_row = QHBoxLayout()
        mid_row.setSpacing(SPACING_MD)

        tbl_card = QFrame()
        tbl_card.setProperty("class", "card")
        tbl_lay = QVBoxLayout(tbl_card)
        tbl_lay.setContentsMargins(SPACING_MD, SPACING_SM, SPACING_MD, SPACING_SM)
        tbl_lay.setSpacing(SPACING_SM)

        tbl_hdr = QLabel("8 kênh ADC1 (PA0..PA7) — Đọc trực tiếp chưa cần kích FET")
        tbl_hdr.setProperty("class", "headline-sm")
        tbl_lay.addWidget(tbl_hdr)

        self.table = QTableWidget(8, 6)
        self.table.setHorizontalHeaderLabels(
            ["Kênh", "Chân / Mạch", "Raw (0..4095)", "V_pin (V)", "Giá trị vật lý", "Đánh giá nghỉ"]
        )
        self.table.setAlternatingRowColors(True)
        self.table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.table.verticalHeader().setVisible(False)
        self.table.verticalHeader().setDefaultSectionSize(30)
        hdr_view = self.table.horizontalHeader()
        if hdr_view is not None:
            hdr_view.setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
            hdr_view.setSectionResizeMode(1, QHeaderView.ResizeMode.Stretch)
            hdr_view.setSectionResizeMode(5, QHeaderView.ResizeMode.Stretch)
        self.table.setMinimumHeight(278)

        for row_idx, (ch_name, pin, desc) in enumerate(ADC_CHANNEL_META):
            self.table.setItem(row_idx, 0, QTableWidgetItem(ch_name))
            self.table.setItem(row_idx, 1, QTableWidgetItem(f"{pin} · {desc}"))
            for c in range(2, 6):
                item = QTableWidgetItem("--")
                if c in (2, 3, 4):
                    item.setTextAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
                self.table.setItem(row_idx, c, item)

        tbl_lay.addWidget(self.table)
        mid_row.addWidget(tbl_card, 3)

        # Calibration & Limits panel
        ctrl_card = QFrame()
        ctrl_card.setProperty("class", "card")
        ctrl_card.setMaximumWidth(330)
        ctrl_lay = QVBoxLayout(ctrl_card)
        ctrl_lay.setContentsMargins(SPACING_MD, SPACING_SM, SPACING_MD, SPACING_SM)
        ctrl_lay.setSpacing(SPACING_SM)

        c_hdr = QLabel("Hiệu chuẩn & Ngưỡng bảo vệ")
        c_hdr.setProperty("class", "headline-sm")
        ctrl_lay.addWidget(c_hdr)

        note = QLabel(
            "Lưu ý PA0 (I_U) dùng chung nút KEY BlackPill: không nhấn KEY khi đo. "
            "Ở không tải 0.02A, INA240A1 (40 mV/A ≈ 20 mA/LSB) chủ yếu xác nhận bias ~1.65V."
        )
        note.setProperty("class", "muted")
        note.setWordWrap(True)
        ctrl_lay.addWidget(note)

        self.cal_btn = QPushButton("Hiệu chuẩn 0A (CAL_ZERO)")
        self.cal_btn.setProperty("class", "primary")
        self.cal_btn.clicked.connect(self.cal_zero_clicked)
        ctrl_lay.addWidget(self.cal_btn)

        self.cal_status = QLabel("Offset 0A: Mặc định (VDDA/2)")
        self.cal_status.setProperty("class", "muted")
        self.cal_status.setWordWrap(True)
        ctrl_lay.addWidget(self.cal_status)

        grid = QGridLayout()
        grid.setSpacing(SPACING_XS)

        self.imax_spin = QSpinBox()
        self.imax_spin.setRange(200, 30000)
        self.imax_spin.setSingleStep(500)
        self.imax_spin.setValue(10000)
        self.imax_spin.setSuffix(" mA")

        self.vmin_spin = QSpinBox()
        self.vmin_spin.setRange(4000, 14000)
        self.vmin_spin.setSingleStep(500)
        self.vmin_spin.setValue(9000)
        self.vmin_spin.setSuffix(" mV")

        self.vmax_spin = QSpinBox()
        self.vmax_spin.setRange(12000, 17000)
        self.vmax_spin.setSingleStep(500)
        self.vmax_spin.setValue(15500)
        self.vmax_spin.setSuffix(" mV")

        self.duty_cap_spin = QSpinBox()
        self.duty_cap_spin.setRange(50, 950)
        self.duty_cap_spin.setSingleStep(50)
        self.duty_cap_spin.setValue(600)
        self.duty_cap_spin.setSuffix(" ‰")

        for r, (lbl, sp) in enumerate(
            (
                ("OCP I_max:", self.imax_spin),
                ("UVP V_min:", self.vmin_spin),
                ("OVP V_max:", self.vmax_spin),
                ("Trần Duty:", self.duty_cap_spin),
            )
        ):
            grid.addWidget(QLabel(lbl), r, 0)
            grid.addWidget(sp, r, 1)
        ctrl_lay.addLayout(grid)

        lim_row = QHBoxLayout()
        lim_row.setSpacing(SPACING_XS)
        self.apply_lim_btn = QPushButton("Áp dụng ngưỡng")
        self.apply_lim_btn.clicked.connect(
            lambda: self.limits_apply_clicked.emit(
                self.imax_spin.value(),
                self.vmin_spin.value(),
                self.vmax_spin.value(),
                self.duty_cap_spin.value(),
            )
        )
        lim_row.addWidget(self.apply_lim_btn)

        self.info_btn = QPushButton("Đọc INFO")
        self.info_btn.clicked.connect(self.info_clicked)
        lim_row.addWidget(self.info_btn)
        ctrl_lay.addLayout(lim_row)

        plot_row = QHBoxLayout()
        plot_row.setSpacing(SPACING_XS)
        self.pause_btn = QPushButton("Tạm dừng đồ thị")
        self.pause_btn.setCheckable(True)
        self.pause_btn.toggled.connect(self._on_pause_toggled)
        plot_row.addWidget(self.pause_btn)

        self.csv_btn = QPushButton("Xuất CSV")
        self.csv_btn.clicked.connect(self.export_csv)
        plot_row.addWidget(self.csv_btn)
        ctrl_lay.addLayout(plot_row)

        ctrl_lay.addStretch(1)
        mid_row.addWidget(ctrl_card, 1)
        root.addLayout(mid_row)

        # Bottom: Dual real-time pyqtgraph charts (Currents + Voltages)
        plots_row = QHBoxLayout()
        plots_row.setSpacing(SPACING_MD)

        self.curr_plot = pg.PlotWidget(title="Dòng điện INA240 (mA)")
        self.curr_plot.addLegend(offset=(8, 8))
        self.curr_plot.showGrid(x=True, y=True, alpha=0.25)
        self.curr_plot.setLabel("left", "mA")
        self.curr_plot.setLabel("bottom", "Thời gian", units="s")
        self.curr_curves = [
            self.curr_plot.plot(pen=pg.mkPen(PLOT_COLORS["U"], width=2), name="I_U"),
            self.curr_plot.plot(pen=pg.mkPen(PLOT_COLORS["V"], width=2), name="I_V"),
            self.curr_plot.plot(pen=pg.mkPen(PLOT_COLORS["W"], width=2), name="I_W"),
            self.curr_plot.plot(pen=pg.mkPen(PLOT_COLORS["TOTAL"], width=2.5), name="I_Total"),
        ]
        plots_row.addWidget(self.curr_plot, 1)

        self.volt_plot = pg.PlotWidget(title="Điện áp Bus & 3 Pha (V)")
        self.volt_plot.addLegend(offset=(8, 8))
        self.volt_plot.showGrid(x=True, y=True, alpha=0.25)
        self.volt_plot.setLabel("left", "V")
        self.volt_plot.setLabel("bottom", "Thời gian", units="s")
        self.volt_curves = [
            self.volt_plot.plot(pen=pg.mkPen(PLOT_COLORS["BUS"], width=2.5), name="U_12V"),
            self.volt_plot.plot(pen=pg.mkPen(PLOT_COLORS["U"], width=2), name="U_U*"),
            self.volt_plot.plot(pen=pg.mkPen(PLOT_COLORS["V"], width=2), name="U_V*"),
            self.volt_plot.plot(pen=pg.mkPen(PLOT_COLORS["W"], width=2), name="U_W*"),
        ]
        plots_row.addWidget(self.volt_plot, 1)

        root.addLayout(plots_row, 1)
        self.apply_plot_theme(LIGHT_TOKENS)

    def apply_plot_theme(self, tokens: dict[str, str]) -> None:
        for pw in (self.curr_plot, self.volt_plot):
            pw.setBackground(tokens["plot_bg"])
            for axis_name in ("bottom", "left"):
                ax = pw.getAxis(axis_name)
                ax.setPen(pg.mkPen(tokens["plot_fg"]))
                ax.setTextPen(pg.mkPen(tokens["plot_fg"]))

    def _on_pause_toggled(self, checked: bool) -> None:
        self._paused = checked
        self.pause_btn.setText("Tiếp tục đồ thị" if checked else "Tạm dừng đồ thị")

    def set_cal_done_text(self, zeros_mv: list[str]) -> None:
        if len(zeros_mv) >= 4:
            self.cal_status.setText(
                f"Đã hiệu chuẩn 0A (mV): U={zeros_mv[0]}, V={zeros_mv[1]}, "
                f"W={zeros_mv[2]}, Tot={zeros_mv[3]}"
            )

    def sync_from_info(self, extra: list[str]) -> int:
        """Auto-populate limit spinboxes from firmware OK,INFO response; returns max_duty_pm."""
        if len(extra) >= 5:
            try:
                imax = int(extra[1])
                vmin = int(extra[2])
                vmax = int(extra[3])
                max_duty = int(extra[4])
                self.imax_spin.setValue(imax)
                self.vmin_spin.setValue(vmin)
                self.vmax_spin.setValue(vmax)
                self.duty_cap_spin.setValue(max_duty)
                if len(extra) >= 10 and int(extra[5]) != 0:
                    self.set_cal_done_text(extra[6:10])
                return max_duty
            except ValueError:
                pass
        return self.duty_cap_spin.value()

    def update_telemetry(self, tel: TelemetryFrame) -> None:
        pins = tel.v_pin_mv
        self.vdda_label.setText(f"VDDA (VREFINT): {tel.vdda_mv} mV")

        zcd = tel.zcd_bits()
        for idx, (badge, (name, pin)) in enumerate(
            zip(self.zcd_badges, (("U", "PB1"), ("V", "PB8"), ("W", "PB9")))
        ):
            val = zcd[idx]
            badge.setText(f"ZCD_{name} ({pin}): {val}")
            st = "success" if val == 1 else "neutral"
            if badge.property("status") != st:
                badge.setProperty("status", st)
                repolish(badge)

        idle_eval = evaluate_idle_sensors(tel)
        if tel.mode == ESC_MODE_IDLE:
            if idle_eval["all_pass"]:
                self._set_badge(self.idle_badge, "GĐ 1 ĐẠT: U_12V & 4×INA240 ổn định!", "success")
            else:
                self._set_badge(self.idle_badge, "GĐ 1 CẢNH BÁO: Kiểm tra nguồn / offset INA240", "warning")
        elif tel.mode == ESC_MODE_FAULT:
            self._set_badge(self.idle_badge, "ĐANG CHỐT LỖI FAULT (6 FET ĐÃ TẮT)", "danger")
        elif tel.mode == ESC_MODE_SENSORLESS:
            self._set_badge(self.idle_badge, "Đang chạy Sensorless 6-Step BEMF (GĐ 5)", "success")
        else:
            self._set_badge(self.idle_badge, "Đang ở chế độ kích công suất (GĐ 2/3/4)", "warning")

        half_v = tel.vdda_mv / 2.0
        phys_strs = [
            f"{tel.i_phase_ma[0]:+d} mA",
            f"{tel.i_phase_ma[1]:+d} mA",
            f"{tel.i_phase_ma[2]:+d} mA",
            f"{tel.i_total_ma:+d} mA",
            f"{tel.v_bus_mv / 1000.0:.3f} V",
            f"{tel.v_phase_mv[0] / 1000.0:.3f} V",
            f"{tel.v_phase_mv[1] / 1000.0:.3f} V",
            f"{tel.v_phase_mv[2] / 1000.0:.3f} V",
        ]
        eval_strs = []
        for i in range(4):
            ok = abs(pins[i] - half_v) <= 120.0
            eval_strs.append("OK (~1.65V)" if ok else "LỆCH BIAS!")
        eval_strs.append("OK (10.5..13.5V)" if idle_eval["vbus_ok"] else "NGOÀI DẢI 12V")
        for i in range(3):
            if tel.mode == 0:
                eval_strs.append("OK (~0V)" if pins[5 + i] <= 120 else "CÓ ÁP DƯ!")
            else:
                eval_strs.append(f"V_pin={pins[5 + i]/1000.0:.3f}V")

        for r in range(8):
            self.table.item(r, 2).setText(str(tel.raw[r]))
            self.table.item(r, 3).setText(f"{pins[r] / 1000.0:.3f}")
            self.table.item(r, 4).setText(phys_strs[r])
            self.table.item(r, 5).setText(eval_strs[r])

        # Record for CSV export (keep latest 5000 rows)
        if len(self._log_rows) >= 5000:
            self._log_rows.pop(0)
        self._log_rows.append(
            [
                tel.t_ms,
                tel.mode,
                f"0x{tel.fault_mask:02X}",
                f"0x{tel.fet_mask:02X}",
                f"0x{tel.zcd_mask:02X}",
                tel.vdda_mv,
                *tel.raw,
                *tel.i_phase_ma,
                tel.i_total_ma,
                tel.v_bus_mv,
                *tel.v_phase_mv,
            ]
        )

        if self._paused:
            return

        t_s = tel.t_ms / 1000.0
        self._t_buf.append(t_s)
        i_vals = (*tel.i_phase_ma, tel.i_total_ma)
        v_vals = (
            tel.v_bus_mv / 1000.0,
            tel.v_phase_mv[0] / 1000.0,
            tel.v_phase_mv[1] / 1000.0,
            tel.v_phase_mv[2] / 1000.0,
        )
        t_list = list(self._t_buf)
        for idx in range(4):
            self._i_bufs[idx].append(i_vals[idx])
            self._v_bufs[idx].append(v_vals[idx])
            self.curr_curves[idx].setData(t_list, list(self._i_bufs[idx]))
            self.volt_curves[idx].setData(t_list, list(self._v_bufs[idx]))

    def export_csv(self) -> None:
        if not self._log_rows:
            return
        path, _ = QFileDialog.getSaveFileName(
            self,
            "Lưu dữ liệu kiểm thử ESC (CSV)",
            str(Path.home() / "esc_telemetry_log.csv"),
            "CSV Files (*.csv)",
            options=QFileDialog.Option.DontUseNativeDialog,
        )
        if not path:
            return
        headers = [
            "t_ms", "mode", "fault_hex", "fet_hex", "zcd_hex", "vdda_mv",
            "raw_iu", "raw_iv", "raw_iw", "raw_itot", "raw_u12v", "raw_uu", "raw_uv", "raw_uw",
            "iu_ma", "iv_ma", "iw_ma", "itot_ma", "vbus_mv", "vu_mv", "vv_mv", "vw_mv",
        ]
        with open(path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(headers)
            writer.writerows(self._log_rows)

    @staticmethod
    def _set_badge(label: QLabel, text: str, status: str) -> None:
        label.setText(text)
        if label.property("status") != status:
            label.setProperty("status", status)
            repolish(label)
