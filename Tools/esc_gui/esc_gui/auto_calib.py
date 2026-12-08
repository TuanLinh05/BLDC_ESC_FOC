"""Non-blocking Auto-Calibration state machine decoupled from UI widgets."""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, auto
from typing import Optional

from PyQt6.QtCore import QObject, QTimer, pyqtSignal

from esc_gui.presets import OPT_FOC, build_optimized_6step_frames, build_optimized_foc_frames
from esc_gui.protocol import (
    ESC_MODE_FAULT,
    ESC_MODE_IDLE,
    FOC_STATE_IDENT_FLUX,
    FOC_STATE_IDENT_RS,
    FOC_STATE_IDLE,
    FocFrame,
    TelemetryFrame,
    build_cal_zero,
    build_enc_info,
    build_foc_get_id,
    build_foc_ident,
    build_foc_ident_flux,
    build_info,
    build_stop,
)
from esc_gui.transport import EscTransport


@dataclass(frozen=True)
class CalibResult:
    calibrated: bool
    vdda_mv: int
    v_bus_mv: int
    zero_mv: tuple[int, int, int, int]
    rs_mohm: int
    ls_uh: int
    flux_uwb: int
    dt_pm: int
    id_flags: int
    enc_present: bool
    enc_calibrated: bool
    foc_ident_supported: bool


class _Stage(Enum):
    IDLE = auto()
    CAL_ZERO = auto()
    IDENT_RS_LS = auto()
    IDENT_FLUX = auto()
    QUERY_SUMMARY = auto()


class AutoCalibCoordinator(QObject):
    """Runs CAL_ZERO -> FOC_IDENT -> FOC_IDENT_FLUX -> FOC_GET_ID -> apply presets."""

    stage_changed = pyqtSignal(int, int, str)  # step_idx, total_steps, message
    completed = pyqtSignal(object)            # CalibResult
    failed = pyqtSignal(str)
    cancelled = pyqtSignal()

    TOTAL_STEPS = 4

    def __init__(self, transport: EscTransport, step_timeout_ms: int = 6000) -> None:
        super().__init__(transport)
        self._transport = transport
        self._step_timeout_ms = max(20, int(step_timeout_ms))
        self._stage = _Stage.IDLE
        self._saw_active_foc = False
        self._last_tel: Optional[TelemetryFrame] = None
        self._last_result: Optional[CalibResult] = None

        self._zero_mv: tuple[int, int, int, int] = (1650, 1650, 1650, 1650)
        self._rs_mohm = OPT_FOC.default_rs_mohm
        self._ls_uh = OPT_FOC.default_ls_uh
        self._flux_uwb = OPT_FOC.default_flux_uwb
        self._dt_pm = 21
        self._id_flags = 0
        self._foc_ident_supported = True
        self._enc_present = False
        self._enc_cal = False
        self._got_foc_id = False
        self._got_enc_info = False

        self._timer = QTimer(self)
        self._timer.setSingleShot(True)
        self._timer.timeout.connect(self._on_step_timeout)

        self._transport.response_received.connect(self._on_response)
        self._transport.telemetry_received.connect(self._on_telemetry)
        self._transport.foc_received.connect(self._on_foc)

    @property
    def is_running(self) -> bool:
        return self._stage != _Stage.IDLE

    @property
    def last_result(self) -> Optional[CalibResult]:
        return self._last_result

    def start(self) -> bool:
        if self.is_running:
            return False
        if not self._transport.is_connected:
            self.failed.emit("Chưa kết nối ESC - hãy kết nối cổng COM hoặc MOCK_SIM trước.")
            return False
        if self._last_tel is not None and self._last_tel.mode == ESC_MODE_FAULT:
            self.failed.emit("ESC đang chốt lỗi FAULT - hãy bấm Clear Fault trước khi Auto Calib.")
            return False
        if self._last_tel is not None and self._last_tel.mode != ESC_MODE_IDLE:
            self.failed.emit("Hãy dừng động cơ về IDLE trước khi chạy Auto Calib.")
            return False

        self._reset_session_fields()
        self._enter_stage(_Stage.CAL_ZERO, 1, "Bước 1/4: Hiệu chuẩn điểm 0A cảm biến INA240...")
        self._transport.send_command(build_cal_zero())
        return True

    def cancel(self) -> None:
        if not self.is_running:
            return
        self._timer.stop()
        self._stage = _Stage.IDLE
        self._transport.send_command(build_stop())
        self.cancelled.emit()

    def _reset_session_fields(self) -> None:
        self._saw_active_foc = False
        self._rs_mohm = OPT_FOC.default_rs_mohm
        self._ls_uh = OPT_FOC.default_ls_uh
        self._flux_uwb = OPT_FOC.default_flux_uwb
        self._dt_pm = 21
        self._id_flags = 0
        self._foc_ident_supported = True
        self._enc_present = False
        self._enc_cal = False
        self._got_foc_id = False
        self._got_enc_info = False

    def _enter_stage(self, stage: _Stage, step_idx: int, msg: str) -> None:
        self._stage = stage
        self._saw_active_foc = False
        self._timer.start(self._step_timeout_ms)
        self.stage_changed.emit(step_idx, self.TOTAL_STEPS, msg)

    def _abort(self, reason: str) -> None:
        self._timer.stop()
        self._stage = _Stage.IDLE
        self.failed.emit(reason)

    def _on_step_timeout(self) -> None:
        if not self.is_running:
            return
        stage_name = self._stage.name
        self._transport.send_command(build_stop())
        self._abort(f"Quá thời gian chờ ở bước {stage_name}. Kiểm tra nguồn 12V và kết nối động cơ.")

    def _on_telemetry(self, tel: TelemetryFrame) -> None:
        self._last_tel = tel
        if self.is_running and tel.mode == ESC_MODE_FAULT:
            self._abort("Phát hiện lỗi phần cứng (FAULT) trong quá trình Auto Calib.")

    def _on_foc(self, foc: FocFrame) -> None:
        if not self.is_running:
            return
        if self._stage == _Stage.IDENT_RS_LS:
            if foc.state == FOC_STATE_IDENT_RS:
                self._saw_active_foc = True
            elif self._saw_active_foc and foc.state == FOC_STATE_IDLE:
                self._start_ident_flux()
        elif self._stage == _Stage.IDENT_FLUX:
            if foc.state == FOC_STATE_IDENT_FLUX:
                self._saw_active_foc = True
            elif self._saw_active_foc and foc.state == FOC_STATE_IDLE:
                self._start_query_summary()

    def _on_response(self, ok: bool, tag: str, extra: list[str]) -> None:
        if not self.is_running or tag == "PING":
            return

        if self._stage == _Stage.CAL_ZERO:
            if ok and tag == "CAL_DONE":
                if len(extra) >= 4:
                    try:
                        self._zero_mv = (int(extra[0]), int(extra[1]), int(extra[2]), int(extra[3]))
                    except ValueError:
                        pass
                self._start_ident_rs()
            elif not ok:
                self._abort(f"Hiệu chuẩn 0A thất bại: {tag}")
            return

        if self._stage in (_Stage.IDENT_RS_LS, _Stage.IDENT_FLUX):
            if not ok and tag == "UNKNOWN":
                self._foc_ident_supported = False
                self._finish_calibration(apply_foc=False)
            elif not ok:
                self._abort(f"Nhận dạng động cơ bị từ chối: {tag}")
            return

        if self._stage == _Stage.QUERY_SUMMARY:
            self._handle_summary_response(ok, tag, extra)

    def _handle_summary_response(self, ok: bool, tag: str, extra: list[str]) -> None:
        if ok and tag == "FOC_ID" and len(extra) >= 5:
            try:
                self._rs_mohm = int(extra[0])
                self._ls_uh = int(extra[1])
                self._flux_uwb = int(extra[2])
                self._dt_pm = int(extra[3])
                self._id_flags = int(extra[4], 16)
            except ValueError:
                pass
            self._got_foc_id = True
        elif ok and tag == "ENC_INFO" and len(extra) >= 6:
            try:
                self._enc_present = int(extra[0]) != 0
                self._enc_cal = int(extra[3]) != 0
            except ValueError:
                pass
            self._got_enc_info = True
        elif not ok and tag == "UNKNOWN":
            if not self._got_foc_id:
                self._got_foc_id = True
            else:
                self._got_enc_info = True

        if self._got_foc_id and self._got_enc_info:
            self._finish_calibration(apply_foc=True)

    def _start_ident_rs(self) -> None:
        self._enter_stage(_Stage.IDENT_RS_LS, 2, "Bước 2/4: Đang đo điện trở Rs và điện cảm Ls...")
        self._transport.send_command(build_foc_ident())

    def _start_ident_flux(self) -> None:
        self._enter_stage(_Stage.IDENT_FLUX, 3, "Bước 3/4: Đang nhận dạng từ thông nam châm...")
        self._transport.send_command(build_foc_ident_flux())

    def _start_query_summary(self) -> None:
        self._enter_stage(_Stage.QUERY_SUMMARY, 4, "Bước 4/4: Nạp cấu hình tối ưu 6-Step & FOC...")
        self._transport.send_command(build_foc_get_id())
        self._transport.send_command(build_enc_info())
        self._transport.send_command(build_info())

    def _finish_calibration(self, apply_foc: bool) -> None:
        self._timer.stop()
        self._stage = _Stage.IDLE

        for frame in build_optimized_6step_frames():
            self._transport.send_command(frame)
        if apply_foc:
            for frame in build_optimized_foc_frames(self._rs_mohm, self._ls_uh, self._flux_uwb, include_cfg=True):
                self._transport.send_command(frame)

        vdda = self._last_tel.vdda_mv if self._last_tel is not None else 3300
        vbus = self._last_tel.v_bus_mv if self._last_tel is not None else 12000
        result = CalibResult(
            calibrated=True,
            vdda_mv=vdda,
            v_bus_mv=vbus,
            zero_mv=self._zero_mv,
            rs_mohm=self._rs_mohm,
            ls_uh=self._ls_uh,
            flux_uwb=self._flux_uwb,
            dt_pm=self._dt_pm,
            id_flags=self._id_flags,
            enc_present=self._enc_present,
            enc_calibrated=self._enc_cal,
            foc_ident_supported=self._foc_ident_supported,
        )
        self._last_result = result
        self.stage_changed.emit(self.TOTAL_STEPS, self.TOTAL_STEPS, "Hoàn tất Auto Calib - Sẵn sàng vận hành")
        self.completed.emit(result)
