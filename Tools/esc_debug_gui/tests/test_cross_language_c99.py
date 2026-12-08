"""Cross-language parity test: Python esc_gui.protocol <-> real compiled C99 firmware core."""
from __future__ import annotations

from datetime import date
import os
from pathlib import Path
import shutil
import subprocess

import pytest

from esc_gui.protocol import (
    ESC_FAULT_SHOOT_THROUGH_REQ,
    ESC_MODE_FAULT,
    ESC_MODE_FOC,
    ESC_MODE_IDLE,
    ESC_MODE_SENSORLESS,
    ESC_MODE_STATIC,
    FOC_SENSOR_HYBRID,
    FOC_SENSOR_MT6701,
    FOC_SENSOR_OBSERVER,
    FOC_SENSOR_SMO,
    FOC_STATE_CLOSED_POS,
    FOC_STATE_FLYING_START,
    FOC_STATE_IDENT_FLUX,
    FOC_STATE_OPEN_VQ,
    SCOPE_TRIG_IMMED,
    SCOPE_TRIG_THETA0,
    SL_STATE_ALIGN,
    build_clear,
    build_enc_info,
    build_foc_adv,
    build_foc_align,
    build_foc_cap,
    build_foc_cap_get,
    build_foc_cap_stat,
    build_foc_cfg,
    build_foc_get_id,
    build_foc_ident,
    build_foc_ident_flux,
    build_foc_iq,
    build_foc_load,
    build_foc_nvm_reset,
    build_foc_open,
    build_foc_perf,
    build_foc_pi,
    build_foc_pos,
    build_foc_pos_cfg,
    build_foc_pos_info,
    build_foc_pos_zero,
    build_foc_rpm,
    build_foc_save,
    build_foc_v4,
    build_foc_v5,
    build_info,
    build_pair,
    build_phase,
    build_ping,
    build_sl_cfg,
    build_sl_pi,
    build_sl_rpm,
    build_sl_start,
    build_stop,
    parse_foc,
    parse_pos_info,
    parse_response,
    parse_scope_sample,
    parse_sensorless,
    parse_telemetry,
    wrap_frame,
)

CORE_DIR = (
    Path(__file__).resolve().parents[3]
    / "Firmware"
    / "esc_bringup_zephyr_f401"
    / "core"
)

V2_CORE_DIR = (
    Path(__file__).resolve().parents[3]
    / "Firmware"
    / "esc_sensorless_zephyr_f401"
    / "core"
)

V3_CORE_DIR = (
    Path(__file__).resolve().parents[3]
    / "Firmware"
    / "esc_foc_zephyr_f401"
    / "core"
)

HARNESS_C = r"""
#include <stdio.h>
#include <string.h>
#include "esc_protocol.h"

int main(void) {
    esc_safety_t sm;
    esc_cal_t cal;
    esc_raw_sample_t raw = {0};
    esc_meas_t meas = {0};

    raw.vdda_mv = 3300u;
    raw.raw[0] = 1973u; /* +1.5A out to motor on U (-40 mV/A -> 1590 mV) */
    raw.raw[1] = 2122u; /* -1.5A return on V (+40 mV/A -> 1710 mV) */
    raw.raw[2] = 2048u;
    raw.raw[3] = 2122u; /* +1.5A I_Total (+40 mV/A -> 1710 mV) */
    raw.raw[4] = 2882u; /* 12.0V bus */
    raw.raw[5] = 2575u; /* HI_U star-loaded 2.075V */
    raw.raw[6] = 191u;
    raw.raw[7] = 191u;
    raw.zcd_mask = 0x01u;

    esc_cal_init_default(&cal, raw.vdda_mv);
    esc_sensors_convert(&raw, &cal, &meas);
    esc_safety_init(&sm, 0u);

    char line[160];
    char resp[256];
    uint32_t t_ms = 100u;

    while (fgets(line, sizeof(line), stdin) != NULL) {
        size_t len = strlen(line);
        while (len > 0u && (line[len - 1u] == '\n' || line[len - 1u] == '\r')) {
            line[--len] = '\0';
        }
        if (strcmp(line, "__TEL__") == 0) {
            if (esc_proto_format_telemetry(t_ms, &sm, &raw, &meas, resp, sizeof(resp)) > 0u) {
                fputs(resp, stdout);
            }
        } else {
            if (esc_proto_handle_line(line, &sm, &meas, &cal, t_ms, NULL, resp, sizeof(resp)) > 0u) {
                fputs(resp, stdout);
            }
        }
        t_ms += 10u;
    }
    return 0;
}
"""


def _find_gcc() -> str | None:
    for cand in (
        shutil.which("gcc"),
        r"C:\msys64\ucrt64\bin\gcc.exe",
        r"C:\msys64\mingw64\bin\gcc.exe",
    ):
        if cand and Path(cand).is_file():
            return str(cand)
    return None


def test_python_gui_protocol_interoperates_with_real_c99_firmware_core():
    gcc = _find_gcc()
    if gcc is None:
        pytest.skip("Host gcc not available")

    today = date.today().isoformat()
    tmp_root = Path(os.environ.get("TEMP", rf"D:\Antigravity\{today}\tmp"))
    stage = tmp_root / "esc_cross_lang_test"
    if stage.exists():
        shutil.rmtree(stage)
    stage.mkdir(parents=True, exist_ok=True)

    try:
        harness = stage / "harness.c"
        harness.write_text(HARNESS_C, encoding="utf-8")
        exe = stage / "harness.exe"
        cmd = [
            gcc,
            "-std=c99",
            "-O2",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-I",
            str(CORE_DIR),
            str(harness),
            str(CORE_DIR / "esc_protocol.c"),
            str(CORE_DIR / "esc_safety.c"),
            str(CORE_DIR / "esc_sensors_math.c"),
            "-o",
            str(exe),
        ]
        build = subprocess.run(cmd, capture_output=True, text=True)
        assert build.returncode == 0, f"GCC build failed: {build.stderr}"

        # Drive the REAL C99 firmware protocol engine using Python GUI command builders!
        script = "".join(
            [
                build_ping(),
                build_info(),
                build_phase("U", "HI", 500),
                "__TEL__\n",
                wrap_frame("PHASE,U,HI,-100"),      # Must be rejected by C99 parse_u32
                wrap_frame("PAIR,U,U,500"),          # Shoot-through -> must latch FAULT
                "__TEL__\n",
                build_clear(),
                build_pair("U", "V", 1000),
                "__TEL__\n",
                build_stop(),
                "__TEL__\n",
            ]
        )
        run = subprocess.run([str(exe)], input=script, capture_output=True, text=True, check=True)
        lines = [ln for ln in run.stdout.splitlines() if ln.strip()]
        assert len(lines) == 12

        assert parse_response(lines[0])[:2] == (True, "PING")
        ok_info, tag_info, extra_info = parse_response(lines[1])
        assert ok_info is True and tag_info == "INFO" and "zephyr-f401" in extra_info[0]
        assert parse_response(lines[2])[:2] == (True, "PHASE")

        # Real C99 telemetry parsed by Python GUI parser
        tel_hi = parse_telemetry(lines[3])
        assert tel_hi is not None
        assert tel_hi.mode == ESC_MODE_STATIC
        assert tel_hi.fet_mask == 0x01
        assert tel_hi.zcd_mask == 0x01
        assert 1470 <= tel_hi.i_phase_ma[0] <= 1530
        assert -1530 <= tel_hi.i_phase_ma[1] <= -1470
        assert 1470 <= tel_hi.i_total_ma <= 1530
        assert 11970 <= tel_hi.v_bus_mv <= 12030

        # Negative pulse rejected
        assert parse_response(lines[4])[0] is False

        # Shoot-through rejected & latched FAULT in C99
        assert parse_response(lines[5])[0] is False
        tel_fault = parse_telemetry(lines[6])
        assert tel_fault is not None
        assert tel_fault.mode == ESC_MODE_FAULT
        assert (tel_fault.fault_mask & ESC_FAULT_SHOOT_THROUGH_REQ) != 0
        assert tel_fault.fet_mask == 0

        # Clear -> Pair U+V -> Stop -> IDLE
        assert parse_response(lines[7])[:2] == (True, "CLEAR")
        assert parse_response(lines[8])[:2] == (True, "PAIR")
        tel_pair = parse_telemetry(lines[9])
        assert tel_pair is not None and tel_pair.fet_mask == 0x09  # HI_U | LO_V
        assert parse_response(lines[10])[:2] == (True, "STOP")
        tel_stop = parse_telemetry(lines[11])
        assert tel_stop is not None and tel_stop.mode == ESC_MODE_IDLE and tel_stop.fet_mask == 0
    finally:
        shutil.rmtree(stage, ignore_errors=True)


V2_HARNESS_C = r"""
#include <stdio.h>
#include <string.h>
#include "esc_protocol.h"

int main(void) {
    esc_safety_t sm;
    esc_cal_t cal;
    esc_raw_sample_t raw = {0};
    esc_meas_t meas = {0};

    raw.vdda_mv = 3300u;
    raw.raw[0] = 2048u;
    raw.raw[1] = 2048u;
    raw.raw[2] = 2048u;
    raw.raw[3] = 2048u;
    raw.raw[4] = 2882u; /* 12.0V bus */
    raw.zcd_mask = 0x05u;

    esc_cal_init_default(&cal, raw.vdda_mv);
    esc_sensors_convert(&raw, &cal, &meas);
    esc_safety_init(&sm, 0u);

    char line[160];
    char resp[256];
    uint32_t t_ms = 100u;

    while (fgets(line, sizeof(line), stdin) != NULL) {
        size_t len = strlen(line);
        while (len > 0u && (line[len - 1u] == '\n' || line[len - 1u] == '\r')) {
            line[--len] = '\0';
        }
        if (strcmp(line, "__TEL__") == 0) {
            if (esc_proto_format_telemetry(t_ms, &sm, &raw, &meas, resp, sizeof(resp)) > 0u) {
                fputs(resp, stdout);
            }
        } else if (strcmp(line, "__SL__") == 0) {
            if (esc_proto_format_sensorless(t_ms, &sm.sl, resp, sizeof(resp)) > 0u) {
                fputs(resp, stdout);
            }
        } else {
            if (esc_proto_handle_line(line, &sm, &meas, &cal, t_ms, t_ms * 1000u, NULL,
                                      resp, sizeof(resp)) > 0u) {
                fputs(resp, stdout);
            }
        }
        t_ms += 10u;
    }
    return 0;
}
"""


def test_python_gui_sensorless_v2_interoperates_with_real_c99_core():
    gcc = _find_gcc()
    if gcc is None:
        pytest.skip("Host gcc not available")

    today = date.today().isoformat()
    tmp_root = Path(os.environ.get("TEMP", rf"D:\Antigravity\{today}\tmp"))
    stage = tmp_root / "esc_cross_lang_v2_test"
    if stage.exists():
        shutil.rmtree(stage)
    stage.mkdir(parents=True, exist_ok=True)

    try:
        harness = stage / "harness_v2.c"
        harness.write_text(V2_HARNESS_C, encoding="utf-8")
        exe = stage / "harness_v2.exe"
        cmd = [
            gcc,
            "-std=c99",
            "-O2",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-I",
            str(V2_CORE_DIR),
            str(harness),
            str(V2_CORE_DIR / "esc_protocol.c"),
            str(V2_CORE_DIR / "esc_safety.c"),
            str(V2_CORE_DIR / "esc_sensorless.c"),
            str(V2_CORE_DIR / "esc_sensors_math.c"),
            "-o",
            str(exe),
        ]
        build = subprocess.run(cmd, capture_output=True, text=True)
        assert build.returncode == 0, f"GCC v2 build failed: {build.stderr}"

        script = "".join(
            [
                build_info(),
                build_sl_cfg(7, 90, 250, 120, 20000, 2000, 20, 3, 5),
                build_sl_pi(25, 80),
                build_sl_start(220, 0),
                "__TEL__\n",
                "__SL__\n",
                build_sl_rpm(3000, 0),
                "__SL__\n",
                build_stop(),
                "__TEL__\n",
            ]
        )
        run = subprocess.run([str(exe)], input=script, capture_output=True, text=True, check=True)
        lines = [ln for ln in run.stdout.splitlines() if ln.strip()]
        assert len(lines) == 10

        ok_i, tag_i, extra_i = parse_response(lines[0])
        assert ok_i and tag_i == "INFO" and "sensorless-f401" in extra_i[0]
        assert parse_response(lines[1])[:2] == (True, "SL_CFG")
        assert parse_response(lines[2])[:2] == (True, "SL_PI")
        assert parse_response(lines[3])[:2] == (True, "SL_START")

        tel = parse_telemetry(lines[4])
        assert tel is not None and tel.mode == ESC_MODE_SENSORLESS

        sl1 = parse_sensorless(lines[5])
        assert sl1 is not None and sl1.state == SL_STATE_ALIGN and sl1.pi_mode is False

        assert parse_response(lines[6])[:2] == (True, "SL_RPM")
        sl2 = parse_sensorless(lines[7])
        assert sl2 is not None and sl2.pi_mode is True and sl2.target_rpm == 3000

        assert parse_response(lines[8])[:2] == (True, "STOP")
        tel_stop = parse_telemetry(lines[9])
        assert tel_stop is not None and tel_stop.mode == ESC_MODE_IDLE
    finally:
        shutil.rmtree(stage, ignore_errors=True)


V3_HARNESS_C = r"""
#include <stdio.h>
#include <string.h>
#include "esc_protocol.h"
#include "esc_foc_scope.h"

static void mock_enc(void *ctx, esc_enc_status_t *out) {
    (void)ctx;
    out->present  = true;
    out->raw_14b  = 4096u;
    out->mech_rad = 1.5707963f; /* 90.0 deg */
}

static uint32_t g_nvm_seq = 0u;
static int mock_nvm_save(void *ctx, uint32_t *seq, uint32_t *slot) {
    (void)ctx;
    *seq  = ++g_nvm_seq;
    *slot = (g_nvm_seq - 1u) % 1024u;
    return 0;
}
static int mock_nvm_load(void *ctx, uint32_t *seq, uint32_t *slot) {
    (void)ctx;
    if (g_nvm_seq == 0u) return -2;
    *seq  = g_nvm_seq;
    *slot = (g_nvm_seq - 1u) % 1024u;
    return 0;
}
static int mock_nvm_reset(void *ctx) {
    (void)ctx;
    g_nvm_seq = 0u;
    return 0;
}

static uint32_t g_perf_ov = 1u;
static void mock_perf(void *ctx, bool reset, esc_perf_stats_t *out) {
    (void)ctx;
    if (reset) g_perf_ov = 0u;
    out->isr_last_us_x10 = 235u;
    out->isr_max_us_x10  = reset ? 235u : 289u;
    out->isr_overruns    = g_perf_ov;
    out->dma_rate_hz     = 16000u;
}

int main(void) {
    esc_safety_t sm;
    esc_cal_t cal;
    esc_foc_scope_t scope;
    esc_raw_sample_t raw = {0};
    esc_meas_t meas = {0};

    raw.vdda_mv = 3300u;
    raw.raw[0] = 2048u;
    raw.raw[1] = 2048u;
    raw.raw[2] = 2048u;
    raw.raw[3] = 2048u;
    raw.raw[4] = 2882u; /* 12.0V bus */
    raw.zcd_mask = 0x00u;

    esc_cal_init_default(&cal, raw.vdda_mv);
    esc_sensors_convert(&raw, &cal, &meas);
    esc_safety_init(&sm, 0u);
    esc_foc_scope_init(&scope);

    const esc_proto_hooks_t hooks = {
        .on_cal_zero_req      = NULL,
        .on_stream_period_set = NULL,
        .on_get_enc_status    = mock_enc,
        .scope                = &scope,
        .on_scope_dump_req    = NULL,
        .on_nvm_save          = mock_nvm_save,
        .on_nvm_load          = mock_nvm_load,
        .on_nvm_reset         = mock_nvm_reset,
        .on_get_perf          = mock_perf,
        .ctx                  = NULL,
    };

    char line[160];
    char resp[256];
    uint32_t t_ms = 200u;

    while (fgets(line, sizeof(line), stdin) != NULL) {
        size_t len = strlen(line);
        while (len > 0u && (line[len - 1u] == '\n' || line[len - 1u] == '\r')) {
            line[--len] = '\0';
        }
        if (strcmp(line, "__TEL__") == 0) {
            if (esc_proto_format_telemetry(t_ms, &sm, &raw, &meas, resp, sizeof(resp)) > 0u) {
                fputs(resp, stdout);
            }
        } else if (strcmp(line, "__FOC__") == 0) {
            if (esc_proto_format_foc(t_ms, &sm.foc, resp, sizeof(resp)) > 0u) {
                fputs(resp, stdout);
            }
        } else if (strcmp(line, "__FILL_SCOPE__") == 0) {
            for (uint32_t k = 0u; k < ESC_FOC_SCOPE_LEN; ++k) {
                esc_foc_scope_push_isr(&scope, 1.25f, -0.62f, -0.63f, 0.0f, 1.25f,
                                       0.1f, 2.4f, 0.5f, 12.01f, 3000.0f);
            }
            esc_foc_scope_sample_t s0;
            if (esc_foc_scope_get(&scope, 0u, &s0) &&
                esc_proto_format_scope_sample(0u, &s0, resp, sizeof(resp)) > 0u) {
                fputs(resp, stdout);
            }
        } else if (strcmp(line, "__FILL_SCOPE_AVG4__") == 0) {
            float th = 5.0f;
            for (uint32_t k = 0u; k < 4000u && scope.state != ESC_SCOPE_READY; ++k) {
                th += 0.13f;
                if (th >= 6.2831853f) th -= 6.2831853f;
                esc_foc_scope_push_isr(&scope, 1.50f, -0.75f, -0.75f, 0.0f, 1.50f,
                                       0.1f, 2.4f, th, 12.01f, 3000.0f);
            }
            esc_foc_scope_sample_t s0;
            if (esc_foc_scope_get(&scope, 0u, &s0) &&
                esc_proto_format_scope_sample(0u, &s0, resp, sizeof(resp)) > 0u) {
                fputs(resp, stdout);
            }
        } else if (strcmp(line, "__CAL_ENC__") == 0) {
            sm.foc.par.enc_calibrated = true;
            sm.foc.par.enc_zero_rad   = 0.0f;
            sm.foc.par.enc_dir        = 1;
            fputs("OK,CAL_ENC*00\n", stdout);
        } else {
            if (esc_proto_handle_line(line, &sm, &meas, &cal, t_ms, &hooks,
                                      resp, sizeof(resp)) > 0u) {
                fputs(resp, stdout);
            }
        }
        t_ms += 10u;
    }
    return 0;
}
"""


def test_python_gui_foc_v3_interoperates_with_real_c99_core():
    gcc = _find_gcc()
    if gcc is None:
        pytest.skip("Host gcc not available")

    today = date.today().isoformat()
    tmp_root = Path(os.environ.get("TEMP", rf"D:\Antigravity\{today}\tmp"))
    stage = tmp_root / "esc_cross_lang_v3_test"
    if stage.exists():
        shutil.rmtree(stage)
    stage.mkdir(parents=True, exist_ok=True)

    try:
        harness = stage / "harness_v3.c"
        harness.write_text(V3_HARNESS_C, encoding="utf-8")
        exe = stage / "harness_v3.exe"
        cmd = [
            gcc,
            "-std=c99",
            "-O2",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-I",
            str(V3_CORE_DIR),
            str(harness),
            str(V3_CORE_DIR / "esc_protocol.c"),
            str(V3_CORE_DIR / "esc_safety.c"),
            str(V3_CORE_DIR / "esc_foc_ctrl.c"),
            str(V3_CORE_DIR / "esc_chime.c"),
            str(V3_CORE_DIR / "esc_foc_observer.c"),
            str(V3_CORE_DIR / "esc_foc_smo.c"),
            str(V3_CORE_DIR / "esc_foc_scope.c"),
            str(V3_CORE_DIR / "esc_nvm.c"),
            str(V3_CORE_DIR / "esc_foc_math.c"),
            str(V3_CORE_DIR / "esc_sensors_math.c"),
            "-lm",
            "-o",
            str(exe),
        ]
        build = subprocess.run(cmd, capture_output=True, text=True)
        assert build.returncode == 0, f"GCC v3 build failed: {build.stderr}"

        script = "".join(
            [
                build_info(),
                build_foc_cfg(7, 105, 25, 895, 250, 6000, 2000),
                build_foc_pi(2000, 12000),
                build_foc_adv(6000, 1500, 12800, 13600, True),
                build_foc_get_id(),
                build_enc_info(),
                build_foc_open(700, 3500, 0),
                "__TEL__\n",
                "__FOC__\n",
                build_foc_rpm(2500, 0, FOC_SENSOR_OBSERVER),  # Must reject without STOP
                build_stop(),
                build_foc_rpm(2500, 0, FOC_SENSOR_SMO),
                "__FOC__\n",
                build_stop(),
                build_foc_iq(900, FOC_SENSOR_MT6701),
                build_stop(),
                build_foc_ident(),
                build_stop(),
                build_foc_ident_flux(),
                "__FOC__\n",
                build_stop(),
                build_foc_align(),
                build_stop(),
                "__TEL__\n",
                build_foc_v4(20, 45, 1050),
                build_foc_save(),
                build_foc_load(),
                build_foc_nvm_reset(),
                build_foc_rpm(2600, 0, FOC_SENSOR_HYBRID),
                "__FOC__\n",
                build_foc_save(),  # Must be rejected with NVM_BUSY while running!
                build_foc_cap(1, SCOPE_TRIG_IMMED),
                "__FILL_SCOPE__\n",
                build_foc_cap_stat(),
                build_foc_cap_get(0),
                build_foc_v5(12, 700, True),
                build_foc_perf(False),
                build_foc_perf(True),
                build_foc_cap(1, SCOPE_TRIG_THETA0, 4),
                "__FILL_SCOPE_AVG4__\n",
                build_foc_cap_stat(),
                build_stop(),
                build_foc_pos(90000),  # Must reject before enc_calibrated=true
                "__CAL_ENC__\n",
                build_foc_pos_cfg(9000, 40000, 200, 1800),
                build_foc_pos(90000),
                "__FOC__\n",
                build_foc_pos_info(),
                build_foc_pos_zero(),
                build_foc_pos_info(),
                build_stop(),
            ]
        )
        run = subprocess.run([str(exe)], input=script, capture_output=True, text=True, check=True)
        lines = [ln for ln in run.stdout.splitlines() if ln.strip()]
        assert len(lines) == 51

        ok_i, tag_i, extra_i = parse_response(lines[0])
        assert ok_i and tag_i == "INFO" and "3.9.0-foc-f401" in extra_i[0]
        assert parse_response(lines[1])[:2] == (True, "FOC_CFG")
        assert parse_response(lines[2])[:2] == (True, "FOC_PI")
        assert parse_response(lines[3])[:2] == (True, "FOC_ADV")

        ok_id, tag_id, extra_id = parse_response(lines[4])
        assert ok_id and tag_id == "FOC_ID" and extra_id[0] == "105" and extra_id[1] == "25" and extra_id[2] == "895"

        ok_e, tag_e, extra_e = parse_response(lines[5])
        assert ok_e and tag_e == "ENC_INFO"
        assert extra_e[0] == "1" and extra_e[1] == "4096" and abs(int(extra_e[2]) - 90000) <= 5

        assert parse_response(lines[6])[:2] == (True, "FOC_OPEN")
        tel1 = parse_telemetry(lines[7])
        assert tel1 is not None and tel1.mode == ESC_MODE_FOC
        foc1 = parse_foc(lines[8])
        assert foc1 is not None and foc1.state == FOC_STATE_OPEN_VQ

        # Safety interlock: OPEN_VQ -> FOC_RPM without STOP is rejected
        assert parse_response(lines[9])[0] is False
        assert parse_response(lines[10])[:2] == (True, "STOP")

        # v3.3 default flying_start_en=true + sensor=3 (SMO)
        assert parse_response(lines[11])[:2] == (True, "FOC_RPM")
        foc2 = parse_foc(lines[12])
        assert foc2 is not None and foc2.state == FOC_STATE_FLYING_START and foc2.sensor_mode == FOC_SENSOR_SMO

        assert parse_response(lines[13])[:2] == (True, "STOP")
        assert parse_response(lines[14])[:2] == (True, "FOC_IQ")
        assert parse_response(lines[15])[:2] == (True, "STOP")
        assert parse_response(lines[16])[:2] == (True, "FOC_IDENT")
        assert parse_response(lines[17])[:2] == (True, "STOP")
        assert parse_response(lines[18])[:2] == (True, "FOC_IDENT_FLUX")
        foc_fl = parse_foc(lines[19])
        assert foc_fl is not None and foc_fl.state == FOC_STATE_IDENT_FLUX
        assert parse_response(lines[20])[:2] == (True, "STOP")
        assert parse_response(lines[21])[:2] == (True, "FOC_ALIGN")
        assert parse_response(lines[22])[:2] == (True, "STOP")
        tel_stop = parse_telemetry(lines[23])
        assert tel_stop is not None and tel_stop.mode == ESC_MODE_IDLE

        # v3.4 cross-language parity: FOC_V4, NVM IDLE guard, Hybrid sensor=4, Scope CAP
        assert parse_response(lines[24])[:2] == (True, "FOC_V4")
        assert parse_response(lines[25]) == (True, "FOC_SAVE", ["1", "0"])
        assert parse_response(lines[26]) == (True, "FOC_LOAD", ["1", "0"])
        assert parse_response(lines[27])[:2] == (True, "FOC_NVM_RESET")
        assert parse_response(lines[28])[:2] == (True, "FOC_RPM")
        foc_hyb = parse_foc(lines[29])
        assert foc_hyb is not None and foc_hyb.sensor_mode == FOC_SENSOR_HYBRID
        assert parse_response(lines[30]) == (False, "NVM_BUSY", [])
        assert parse_response(lines[31])[:2] == (True, "FOC_CAP")
        s_cap = parse_scope_sample(lines[32])
        assert s_cap is not None and s_cap.idx == 0 and s_cap.iu_ma == 1250 and s_cap.rpm == 3000
        assert parse_response(lines[33]) == (True, "CAP_STAT", ["3", "512", "1", "16000", "1"])
        s_get = parse_scope_sample(lines[34])
        assert s_get is not None and s_get.idx == 0 and s_get.iu_ma == 1250
        # v3.5 cross-language parity: FOC_V5, FOC_PERF, Coherent 4x Scope
        assert parse_response(lines[35])[:2] == (True, "FOC_V5")
        assert parse_response(lines[36]) == (True, "FOC_PERF", ["235", "289", "1", "16000"])
        assert parse_response(lines[37]) == (True, "FOC_PERF", ["235", "235", "0", "16000"])
        assert parse_response(lines[38])[:2] == (True, "FOC_CAP")
        s_avg4 = parse_scope_sample(lines[39])
        assert s_avg4 is not None and s_avg4.idx == 0 and s_avg4.iu_ma == 1500
        assert parse_response(lines[40]) == (True, "CAP_STAT", ["3", "512", "1", "16000", "4"])
        assert parse_response(lines[41])[:2] == (True, "STOP")

        # v3.6 cross-language parity: FOC_POS reject uncal -> cal -> FOC_POS_CFG -> FOC_POS -> POS_INFO -> ZERO
        assert parse_response(lines[42]) == (False, "FOC_POS_REJECT", [])
        assert parse_response(lines[44])[:2] == (True, "FOC_POS_CFG")
        assert parse_response(lines[45])[:2] == (True, "FOC_POS")
        foc_pos = parse_foc(lines[46])
        assert foc_pos is not None and foc_pos.state == FOC_STATE_CLOSED_POS
        assert foc_pos.sensor_mode == FOC_SENSOR_MT6701
        pi1 = parse_pos_info(lines[47])
        assert pi1 is not None and pi1.target_mdeg == 90000 and pi1.kp_mrpm_deg == 9000 and pi1.max_rpm == 1800
        assert parse_response(lines[48])[:2] == (True, "FOC_POS_ZERO")
        pi2 = parse_pos_info(lines[49])
        assert pi2 is not None and pi2.pos_mdeg == 0 and pi2.target_mdeg == 0
        assert parse_response(lines[50])[:2] == (True, "STOP")
    finally:
        shutil.rmtree(stage, ignore_errors=True)
