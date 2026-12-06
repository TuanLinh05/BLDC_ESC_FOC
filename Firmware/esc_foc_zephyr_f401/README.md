# ESC_BTL_01122026 — Field-Oriented Control (FOC) Firmware v3.1.0 (`STM32F401CCU6`, Zephyr 3.7.0)

Full 16 kHz single-precision FPU Field-Oriented Control firmware for the **ESC_BTL_01122026** 3-phase inverter (`IRF4905 / IRF3205 + TC4428A`, 3 inline phase shunts + bus shunt via `INA240A1DR`, `STM32F401CCU6` Black Pill), calibrated with real 2026-12-06 bench-identified **A2212 1000KV (7 PP)** parameters (`Rs = 0.167 Ω` via `FOC_IDENT`, `Ls ≈ 25 µH`, `ψ_f = 0.000788 Wb`, and `3048 ns` hardware BDTR dead-time verified past the measured `2600–2800 ns` PCB cross-conduction knee).

## 1. Architecture & Real-Time Timing

| Layer / Context | Frequency | Role |
|---|---|---|
| `TIM1_CC4` ISR (`hw_foc_power.c`, prio 1) | `16.000 kHz` (`ARR = 2625`, Center-Aligned) | Triggers 8-rank `ADC1 + DMA2` scan at `CCR4 = 2480` (hardware UP-count only), centering the `5.14 µs` 4-current scan inside the quiet `(0,0,0)` zero-vector. `3000 ns` hardware BDTR dead-time (`DTG = 0xBE`). |
| `DMA2_Stream0` ISR (`hw_esc_sensors.c` → `on_foc_dma_isr`, prio 1) | `16.000 kHz` (after `10.29 µs` scan, `52.2 µs` budget) | Runs full single-precision FPU FOC: 3-shunt zero-sequence-rejecting Clarke → Ortega/VESC Nonlinear Flux Observer (+ Angle-Tracking PLL) or `MT6701` angle → Park → decoupled d-q PI current loops → circular modulation limiter → 7-segment Min-Max SVPWM (`[6%, 94%]`) → preloaded `TIM1->CCR1/2/3`. |
| `esc_ctrl` thread (prio 2) | `1 kHz` MT6701 poll / `200 Hz` safety + Speed PI | Polls `MT6701` on `I2C1` (`PB6/PB7`, 10 Hz backoff if absent), evaluates hardware OCP/OVP/UVP/watchdog/stall interlocks, runs outer Speed PI (`Id_ref = 0`, `Iq_ref`), feeds `IWDG`. |
| `usb_rx` thread (prio 4) | Event-driven | Native USB-C CDC ACM parser (`*CRC8` verified) with **zero-latency bare `STOP` E-STOP bypass** directly cutting `TIM1->BDTR.MOE` and all 6 gate pins. |
| `telem_led` thread (prio 6) | `20–50 Hz` (`STREAM,<ms>`) | Emits `TEL,...` (v1/v2-compatible) + `FOC,...` telemetry frames and drives `PC13` status LED. |

## 2. Verified PCB Pinout (`ESC_BTL_01122026.NET`)

- **Gate Drive (`TIM1`, AF1, Active HIGH):** `PA8/9/10` (`HI_U/V/W`), `PB13/14/15` (`LO_U/V/W`)
- **Analog (`ADC1` 8-rank `15 cycles`, `10.29 µs`):** `PA0..PA3` (`I_U/I_V/I_W/I_Total`, `INA240A1DR` `±40 mV/A`), `PA4..PA7` (`U_12V/U_U/U_V/U_W`)
- **`MT6701` Magnetic Encoder (`Header J1`, `I2C1`, AF4, 400 kHz):**
  - `J1.1` → `PB6` (`SCL`), `J1.2` → `PB7` (`SDA`), `J1.3` → `GND`, `J1.4` → `3V3`
  - (`PB8/PB9` remain untouched for `ZCD_V/ZCD_W`.)
- **Host Link:** `PA11/PA12` native USB-C CDC ACM (`usart1/2/6`, `spi1`, `gpio_keys` disabled).

## 3. USB CDC Protocol Commands (`*CRC8`)

All v1 bring-up commands (`PING`, `INFO`, `STOP`, `CLEAR`, `CAL_ZERO`, `LIMIT`, `STREAM`, `PHASE`, `PAIR`, `PWM`, `STEP6`) remain available alongside the FOC command set:

| Command | Arguments | Description |
|---|---|---|
| `FOC_OPEN,<vq_mv>,<erpm>,<dir>` | `vq_mv` (`0..6000`), `erpm` (`100..60000`), `dir` (`0=CW, 1=CCW`) | Open-loop `Vq` sinusoidal SVPWM spin test (verifies phase order & inverter linearity without current/observer loops). |
| `FOC_IQ,<iq_ma>,<sensor>` | `iq_ma` (`-10000..10000`), `sensor` (`1=Observer, 2=MT6701`) | Closed-loop torque (`Iq`) control (`Id_ref = 0`). In sensorless mode automatically runs `ALIGN → I-F RAMP → OBSERVER LOCK`. |
| `FOC_RPM,<rpm>,<dir>,<sensor>` | `rpm` (`0..15000`), `dir` (`0/1`), `sensor` (`1=Observer, 2=MT6701`) | Closed-loop cascaded Speed PI + d-q Current FOC. |
| `FOC_CFG,<pp>,<rs_mohm>,<ls_uh>,<flux_uwb>,<bw_hz>,<iq_max_ma>,<obs_bw>` | Integer SI units | Updates motor & observer parameters and auto-recomputes `Kp_i = 2π·BW·Ls`, `Ki_i = 2π·BW·Rs`. |
| `FOC_PI,<kp_uA_per_rpm>,<ki_uA_per_rpms>` | µA/RPM, µA/(RPM·s) | Tunes outer Speed PI controller gains. |
| `FOC_IDENT` | — | Safe closed-loop `1.5 A` DC d-axis step identification of phase resistance `Rs` (auto-stops on completion). |
| `FOC_ALIGN` | — | Automatic `MT6701` mechanical zero-offset & direction (`±1`) alignment via 3-step electrical vector sweep. |
| `ENC_INFO` | — | Queries `MT6701` presence, 14-bit raw count, mechanical angle (`mdeg`), calibrated offset (`mdeg`), and direction. |

**FOC Telemetry Frame (`FOC,...`, 12 fields):**
`FOC,<t_ms>,<state>,<sensor_mode>,<theta_mdeg>,<rpm>,<id_ma>,<iq_ma>,<iq_ref_ma>,<vd_mv>,<vq_mv>,<obs_locked>*CRC8`

## 4. Safe First Bring-Up Procedure (Unregulated 12V Adapter — Propeller REMOVED!)

1. Flash `dist\esc_foc_f401_zephyr.hex` via `.\flash.ps1` (ST-LINK SWD) or STM32CubeProgrammer.
2. Connect USB-C (`COM23`) in the PyQt6 Debug GUI (`Tab 6: FOC`), verify `INFO` reports `3.1.0-foc-f401`, and run **`CAL_ZERO`** while motor is stopped.
3. Click **`Ident Rs`** (`FOC_IDENT`, 1.5 A DC for ~0.4 s) — verify measured `Rs` is ~`150–185 mΩ`.
4. Run **`Open-Loop Vq`** (`350–500 mV`, `1500–2500 eRPM`) — confirm smooth, whisper-quiet sinusoidal rotation and sinusoidal `I_U/I_V/I_W` currents with zero faults and `V_bus ≈ 12.0 V`.
5. Switch to **`Speed PI (Observer)`** at `1500–2500 RPM` CW/CCW — verify `ALIGN → IF_RAMP → CLOSED_RPM` lock (`Observer Lock = YES`, `Id ≈ 0`).
6. *(Optional when `MT6701` is mounted on `J1`)*: click **`Query Encoder`**, run **`Align MT6701`**, then switch sensor to **`MT6701`** for zero-speed full-torque sensored FOC!

## 5. Build & Verification

```powershell
powershell -ExecutionPolicy Bypass -File build.ps1 -Pristine -KeepDebug
```
Runs 4 pure-C99 host TDD + continuous-time 3-phase PMSM SIL suites (`-std=c99 -O2 -Wall -Wextra -Werror`), builds the Zephyr 3.7.0 ARM Cortex-M4F firmware, and validates Flash/RAM bounds, Cortex-M4 vector table, and Intel HEX checksums.
