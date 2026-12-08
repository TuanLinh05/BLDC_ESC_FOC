# FOC `v3.4.0-foc-f401` — Stage 1 Real-Data-Calibrated Verification Report

- **Firmware target:** `3.4.0-foc-f401` (`d:\HK261\DTCSUD\BTL_02\Firmware\esc_foc_zephyr_f401\`)
- **Stage scope:** Stage 1 (all 4 Group-1 features implemented in production C99 + verified against real hardware plant parameters calibrated from `2026-12-07` live `COM23` runs). Ready for Stage 2 live hardware capture & fine-tuning after flashing onto STM32F401.
- **Hardware calibration baseline (from `2026-12-07_FOC_v3.3_Live_HW_Verification`):**
  - Motor: A2212 1000KV (`7` pole pairs)
  - Live Auto-ID v2 (`COM23`): `Rs = 115 mΩ`, `Ls = 14 µH` (`2 kHz` DFT), `ψf = 895.1 µWb` (bench ref) / `1009 µWb` (open-loop ID), `DT = 20‰`
  - Supply & sensing: `V_bus = 12.009 V`, `INA240` zero offsets `[1636, 1636, 1636, 1641] mV`, `30 mA` current noise σ, `1-tick` (`62.5 µs`) TIM1 preload lag.

---

## Summary of Stage 1 Testcases (TC1–TC5)

All 5 benchmarks compiled directly against production C99 firmware (`esc_foc_math.c`, `esc_foc_observer.c`, `esc_foc_smo.c`, `esc_foc_ctrl.c`, `esc_foc_scope.c`, `esc_nvm.c`) with `-std=c99 -O2 -Wall -Wextra -Werror` and passed with **`total fails = 0`**.

| TC | Feature Verified | Key Verified Results | Verdict |
|----|------------------|----------------------|---------|
| **TC1** | `16 kHz` ISR Ring-Buffer Scope (`FOC_CAP*`) + FFT/THD | `512 × 20 B` (`10 KB` RAM); `THETA0` triggers cleanly at `6.53°` (`3000 RPM`, `f1 = 343.75 Hz`); **`THD = 12.21%`** (`H5 = 11.09%`, `H7 = 4.79%`) vs ideal 6-Step 120° square-wave `31.08%` (**`2.55×`** cleaner); `8 kHz STEP` transient captures `3003 → 3283 RPM` (`Iq_peak = 2.33 A`) | **PASS** |
| **TC2** | STM32F401 Sector-5 Flash NVM (`0x08020000`, `128 KB`) | `128 B × 1,024` CRC-32 append-only log: empty sector returns `-2`, real `COM23` cal round-trip exact, torn write cut after 12 words falls back safely to `seq=1`, `1,030` sequential saves trigger exactly `1` sector erase and land at `slot=5` | **PASS** |
| **TC3** | Load-Torque Disturbance Observer (DOB, `FOC_V4`) | Sudden `+15 mN·m` (`+1.60 A`) load step & release @ `3500 RPM`:<br>• `DOB OFF`: droop **`573.7 RPM`**, unload overshoot **`+559.8 RPM`**, recovery `480 ms`<br>• `DOB 15 Hz` (default): droop **`316.5 RPM`** (**`-44.8%`**), overshoot **`+310.8 RPM`** (**`-44.5%`**), recovery **`55 ms`** (**`8.7×`** faster)<br>• `DOB 30 Hz`: droop **`274.5 RPM`** (**`-52.2%`**), overshoot **`+272.2 RPM`** (**`-51.4%`**), recovery **`60 ms`** | **PASS** |
| **TC4** | SVPWM Overmodulation Region 2 (`mod_max <= 1.05`) + FW | On real low-`Ls` (`14 µH`) A2212 (`0` faults, 125 ms cycle-avg power):<br>• `mod=0.90, FW=0A`: `9,300.9 RPM` (`17.89 W`)<br>• `mod=1.04, FW=0A`: **`9,856.4 RPM (+5.97%)`** at **`23.14 W`** (beats `mod=0.90 + FW=2.5A` `9,655.0 RPM @ 27.80 W` with **`-16.8%`** electrical power!)<br>• `mod=1.04 + FW=2.5A`: **`10,268.3 RPM (+10.40%)`** (`37.72 W`), `0` observer faults<br>• `16 kHz` Scope in `mod=1.04`: **`THD = 20.60%`** (`H5 = 20.5%`, still cleaner than 6-Step `31.08%`) | **PASS** |
| **TC5** | Hybrid Observer (`ESC_FOC_SENSOR_HYBRID = 4`) | Parallel Ortega + SMO with slew-limited circular blend `1400–2200 RPM` across `600..4200 RPM` sweep:<br>• `Ortega`: steady `MAE = 10.36 RPM`, avg phase err `2.77°`, blend max `3.97°`<br>• `SMO`: steady `MAE = 10.16 RPM`, avg phase err `3.12°`, blend max `4.09°`<br>• `Hybrid`: steady **`MAE = 10.18 RPM`**, avg phase err **`2.81°`**, blend max **`4.00°`** (zero phase discontinuity, `0` faults) | **PASS** |

---

## Visual Evidence (`plots/`)

1. [01_scope_16khz_waveforms_and_fft_thd.png](plots/01_scope_16khz_waveforms_and_fft_thd.png) — 3-phase `16 kHz` THETA0 capture, Hann FFT spectrum & THD vs 6-Step, `Id/Iq/θe`, and `8 kHz` STEP transient.
2. [02_dob_load_step_and_nvm_audit.png](plots/02_dob_load_step_and_nvm_audit.png) — DOB `0 / 15 / 30 Hz` load-step & unload rejection, disturbance current estimation ($\hat{I}_{q,\text{load}}$ vs true load), and TC2 Sector-5 NVM scorecard.
3. [03_overmodulation_ceiling_and_thd.png](plots/03_overmodulation_ceiling_and_thd.png) — Overmodulation `0.90 → 1.04` speed ceiling (`FW = 0 / 2.5 A`), electrical power comparison, `16 kHz` overmodulated waveform, and THD trade-off.
4. [04_hybrid_observer_blend_sweep.png](plots/04_hybrid_observer_blend_sweep.png) — Hybrid vs Ortega vs SMO across `600..4200 RPM`, electrical phase error, and continuous circular blend weight.

---

## Raw Data & Reproducibility

- Benchmark C99 source: `scripts/v34_stage1_bench.c`
- Plot & FFT analyzer: `scripts/plot_v34_stage1.py`
- Structured summary: `verification_summary.json`
- Raw CSVs (`raw/`):
  - `tc1_scope_3000rpm.csv`, `tc1_scope_step_transient.csv`
  - `tc2_nvm_audit.csv`
  - `tc3_dob_load_step_ab.csv`
  - `tc4_overmodulation_ab.csv`, `tc4_scope_ovm_104.csv`
  - `tc5_hybrid_observer_sweep.csv`

> **Epistemic Note:** All numbers above come from compiling and executing the exact production C99 `v3.4.0` core against a plant parameterized from `2026-12-07` live `COM23` measurements. Live physical confirmation on STM32F401 (`COM23`) — including capturing real `16 kHz` hardware phase currents to inspect the `v3.3` Ortega `Vd ≈ +480 mV` (`~10°`) phase offset and testing physical Sector-5 flash persistence across power cycle — is scheduled for **Stage 2** right after flashing `esc_foc_f401_zephyr.hex`.
