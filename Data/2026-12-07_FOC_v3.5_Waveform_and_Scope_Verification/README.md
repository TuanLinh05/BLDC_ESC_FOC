# FOC v3.5.0 Verification — Zero-Stutter Hardware Scope, Coherent SNR & Harmonic Suppression

> **Epistemic Scope Note:** All numerical benchmarks below come from **compiled production C99 firmware** (`esc_foc_ctrl.c`, `esc_foc_scope.c`, `esc_foc_observer.c`, `esc_foc_smo.c`) running in closed-loop SIL against the **real 2026-12-07 COM23 A2212 hardware model** (`Rs = 115 mOhm`, `Ls = 14 uH`, `psi_f = 895.1 uWb`, `DT = 20‰`, `V_bus = 12.009 V`, `32–35 mA` INA240 RMS noise, `20.15 mA/LSB` 12-bit ADC quantization, 1-tick TIM1 preload lag). Live STM32F401CCU6 hardware behavior (real DWT ISR `us`, real ADC valley noise, real zero-stutter USB capture) remains to be verified once the board is reconnected to COM.

## Summary of Results (4/4 Test Cases PASS)

| Test Case | Metric | Baseline (`v3.4.0`) | Improved (`v3.5.0`) | Delta |
|---|---|---:|---:|---:|
| **TC1** (3000 RPM Loaded THD) | 5th+7th THD (Scope FFT) | `14.79%` (H5 `13.6%`, H7 `5.9%`) | **`3.36%`** (H5 `2.8%`, H7 `1.8%`) | **`-77.3%`** (`4.4×` cleaner) |
| **TC2** (2000 RPM No-Load SNR) | Scope `Iu` Uncorrelated Noise / SNR | `37.0 mA` / `19.7 dB` (`avg=1×`) | **`12.8 mA` / `28.7 dB`** (`avg=8×`) | **`+9.0 dB`** (`2.9×` quieter) |
| **TC3** (Capture Stutter Model) | Momentary Speed Dip on 3-Tick Stall | `-85.0 RPM` + `±420 mA` edge spikes | **`0` stutter** (`6.4 RPM` steady span) | Hardware `TIM1→TIM2→ADC1` + `OTG_FS` prio 5 |
| **TC4** (Full Envelope) | 600..10,262 RPM CW/CCW + OVM + FW | N/A | **6/6 PASS, 0 faults** (`608.5` .. `10261.9 RPM`) | Zero regression on Hybrid & Overmodulation |

## Plots
- `plots/01_thd_ab_v34_vs_v35_3000rpm.png`
- `plots/02_noload_coherent_avg_snr.png`
- `plots/03_hw_trigger_vs_usb_stutter.png`
- `plots/04_v35_full_envelope_stability.png`
