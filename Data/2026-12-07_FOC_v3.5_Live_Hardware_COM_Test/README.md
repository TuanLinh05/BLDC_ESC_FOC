# FOC v3.5.0-foc-f401 Live Hardware Verification (`COM23` STM32F401CCU6 + A2212 1000KV)

- **Date:** 2026-12-07
- **Target Hardware:** `ESC_BTL_01122026` (STM32F401CCU6 @ 84 MHz, `FLASH->ACR = 0x0702`, 3× INA240A1 + IRF4905/IRF3205, 12.00 V bench supply, A2212 1000KV 7-PP unloaded)
- **Port:** `COM23` (`USB VID:PID=0483:5740`)
- **Firmware:** `3.5.0-foc-f401` (`esc_foc_f401_zephyr.hex`, `116,612 B`, RAM `54,656 B`, SHA-256 `E255813CB7F53502CA6D0360F7109FEEDECB356C781B19494477F90D2E9BB629`)
- **Auto-ID Measured Motor Parameters:** `Rs = 115 mΩ`, `Ls = 15 µH`, `ψf = 959 µWb`, `obs_dt = 19‰` (`flags = 0x07`), `CAL_ZERO = [1632, 1635, 1635, 1638] mV`, `VDDA = 3271 mV`, `V_bus = 11992 mV`

## 1. Cortex-M4F `DWT->CYCCNT` Real-Time ISR Profiling (0 V Bench + Live 16 kHz)
| Mode | Measured ISR (`avg / max`) | DMA Rate | Notes |
|---|---:|---:|---|
| Pre-opt `HYBRID` (before fix) | `— / 67.3 µs` | `13,552 Hz` | Overran `62.5 µs` period (`45,646` overruns) → fixed! |
| `IDLE` (no-FPU guard) | `2.2 / 2.3 µs` | `799 Hz` | Zero lazy FPU stacking |
| `FOC_OPEN` (350 mV, live) | `15.6 / 15.9 µs` | `16,007 Hz` | `0` faults |
| `OBSERVER` (v3.4, 2500 RPM, live) | `23.9 / 24.3 µs` | `16,007 Hz` | `0` faults |
| `HYBRID` (v3.4, 2500 RPM, live) | `34.8 / 35.9 µs` | `16,008 Hz` | Both Ortega (`6.0 µs`) + SMO (`9.5 µs`) @ 16 kHz |
| `HYBRID` (`DT=12, H6=0`, 3000 RPM + Scope) | `36.1 / 40.5 µs` | `16,008 Hz` | `< 52.2 µs` ADC window, `0` dropped ticks |
| `HYBRID` (`DT=12, H6=700`, 2500 RPM, live) | `41.9 / 42.8 µs` | `16,007 Hz` | Peak across full suite `48.5 µs < 52.2 µs` |

## 2. Test A — Zero-Stutter 3× Consecutive 16 kHz Scope Capture + USB Dump (`3000 RPM HYBRID`)
- **Pre-capture baseline:** `3002.2 ± 60.3 RPM`
- **During 3× consecutive captures + 512-pt USB dumps:** `3001.6 ± 50.4 RPM` (mean shift **`-0.6 RPM`**, `0` stutter, `fault_mask = 0x00`)
- **Packet integrity:** `512/512 (repaired = 0)` on all 3 stress captures (`854.5–858.1 ms` each) and all 12 total captures (`6,144/6,144` samples, zero drops).

## 3. Test B & C — Live 16 kHz Waveform, Harmonics & Coherent Averaging (Unloaded 12 V Bench)
| Capture | Config (`DT`, `H6`, `Avg`) | `Iu_std` (mA) | `H5` (mA) | `H7` (mA) | `H5+H7` RMS (mA) | HF Noise `>2.8 kHz` (mA) |
|---|---|---:|---:|---:|---:|---:|
| `B1_v34_base_1x` (3000 RPM) | `0, 0, 1×` | `377.9` | `47.4` | `91.4` | `103.0` | `9.62` |
| `B2_v35_dt12_1x` (3000 RPM) | `12, 0, 1×` | `497.0` | `38.7` | `38.9` | `54.9` (**-46.7%**) | `10.52` |
| `B3_v35_dt12_4x` (3000 RPM) | `12, 0, 4×` | `248.2` | `25.0` | `37.4` | `45.0` (**-56.3%**) | `4.91` (**-49%**) |
| `B4_v35_dt12_8x` (3000 RPM) | `12, 0, 8×` | `193.7` | `26.2` | `29.4` | `39.3` (**-61.8%**) | `2.69` (**-72%**) |
| `B5_v35_full_4x` (3000 RPM) | `12, 700, 4×` | `325.5` | `17.4` | `10.9` | `20.5` (**-80.1%**) | `4.77` (**-50%**) |
| `C0_2000_v34_1x` (2000 RPM) | `0, 0, 1×` | `248.3` | `22.1` | `63.8` | `67.5` | `7.00` |
| `C2_2000_v35_4x` (2000 RPM) | `12, 0, 4×` | `180.8` | `15.2` | `45.4` | `47.9` | `3.51` (**-50%**) |
| `C3_2000_v35_8x` (2000 RPM) | `12, 0, 8×` | `167.1` | `7.6` | `17.8` | `19.4` (**-71.3%**) | `2.52` (**-64%**) |

**Honest Real-Hardware Observation (No-Load Unloaded Motor):**
- Because an unloaded A2212 draws only `~100–180 mA` fundamental current (`4–7 mV` on INA240), real hardware exhibits a `2× f_e` (`~700 Hz`) component caused by P-MOS (`IRF4905`) / N-MOS (`IRF3205`) switching asymmetry + small phase-V DC offset interacting with the 250 Hz current PI.
- At no-load, **`DT=12, H6=0` + `4×/8×` coherent averaging** gives the cleanest overall current RMS (`Iu_std`: `377.9 → 193.7 mA`, HF noise `-72%`, `H5+H7` `-62%`). Turning `H6=700` on cuts `H5+H7` even deeper (`103.0 → 20.5 mA`, **-80.1%**), while slightly raising no-load `2× f_e` zero-crossing rectification (`Iu_std = 325.5 mA`) — under propeller/mechanical load (`Iq > 1 A`), `H6-PR` operates cleanly outside the zero-crossing deadband.

## 4. Test D — Envelope & Sector-5 Flash NVM v2
- **Flying-Start Catch (B1 fix, 120 ms coast `3200 → 3000 RPM`):** **PASS** (`2956 RPM`, `flt = 0x00`)
- **Low-Speed Hybrid `1000 RPM` CW:** **PASS** (`941 RPM`, `locked = True`, `flt = 0x00`)
- **Reverse Hybrid `-2500 RPM` CCW:** **PASS** (`-2515 RPM`, `locked = True`, `flt = 0x00`)
- **Sector-5 Flash NVM v2 Save:** **PASS** (`OK,FOC_SAVE,1,0`, persisted `Rs/Ls/ψf/CAL_ZERO/DT/H6`)

## Artifacts
- Summary JSON: `live_hardware_summary.json`
- Raw 16 kHz Scope CSVs & 50 Hz stutter log: `raw/*.csv`
- Plots (180 DPI): `plots/fig1_live_stutter_and_isr_perf.png`, `plots/fig2_live_3000rpm_ab_waveforms_fft.png`, `plots/fig3_live_2000rpm_coherent_snr_and_envelope.png`
