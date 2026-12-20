# BLDC ESC FOC - STM32F401CCU6 (Zephyr RTOS 3.7.0)

[English Documentation](#english-documentation) | [Tài liệu Tiếng Việt](#tai-lieu-tieng-viet)

---

<a id="english-documentation"></a>

# English Documentation

## Project Overview

This repository presents a complete end-to-end engineering platform for designing, fabricating, controlling, and benchmarking a **3-phase Brushless DC (BLDC) Electronic Speed Controller (ESC)** built around the **STM32F401CCU6 (WeAct Black Pill)** running **Zephyr RTOS 3.7.0**. The platform spans the full hardware-to-software vertical stack:

- **Custom 3-Phase Inverter Hardware (`ESC_BTL_01122026` & `DriverFET_04122026`):** Altium Designer schematics, DIY etched PCB layouts with DelphiScript auto-layout/auto-routing scripts, complementary `IRF4905 / IRF3205` MOSFET half-bridges driven by `TC4428ACOA`, four `INA240A1DR` bidirectional current sense amplifiers (`2 mOhm` shunts, `40 mV/A`), `LM339DR` Back-EMF zero-crossing comparators, and a dedicated `I2C1` header for the 14-bit **MT6701** magnetic encoder.
- **3-Stage Zephyr RTOS 3.7.0 Firmware Progression:**
  1. `esc_bringup_zephyr_f401` (`v1.0.0-zephyr-f401`): Safe step-by-step hardware bring-up and electrical fault verification.
  2. `esc_sensorless_zephyr_f401` (`v2.5.0-sensorless-f401`): Ultrasonic `20 kHz` Sensorless 6-Step Back-EMF control with microsecond `TIM2` commutation and IMC-tuned Speed PI.
  3. `esc_foc_zephyr_f401` (`v3.9.1-foc-f401`): Full `16 kHz` single-precision FPU Field-Oriented Control (SVPWM), multi-observer sensorless estimation (Ortega Flux Observer, Sliding-Mode Observer, Hybrid), sensored 14-bit MT6701 multi-turn position control, 256-bin self-learning Anti-Cogging LUT, built-in Classic Voltage-Mode Six-Step benchmark mode, `16 kHz` hardware-triggered oscilloscope, append-only CRC-32 Flash Sector 5 NVM, and 3-voice polyphonic motor startup chime.
- **Dual Host Desktop GUIs:**
  1. `EscDemoStudio` (`Tools/esc_gui_demo`, .NET 10 + Avalonia UI + Skia): Modern Swiss Cool Slate desktop suite supporting 100% of `v3.9.1` FOC, 360° interactive CCW compass, trajectory A/B benchmarking, Anti-Cogging harmonic analysis, `16 kHz` Scope & FFT, Chime, Flash NVM, and full physics `MOCK_SIM`.
  2. `esc_debug_gui` (`Tools/esc_debug_gui`, Python PyQt6 + `pyqtgraph`): Stage-by-stage engineering bring-up, sensorless/FOC diagnostics, raw ASCII+CRC8 console, CSV logging, and cross-language C99-verified simulator.
- **3D-Printed Dual-Tier Test Stand & 360° Angle Measurement Rig (`3D_Print/ESC_A2212_MT6701_Stand`):** Zero-support Bambu Lab A1 PETG/PLA fixture engineered for EMI separation (`>81 mm` vertical clearance and `>160 mm` power/signal cable routing isolation), `1.10 mm` precision MT6701 magnetic air gap, and a dynamically balanced 360° shaft pointer + graduated scale ring.
- **13 Real-Hardware Experimental Benchmark Suites (`Data/`):** Reproducible Python scripts, raw CSV waveforms (`20 Hz` to `16 kHz`), JSON summaries, and publication-grade plots documenting every real hardware failure diagnosed, fixed, and verified on an **A2212 1000KV (12N14P, 7 pole pairs)** motor.

### Live Hardware Demo & System Showcase

| Full Assembled 2-Tier Test Rig (Front View) | Live Closed-Loop FOC 360° Position Demo (Real Hardware) |
|---|---|
| ![Assembled 2-Tier ESC FOC Rig](Media/1796993192900_130933701023947942_7836782918310338998_dd43015af41ab2b7dd1e47f89e36a75b.jpg) | ![Live Hardware FOC 360 Position Demo GIF](Media/demo_foc_position_360.gif) |

- **Full Hardware Demo Video (with Audio - 3-Voice Polyphonic Motor Startup Chime + Position Demo):** [Watch or Download MP4 Demo Video](Media/1796717532027_130933701023947942_g1332091367044801035.mp4)
- **What the live video demonstrates on real hardware (`ESC_BTL_01122026` + A2212 1000KV + MT6701):**
  - `0:03 - 0:06`: 3-voice polyphonic Mario startup melody played directly through the stator windings (`ESC_FOC_CHIME`) while holding the rotor stationary.
  - `0:09 - 0:18`: Fast closed-loop FOC position moves (`90° -> 0° -> 90° -> 180° -> 0°`) locking cleanly onto the 3D-printed 360° scale.
  - `0:20 - 0:35`: Consecutive `15°` incremental steps (`0° -> 15° -> 30° -> 45° -> 60° -> 75° -> 90° -> 0°`) confirming zero cogging snap-through across 12N14P stator slots.
  - `0:39 - 0:42`: Full 10-revolution multi-turn command (`3600°`) returning accurately back to `0°`.

---

## 1. System Architecture Overview

The system separates high-current power switching, low-noise analog/magnetic sensing, deterministic hard-real-time Cortex-M4F control, and desktop visualization/analysis into four decoupled layers.

```mermaid
flowchart TB
    subgraph HOST["Host PC Layer (Windows / Linux)"]
        GUI1["EscDemoStudio (.NET 10 Avalonia + Skia)"]
        GUI2["esc_debug_gui (Python PyQt6 + pyqtgraph)"]
        BENCH["Python Benchmark & Analysis Suite (Data/)"]
    end

    subgraph MCU["STM32F401CCU6 - Zephyr RTOS 3.7.0 (84 MHz Cortex-M4F)"]
        USB["usb_rx Thread (prio 4) - USB-C CDC ACM + CRC8 + Zero-Latency STOP"]
        TELEM["telem_led Thread (prio 6) - Lock-Free Scope Dump + TEL/FOC/TRJ + PC13"]
        CTRL["esc_ctrl Thread (prio 2) - 2 kHz MT6701 Poll + 200 Hz Safety/Speed/IWDG"]
        ISR["DMA2_Stream0 ISR (prio 0, 16 kHz) - Clarke/Park/FOC/Pos/6-Step/SVPWM"]
        TRIG["HW Trigger Chain - TIM1 OC4REF -> TIM2 One-Pulse -> ADC1 8-Rank DMA"]
        NVM["Flash Sector 5 NVM (0x08020000, 128 KB Append-Only CRC-32)"]
    end

    subgraph HW["Custom ESC Hardware (ESC_BTL_01122026 - 150 x 200 mm)"]
        DRV["3x TC4428ACOA Gate Drivers + 10 Ohm / SS34"]
        INV["3-Phase Inverter - 3x IRF4905 (P-HS) + 3x IRF3205 (N-LS)"]
        SENS["4x INA240A1DR (2 mOhm, 40 mV/A) + 10k/2.4k Dividers + LM339 ZCD"]
        PWR["12V DC Input + 20A Fuse + 3x 1000 uF Bus + Dual SS34 + L78M05CDT 5V"]
    end

    subgraph MECH["3D-Printed Dual-Tier Stand + Actuation"]
        MOTOR["BLDC Motor - A2212 1000KV (12N14P, 7 PP) or EMAX BL2826/06"]
        ENC["MT6701 14-Bit Magnetic Encoder (I2C1 400 kHz, 1.10 mm Air Gap)"]
        DIAL["360 deg Graduated Ring + Dynamically Balanced Shaft Pointer"]
    end

    GUI1 <-->|"USB-C CDC ACM (*CRC8)"| USB
    GUI2 <-->|"USB-C CDC ACM (*CRC8)"| USB
    BENCH <-->|"USB-C CDC ACM (*CRC8)"| USB
    USB --> CTRL
    CTRL --> TELEM
    CTRL <--> NVM
    TRIG --> ISR
    ISR -->|"TIM1 16 kHz SVPWM (1202 ns DT)"| DRV
    DRV --> INV
    PWR --> INV
    INV --> MOTOR
    MOTOR --> DIAL
    MOTOR -.->|"Diametric Magnet"| ENC
    ENC -->|"I2C1 PB6/PB7"| CTRL
    INV --> SENS
    SENS -->|"PA0..PA7 + PB1/PB8/PB9"| TRIG
```

### Key System Specifications

| Subsystem | Specification |
|---|---|
| **Microcontroller** | STM32F401CCU6 (WeAct Black Pill, ARM Cortex-M4F @ `84 MHz`, `256 KB` Flash = `128 KB` code + `128 KB` Sector 5 NVM, `64 KB` SRAM) |
| **RTOS** | Zephyr RTOS `3.7.0` (3 application threads + `0 ns`-jitter hardware-triggered `16 kHz` DMA ISR, `8000 ms` `IWDG`) |
| **Power Supply** | `12 V` nominal DC bus (`9.0 - 15.5 V` operational window, `18 V` hard ISR OVP cutoff), `20 A` fuse, `3x 1000 uF` bulk capacitors, isolated `L78M05CDT` `5 V` rail |
| **3-Phase Inverter** | `3x IRF4905` (P-ch high-side) + `3x IRF3205` (N-ch low-side) in TO-220, driven by `3x TC4428ACOA` (`10 Ohm` + `SS34` fast turn-off) |
| **PWM & Dead-Time** | `16.000 kHz` Center-Aligned SVPWM (`ARR = 2625`, `62.5 us` period) with `1202 ns` hardware BDTR dead-time (verified clean down to `800 ns` post-mod) |
| **Current Sensing** | `4x INA240A1DR` (`20 V/V` gain) + `4x 2 mOhm` shunts (`3` inline phase shunts `I_U/I_V/I_W` + `1` bus shunt `I_Total`) = `40 mV/A` centered at `VDDA/2` |
| **Voltage & BEMF Sensing** | `4x 10k / 2.4k` dividers (`U_12V`, `U_U`, `U_V`, `U_W`) + `LM339DR` quad comparator with `3x 10k` star virtual neutral (`PB1/PB8/PB9`) |
| **Magnetic Position Sensor** | `MT6701` 14-bit magnetic encoder (`0.022°` resolution) on `I2C1` (`PB6/PB7`, `400 kHz`), polled at `2 kHz` with `320 rad/s` Mechanical PLL + `16 kHz` extrapolator |
| **Host Interface** | Native USB Type-C CDC ACM (`PA11/PA12`), ASCII `*CRC8` protocol + bare `STOP` zero-latency E-STOP bypass (all physical UARTs disabled) |
| **Primary Test Motor** | A2212/13T `1000 KV` outrunner (`12N14P`, `7` pole pairs, measured `Rs = 115 - 124 mOhm`, `Ls = 15 uH`, `psi_f = 915 - 959 uWb`) |
| **Secondary Test Motor** | EMAX `BL2826/06` outrunner (mounted alongside on stand for higher-power comparison) |

### Repository Structure

| Directory | Contents & Role |
|---|---|
| [`Hardware/`](Hardware/) | Altium Designer projects for the main ESC board (`ESC_BTL_01122026`, schematic, PCB, PDF, BOM, netlist, DRC, DelphiScript auto-layout/auto-route scripts) and the standalone half-bridge driver board (`DriverFET_04122026`). |
| [`Firmware/`](Firmware/) | Three Zephyr RTOS `3.7.0` firmwares for STM32F401CCU6 with pure-C99 host TDD/SIL tests and pre-built Intel HEX outputs:<br>- [`esc_bringup_zephyr_f401`](Firmware/esc_bringup_zephyr_f401/) (`v1.0.0-zephyr-f401`): 4-stage hardware validation<br>- [`esc_sensorless_zephyr_f401`](Firmware/esc_sensorless_zephyr_f401/) (`v2.5.0-sensorless-f401`): `20 kHz` Sensorless 6-Step BEMF<br>- [`esc_foc_zephyr_f401`](Firmware/esc_foc_zephyr_f401/) (`v3.9.1-foc-f401`): `16 kHz` FOC, multi-turn Position, Anti-Cogging, Classic 6-Step, Scope, NVM, Chime |
| [`Tools/`](Tools/) | Host PC applications and automated test suites:<br>- [`esc_gui_demo/`](Tools/esc_gui_demo/): **BLDC ESC Demo Studio** (.NET 10 Avalonia UI + Skia + 28 xUnit/Headless UI tests)<br>- [`esc_debug_gui/`](Tools/esc_debug_gui/): **Hardware Bring-Up & Debug GUI** (Python PyQt6 + `pyqtgraph` + 20 pytest & cross-language C99 tests) |
| [`3D_Print/ESC_A2212_MT6701_Stand/`](3D_Print/ESC_A2212_MT6701_Stand/) | CadQuery parametric CAD scripts, STL/STEP exports, 3 ready-to-print Bambu Lab A1 `.3mf` plates (0 g support), assembly guide, and verification reports for the 2-tier stand + 360° angle dial. |
| [`Data/`](Data/) | 13 chronological real-hardware and SIL verification campaigns (from `2026-12-06` Sensorless `v2.4` through `2026-12-08` FOC `v3.9.1` vs Classic Six-Step), including raw CSV logs, JSON summaries, Python plotting scripts, and 60+ plots. |
| [`Media/`](Media/) | Real hardware photographs (top/bottom PCB, 2-tier rig, 0°/270° position holds, A2212 & EMAX motors), live demo MP4 video + GIF preview, rendered schematic PNG, and GUI screenshots (`Media/gui/`). |

---

## 2. Hardware Design (`ESC_BTL_01122026` & `DriverFET_04122026`)

The main controller PCB (`ESC_BTL_01122026`, `150 x 200 x 1.6 mm`) was designed in Altium Designer specifically for DIY fabrication and direct oscilloscope/probe accessibility, with power tracks heavily reinforced with solder and an automated DelphiScript placement/routing workflow (`Hardware/ESC_BTL_01122026/AutoLayout_Script/`). A companion single-phase gate-driver evaluation board (`Hardware/DriverFET_04122026/`) was built first to validate `TC4428A` + `IRF4905/IRF3205` switching edges and dead-time behavior prior to integrating all three phases.

### Circuit Architecture Breakdown

1. **Power Entry & Brownout-Immune Logic Rail:**
   - `12V` DC enters via terminal `P1` (`TE 282837-2`) through a `20 A` fuse (`F1`) and the bus shunt `R30` (`2 mOhm`) into three `1000 uF` bulk electrolytic capacitors (`C24`, `C25`, `C26`) forming `12V_MBUS`.
   - Logic power branches off `12V_MBUS` through dual `SS34` Schottky isolation diodes (`D7`, `D8`) into a dedicated `1000 uF` hold-up capacitor (`C27`) feeding an `L78M05CDT` `5 V` regulator (`U8`), preventing transient motor current dips from resetting the STM32F401 MCU.
   - Power ground (`MGND`) and analog/logic ground (`GND`) meet at a single star-ground `0 Ohm` bridge (`R35`).
2. **3-Phase Complementary Half-Bridge & Gate Drive:**
   - Each phase pairs an `IRF4905` high-side P-channel MOSFET (`Q1`, `Q3`, `Q5`) with an `IRF3205` low-side N-channel MOSFET (`Q2`, `Q4`, `Q6`).
   - Three `TC4428ACOA` dual `1.5 A` gate drivers (`U2`, `U5`, `U7`) use the inverting channel (`IN_A -> OUT_A`) for the high-side P-FET and the non-inverting channel (`IN_B -> OUT_B`) for the low-side N-FET, making all six STM32 `TIM1` PWM pins **Active-HIGH** with `10k` pull-down resistors (`R6`, `R7`, `R15`, `R16`, `R23`, `R24`) ensuring all 6 MOSFETs remain safely OFF during MCU reset.
   - Each gate includes a `10 Ohm` series turn-on resistor (`R2`, `R5`, `R11`, `R14`, `R20`, `R22`) bypassed by an `SS34` Schottky diode (`D1 - D6`) for fast turn-off, plus `10k` gate-to-source fail-safe resistors (`R1`, `R10`, `R19` to `12V_MBUS` and `R8`, `R17`, `R25` to `MGND`).
3. **Inline 3-Phase + Bus Current Sensing (`4x INA240A1DR`):**
   - Inline phase shunts `R4`, `R13`, `R21` (`2 mOhm` each) sit directly between each MOSFET half-bridge midpoint and the 3-phase motor output (`J2`), enabling continuous true phase-current reconstruction throughout the entire SVPWM cycle.
   - Four `INA240A1DR` PWM-rejection current-sense amplifiers (`U1`, `U3`, `U4`, `U6`, gain `20 V/V`, `REF1 = 3V3`, `REF2 = GND` for `V_ref = VDDA / 2`) yield `40 mV/A` sensitivity (`~+-41 A` bidirectional range), filtered by `100 Ohm / 10 nF` RC networks (`f_c ~ 159 kHz`) into `PA0 - PA3`.
   - Verified schematic polarity: `I_Total` (`U6`) is `+40 mV/A` (positive flowing into bus), whereas inline phase amplifiers `I_U / I_V / I_W` (`U1`, `U3`, `U4`) are wired `-40 mV/A` (voltage drops as current flows out into the motor), compensated deterministically in firmware.
4. **Voltage Dividers, Virtual Neutral & Back-EMF ZCD (`LM339DR`):**
   - `10k / 2.4k` resistor dividers with `10 nF` / `100 nF` capacitors scale `12V_MBUS` (`PA4`, exact factor `124 / 24 = 5.1667`) and phase terminal voltages `MOTOR_U/V/W` (`PA5 - PA7`).
   - Three `10k` star resistors (`R39`, `R40`, `R41`) form a virtual neutral point connected to the inverting inputs of quad comparator `U9` (`LM339DR`, open-collector outputs pulled up via `4.7k` `R36 - R38` to `3V3`), feeding `ZCD_U/V/W` on `PB1`, `PB8`, `PB9`. Because `R39 - R41` load the phase dividers in parallel, the AC differential phase-voltage scale for passive flying-start BEMF sensing is analytically `148 / 24 = 6.1667`.
5. **Magnetic Encoder Interface (`J1`) & Hardware Protection Mod (`2026-12-07`):**
   - Header `J1` exposes `I2C1` (`PB6 = SCL`, `PB7 = SDA`, `GND`, `3V3`) directly for the **MT6701** 14-bit magnetic encoder without conflicting with `LM339` ZCD pins (`PB1`, `PB8`, `PB9`).
   - During live bench testing, Phase W exhibited an `~18 cm` U-shaped `MGND` return path that induced ground bounce and shoot-through below `2600 ns` dead-time. Adding a short `~2 cm` direct `MGND` jumper (`U7.3 / C13-C14` to `Q6.3`) plus a local bus decoupling capacitor across `Q5.3 - Q6.3` eliminated 100% of cross-conduction spikes down to `800 ns` dead-time (see Section 6, Problem 1).

### Verified Pinout (`ESC_BTL_01122026.NET`)

| Function | STM32F401 Pin | Peripheral / Signal | Hardware Connection |
|---|---|---|---|
| **High-Side PWM (U, V, W)** | `PA8`, `PA9`, `PA10` | `TIM1_CH1/2/3` (AF1, Active-HIGH) | `U2.2`, `U5.2`, `U7.2` (`TC4428A` inverting -> `IRF4905`) |
| **Low-Side PWM (U, V, W)** | `PB13`, `PB14`, `PB15` | `TIM1_CH1N/2N/3N` (AF1, Active-HIGH) | `U2.4`, `U5.4`, `U7.4` (`TC4428A` non-inv -> `IRF3205`) |
| **Inline & Bus Currents** | `PA0`, `PA1`, `PA2`, `PA3` | `ADC1_IN0..IN3` (`15 cycles`) | `U1`, `U3`, `U4`, `U6` (`INA240A1DR`, `40 mV/A`, `PA0` shares Black Pill `KEY`) |
| **Bus & Phase Voltages** | `PA4`, `PA5`, `PA6`, `PA7` | `ADC1_IN4..IN7` (`15 cycles`) | `10k / 2.4k` dividers for `U_12V`, `U_U`, `U_V`, `U_W` |
| **Back-EMF ZCD Outputs** | `PB1`, `PB8`, `PB9` | GPIO Digital Input | `U9` (`LM339DR`) `ZCD_U`, `ZCD_V`, `ZCD_W` (`4.7k` pull-up to `3V3`) |
| **MT6701 Magnetic Encoder** | `PB6`, `PB7` | `I2C1_SCL`, `I2C1_SDA` (AF4, `400 kHz`) | Header `J1` (`J1.1=SCL`, `J1.2=SDA`, `J1.3=GND`, `J1.4=3V3`) |
| **Host USB Communication** | `PA11`, `PA12` | `USB_OTG_FS` (`DM`, `DP`) | Native USB-C CDC ACM (all physical UARTs disabled) |
| **Status Indicator LED** | `PC13` | GPIO Output (Active-LOW) | Onboard WeAct Black Pill status LED |

### Schematic, PCB Layout & Physical Hardware Gallery

![ESC_BTL_01122026 Full Schematic](Media/hardware_schematic_esc_btl_01122026.png)

| Altium Auto-Routed PCB View (`ESC_BTL_01122026`) | Proportional 2-Layer Bottom Trace Refinement |
|---|---|
| ![ESC Auto-Routed Layout Preview](Hardware/ESC_BTL_01122026/AutoLayout_Script/routed_preview.png) | ![Bottom Layer Routing Comparison](Hardware/ESC_BTL_01122026/AutoLayout_Script/Bottom_2Layer_Pro_Preview.png) |

| Physical PCB Bottom View (STM32F401, 6x TO-220 MOSFETs, 4x Shunts) | Assembled 2-Tier Hardware Overview (Top-Down) |
|---|---|
| ![Physical PCB Bottom Side](Media/1796993192976_130933701023947942_7836782918310338998_457ac1d212e96ed14d8dfe761c2361fb.jpg) | ![Assembled Rig Top-Down Overview](Media/1796993193065_130933701023947942_7836782918310338998_4a3881ba67d6e13310dc3968168486c7.jpg) |

| Primary Test Motor - A2212/13T 1000KV (12N14P, 7 PP) | Secondary Motor Comparison - EMAX BL2826/06 & A2212 |
|---|---|
| ![A2212 1000KV Motor](Media/1796571627675_130933701023947942_7836782918310338998_2f231abd05f3e2c36ab873a01a24fdac.jpg) | ![EMAX BL2826 and A2212 on Stand](Media/1797047411493_130933701023947942_7836782918310338998_f17497ecbf5d70710d80a8ceb22fefb8.jpg) |

---

## 3. 3D-Printed Dual-Tier Test Stand & 360° Angle Rig

To run repeatable sensored FOC and position-control benchmarks without electromagnetic interference (EMI) corrupting the I2C bus or magnetic encoder, a modular screw-together test stand was designed parametrically in **CadQuery** (`3D_Print/ESC_A2212_MT6701_Stand/`) and verified with `0.00 mm³` BRep collision checks and `0 g` support slicing in Bambu Studio for the **Bambu Lab A1** (`0.4 mm` nozzle, PETG/PLA).

- **Lower Tier (ESC PCB Slide Rail, `150 x 200 x 1.6 mm`):** Elevates the ESC PCB `50.0 mm` above the benchtop so the bottom-mounted STM32F401 Black Pill, ST-Link SWD header, and USB-C cable stay unobstructed, while lowering the front `65 mm` rail wall to clear the 3 tall electrolytic bus capacitors and DC power cables.
- **Upper Tier (EMI Isolation & Precision MT6701 Air Gap):** Separates the A2212 motor + MT6701 sensor vertically by `81.4 mm` from the ESC PCB top (`90.7 mm` to the SOP-8 sensor die) and routes the 3-phase motor power wires down the right pillar (`+X`) and the MT6701 `I2C1` harness down the left pillar (`-X`, `>160 mm` separation). The nominal magnetic air gap between the rotor-mounted diametric magnet and the MT6701 IC is **`1.10 mm`** (inside the optimal `0.5 - 2.0 mm` window), with `+0.5 mm` and `+1.0 mm` calibration shims included.
- **360° Angle Measurement Kit (Plate 3):** A raised 360° graduated scale ring (`10°` minor ticks, `30°` major ticks, embossed `0 / 90 / 180 / 270` numerals in CCW order matching the GUI compass) paired with dynamically balanced `Ø3.17 mm` shaft pointers (`CoM < 0.004 mm` in 3 press-fit bore sizes: `3.22`, `3.30`, `3.38 mm`).

| CadQuery 4-View Assembly Render | Cross-Section Showing 1.10 mm MT6701 Air Gap | 360° Graduated Ring & Balanced Pointer CAD |
|---|---|---|
| ![CAD 4-View Assembly](3D_Print/ESC_A2212_MT6701_Stand/preview/01_Tong_The_Lap_Rap_4_Goc.png) | ![CAD MT6701 Cross Section](3D_Print/ESC_A2212_MT6701_Stand/preview/02_Mat_Cat_Cum_A2212_MT6701.png) | ![CAD 360 Angle Indicator](3D_Print/ESC_A2212_MT6701_Stand/preview/06_Bo_Kim_Va_Thuoc_Do_Goc_360.png) |

| Real Hardware Position Hold Verification - 0° Home | Real Hardware Position Hold Verification - 270° Target |
|---|---|
| ![Real 360 Dial at 0 deg](Media/1796714655241_130933701023947942_7836782918310338998_3858fb148157022fec9b9c5f77fca812.jpg) | ![Real 360 Dial at 270 deg](Media/1796714969284_130933701023947942_7836782918310338998_7e70d55563fcfbf78433c665d85c66ba.jpg) |

---

## 4. Firmware Architecture (3-Stage Zephyr RTOS 3.7.0 Suite)

All three firmware applications share a clean **3-layer separation** designed for host-side Test-Driven Development (TDD) and Software-in-the-Loop (SIL) verification:

- **`core/` (Pure Hardware-Independent C99):** Control algorithms, math LUTs, observers, scope capture buffer, NVM codec, safety state machine, and `*CRC8` ASCII protocol parser. Compiled directly on the PC with `-std=c99 -O2 -Wall -Wextra -Werror` against a continuous-time 3-phase PMSM plant simulator.
- **`drivers/` (STM32F401 LL/HAL + Zephyr Drivers):** `TIM1` center-aligned complementary PWM with hardware BDTR dead-time, `TIM1 OC4REF -> TIM2 One-Pulse -> ADC1 + DMA2_Stream0` hardware trigger chain, `I2C1` MT6701 driver with DWT cycle timestamping, Flash Sector 5 NVM writer, and native USB-C CDC ACM link.
- **`app/` & `src/main.c` (Zephyr RTOS Coordination):** Deterministic multi-threaded scheduling, `IWDG` hardware watchdog, lock-free scope streaming, and zero-latency emergency stop handling.

### Evolution Across the 3 Firmware Repositories

| Firmware Project | Version | Control Strategy | Key Capabilities |
|---|---|---|---|
| [`esc_bringup_zephyr_f401`](Firmware/esc_bringup_zephyr_f401/) | `1.0.0-zephyr-f401` | Hardware Bring-Up (Stages 1 - 4) | Read-only 8-ch ADC + `VREFINT` + `LM339` ZCD, `CAL_ZERO`, mutually-exclusive static single-FET & cross-phase pair testing, `TIM1` complementary PWM dead-time sweep, slow open-loop 6-step |
| [`esc_sensorless_zephyr_f401`](Firmware/esc_sensorless_zephyr_f401/) | `2.5.0-sensorless-f401` | `20 kHz` Sensorless 6-Step BEMF | Ultrasonic `20 kHz` `TIM1` PWM-ON ZCD sampling (`~75%` ON window), 32-bit `1 MHz` `TIM2` microsecond commutation (`ALIGN -> RAMP -> CLOSED`), `20%` flyback blanking, Lean V/f ramp + Phase-Pull Handover, IMC-tuned Speed PI (`Kp=28, Ki=145, Adv=10°`), 2-tier OCP & stall cutoff |
| [`esc_foc_zephyr_f401`](Firmware/esc_foc_zephyr_f401/) | `3.9.1-foc-f401` | `16 kHz` FOC + Multi-Turn Position + Classic 6-Step Benchmark | Full single-precision FPU FOC (`128,292 / 131,072 B` Flash), 4 angle estimators (`Ortega`, `SMO`, `Hybrid`, `MT6701`), `16 kHz` Position Control + Feed-Forward + 256-bin Anti-Cogging LUT, Classic Voltage-Mode Six-Step (`Pos P -> Speed PI -> Duty`), Auto-ID v2 (`Rs/Ls/psi_f/DT`), Passive Flying-Start, Bus-Pumping OVP, Overmodulation (`104%`) + Field Weakening, `16 kHz` Scope, Flash Sector 5 NVM, 3-voice Polyphonic Boot Chime |

### FOC `v3.9.1` Real-Time Execution & Timing Architecture

| Context / Thread | Rate & Priority | Execution Budget & Role |
|---|---|---|
| **HW Trigger Chain** (`TIM1_OC4REF -> TIM2_OPM -> ADC1`) | `16.000 kHz` (Hardware, `0 ns` jitter) | Fires an 8-rank `ADC1 + DMA2_Stream0` scan (`10.29 us` total) centered inside the quiet `(0,0,0)` zero-vector with zero `TIM1_CC` CPU interrupts in FOC mode. |
| **`DMA2_Stream0` ISR** (`on_foc_dma_isr_active`) | `16.000 kHz` (Zephyr prio `0`, above `OTG_FS` prio `5`) | Executes inside the `52.2 us` scan-to-scan window (`28.7 us` avg / `34.9 us` max in MT6701 Position mode, `27.7 - 38.9 us` across sensorless observers, `0` overruns). Performs instant `62.5 us` hard OCP/OVP cutoff (`>20 A` / `>18 V`), Clarke/Park, angle estimation or `16 kHz` MT6701 extrapolation, d-q current PI (`350 Hz` BW), dead-time/H6-PR compensation, SVPWM (`[5%, 95%]` / `104%` OVM) or Classic 6-Step commutation, and lock-free scope push. |
| **`esc_ctrl` Thread** | `2.000 kHz` (`500 us`) MT6701 poll / `200 Hz` (`5 ms`) safety & Speed PI (prio `2`) | Polls `MT6701` via `I2C1` (`400 kHz`) with `DWT->CYCCNT` age timestamping (`10 Hz` retry if absent), executes 2-tier continuous OCP/UVP/OVP/watchdog/stall state machine, runs outer Speed PI + DOB + trajectory generator (`200 Hz`), processes USB commands, and feeds `8000 ms` `IWDG`. |
| **`usb_rx` Thread** | Event-driven (prio `4`) | Verifies `*CRC8` ASCII frames and implements a **zero-latency bare `STOP` E-STOP bypass** that immediately drops `TIM1->BDTR.MOE` and forces all 6 gate pins LOW. |
| **`telem_led` Thread** | `20 - 50 Hz` (`STREAM,<ms>`) / `200 Hz` (`TRJ`) (prio `6`) | Emits `TEL`, `FOC`, and `TRJ` telemetry streams, executes `0 irq_lock()` backpressure-paced 512-sample Scope dumps (`CAP,...`), and drives `PC13` LED status patterns. |

### FOC `v3.9.1` Control & Estimation Pipeline

```mermaid
flowchart LR
    subgraph OUTER["Outer Motion Loops (200 Hz Traj / 16 kHz Pos)"]
        TRAJ["Trajectory Gen (Trap / Sin / Step)"]
        POS["16 kHz Position PID + Vel/Torque/Accel FF"]
        COG["256-Bin Self-Learning Anti-Cogging LUT"]
        SPD["Speed PI + Disturbance Observer (DOB 15 Hz) + Bus-Pumping Clamp"]
    end

    subgraph INNER["16 kHz Inner FOC Current Loop (Single-Precision FPU)"]
        CLARKE["3-Shunt Zero-Seq Clarke + Park"]
        PI_DQ["Decoupled d-q Current PI (350 Hz BW) + Field Weakening"]
        COMP["Ref-Current Dead-Time Comp + H6-PR Harmonic Filter"]
        INVPARK["Inverse Park + Delay Comp (1.0*we*Ts)"]
        SVPWM["7-Segment Min-Max SVPWM (Linear 90% / Hex OVM 104%)"]
    end

    subgraph SIXSTEP["Built-In Classic Voltage-Mode Six-Step (STEP6_TRAJ)"]
        S6CTRL["Pos P -> Speed PI -> Open-Current PWM Duty (No FF, No LUT)"]
        S6COMM["MT6701 120 deg 6-Sector Commutation (42 Steps/Rev)"]
    end

    subgraph ANGLE["Rotor Angle & Speed Estimation"]
        EST["Sensorless - Ortega / SMO / Hybrid + Angle PLL"]
        MT["Sensored - MT6701 2 kHz I2C1 + 320 rad/s Mech-PLL + 16 kHz Extrapolator"]
    end

    TRAJ --> POS
    POS -->|"FOC Mode"| PI_DQ
    COG -->|"Iq_cog(theta_m)"| PI_DQ
    SPD -->|"Iq_ref"| PI_DQ
    CLARKE --> PI_DQ
    PI_DQ --> COMP
    COMP --> INVPARK
    INVPARK --> SVPWM
    SVPWM -->|"TIM1 CCR1/2/3 (1202 ns DT)"| PLANT["3-Phase Inverter + A2212 Motor"]
    TRAJ -->|"6-Step Benchmark Mode"| S6CTRL
    S6CTRL --> S6COMM
    S6COMM --> PLANT
    PLANT -->|"Ia, Ib, Ic, Vbus"| CLARKE
    PLANT -->|"I_ab, V_ab"| EST
    PLANT -->|"14-Bit Angle"| MT
    EST --> CLARKE
    MT --> CLARKE
    MT --> POS
    MT --> S6COMM
```

### Firmware State Machine (`15` States) & Safety Matrix

- **FOC States (`esc_foc_state_t`):** `0: IDLE`, `1: OPEN_VQ`, `2: ALIGN`, `3: IF_RAMP`, `4: CLOSED_IQ`, `5: CLOSED_RPM`, `6: IDENT_RS` (2-point `Rs` + dead-time + `2 kHz` DFT `Ls`), `7: ALIGN_ENC` (MT6701 electrical zero & direction), `8: FLYING_START` (passive BEMF catch), `9: IDENT_FLUX` (dynamic `psi_f`), `10: CLOSED_POS` (multi-turn `16 kHz` position control), `11: ID_SQUARE` (`100 Hz` d-axis current step benchmark), `12: STEP6_POS` (Classic Voltage-Mode 6-Step trajectory), `13: CAL_COGGING` (2-pass CW+CCW `8.75 s` 256-bin LUT learning), `14: CHIME` (3-voice rotating-phasor polyphonic motor melody).
- **8-Bit Latched Fault Mask (`fault_mask`):**
  - `0x01 OCP_TOTAL` | `0x02 OCP_PHASE` (instant `62.5 us` cutoff at `>20 A` or `3 x 5 ms = 15 ms` debounced continuous OCP at `I_max = 10 A`)
  - `0x04 UVP` (`< 9.0 V`) | `0x08 OVP` (`> 15.5 V` debounced, `> 18.0 V` instant `62.5 us` ISR cutoff)
  - `0x10 WATCHDOG` (`600 ms` host heartbeat loss during active drive) | `0x20 SHOOT_THROUGH_REQ` (architectural interlock rejecting simultaneous HI+LO requests)
  - `0x40 SENSOR` (ADC/DMA hard overrun or live MT6701 I2C disconnect cuts inverter in `62.5 us`) | `0x80 STALL` (observer unlock or rotor stall)

### USB-C CDC ACM Protocol Summary (`*CRC8`)

All commands use ASCII payloads terminated by `*<HEX_CRC8>\n` (with bare `STOP` also accepted without CRC for zero-latency E-STOP):

| Group | Key Commands | Purpose |
|---|---|---|
| **System & Bring-Up Compat** | `PING`, `INFO`, `STOP`, `CLEAR`, `CAL_ZERO`, `LIMIT`, `STREAM`, `PHASE`, `PAIR`, `PWM`, `STEP6` | Heartbeat, firmware info, E-STOP, fault clear, `0 A` INA240 zeroing, limits, and Stage 1 - 4 diagnostics |
| **Core FOC Drive** | `FOC_OPEN`, `FOC_IQ`, `FOC_RPM`, `FOC_CFG`, `FOC_PI`, `FOC_ADV`, `FOC_V4`, `FOC_V5` | Open-loop SVPWM, torque/speed closed-loop (`1=Ortega, 2=MT6701, 3=SMO, 4=Hybrid`), motor/PI/DOB/OVM/FW/DT/H6 tuning |
| **Auto-ID & Encoder** | `FOC_IDENT`, `FOC_IDENT_FLUX`, `FOC_GET_ID`, `FOC_ALIGN`, `ENC_INFO` | Automated `Rs/Ls/DT`, dynamic `psi_f`, MT6701 14-bit query, and electrical zero/direction alignment |
| **Position, Trajectory & Anti-Cogging** | `FOC_POS`, `FOC_POS_ZERO`, `FOC_HOME_SET`, `FOC_HOME_INFO`, `FOC_POS_CFG`, `FOC_POS_INFO`, `FOC_TRAJ`, `STEP6_TRAJ`, `FOC_CAL_COGGING`, `FOC_COG_EN`, `FOC_COG_INFO`, `FOC_COG_GET` | Multi-turn CCW position control, persistent `Home 0°`, Trapezoid/Sinusoid/Step trajectories (FOC vs Classic 6-Step), and 256-bin Anti-Cogging calibration & readout |
| **Diagnostics, NVM & Chime** | `FOC_ID_SQ`, `FOC_CAP`, `FOC_CAP_STAT`, `FOC_CAP_GET`, `FOC_CAP_DUMP`, `FOC_PERF`, `FOC_SAVE`, `FOC_LOAD`, `FOC_NVM_RESET`, `FOC_CHIME`, `FOC_BOOTSONG` | `100 Hz` `Id` step benchmark, `16 kHz` / `8 kHz` 512-sample Scope (`THETA0`/`STEP`, `1x - 8x`), DWT ISR timing, Flash Sector 5 persistence, and 3-voice startup melodies |
| **Telemetry Streams** | `TEL,...`, `FOC,...`, `TRJ,...`, `CAP,...` | `20 - 50 Hz` board/FOC telemetry, `200 Hz` synchronized trajectory stream, and `16 kHz` oscilloscope dump frames |

---

## 5. Desktop GUI & Host Software

### 5.1 BLDC ESC Demo Studio (`Tools/esc_gui_demo` - .NET 10 + Avalonia UI + Skia)

`EscDemoStudio` is the primary modern desktop application engineered with a clean Swiss Cool Slate light theme, zero root-shell scroll overflow at `1280 x 720`, full `v3.9.1-foc-f401` protocol coverage, and a built-in `MOCK_SIM` physics simulator for offline demos and automated Avalonia Headless UI E2E testing (`28/28` tests passing).

- **Global Safety TopBar:** Automatic USB-C COM scanning (`115200` baud, `*CRC8`) or `MOCK_SIM`, simulated motor load & bus voltage selector, live mode/fault pills, `Clear Fault`, and an always-reachable **`E-STOP [SPACE]`** emergency cutoff.
- **Left Control Rail:**
  1. **5-Step Auto-Calibration Card (collapsible):** Runs `CAL_ZERO -> FOC_IDENT (Rs/Ls/DT) -> FOC_IDENT_FLUX -> ENC_INFO -> FOC_ALIGN` sequentially, with direct `Align MT6701`, `Save Flash`, and `Load Flash` actions.
  2. **4 Operating Modes:** Speed (`FOC_RPM`), Multi-Turn Position (`FOC_POS`), Torque (`FOC_IQ`), and Open-Loop SVPWM (`FOC_OPEN`), supporting all 4 angle sources (`MT6701`, `Hybrid`, `SMO`, `Ortega`) and `+ CCW / - CW` direction matching the 3D-printed dial.
- **5 Dedicated Workspace Tabs:**
  1. **20 Hz Live Monitor:** Four separated Skia charts (Actual/Target RPM, Bus Current `I_Total`, Bus Voltage `V_bus`, Torque Current `Iq` actual vs reference).
  2. **360° Position Control:** Interactive Skia 360° CCW compass dial (`0°` East, `90°` North, `180°` West, `270°` South) supporting click/drag targeting, quick single/multi-turn presets (`-360°`, `+360°`, `+1080°`), automated `Demo 0-90-180-270-0` sequence, persistent `Set Home 0°`, and live position/error plots.
  3. **Trajectory & 6-Step Benchmark:** Runs `200 Hz` Trapezoid / Sinusoid / Step trajectories comparing **FOC (`FF=0%` vs `FF=100%` + Anti-Cogging)** head-to-head against **Classic Voltage-Mode Six-Step (`Pos P -> Speed PI -> Duty`)**, learns and visualizes the 256-bin Anti-Cogging LUT with 12N14P spatial harmonic decomposition (`14th / 12th / 36th`), and maintains an automatic A/B comparison table.
  4. **16 kHz Scope & FFT:** Captures 512 high-speed samples with automatic dropped-index repair (`FOC_CAP_GET`) across two modes: **3-Phase & FFT** (`Iu`, `Iv`, `Iw` with `1x/2x/4x/8x` `THETA0` coherent averaging + `0 - 4 kHz` Hann FFT `THD / f1 / H5 / H7`) and **`Id` Current Step (`FOC_ID_SQ`)** (`10 - 90%` rise time `t_r`, overshoot, `Iq` decoupling check, `Vd`, `Iu`, and live ISR timing).
  5. **Specs & Utilities:** Read-only live & calibration specification tables, 3-voice Polyphonic **Chime** audition & boot-song selector, **Flash Sector 5 NVM** manager, `0 V` silicon ISR benchmark (`FOC_PERF 2`), and live `Position PID` tuner.

> **Transparency Note:** The `EscDemoStudio` screenshots below were captured at `1280 x 720` via the automated Avalonia Headless E2E suite running the built-in `MOCK_SIM (v3.9.1-foc-f401-sim)` physics model. All experimental hardware benchmark curves in Section 6 come 100% from real physical measurements on `COM23`.

| Tab 1 - 20 Hz Live Monitor (FOC Speed Control) | Tab 2 - 360° CCW Position Dial & Multi-Turn Response |
|---|---|
| ![EscDemoStudio Tab 1 Live Monitor](Media/gui/esc_demo_tab1_live_monitor.png) | ![EscDemoStudio Tab 2 Position 360](Media/gui/esc_demo_tab2_position_360.png) |

| Tab 3 - Trajectory & Classic 6-Step A/B Comparison | Tab 3 - Learned 256-Bin Anti-Cogging LUT & Harmonics |
|---|---|
| ![EscDemoStudio Tab 3 Trajectory A/B](Media/gui/esc_demo_tab3_trajectory_ab.png) | ![EscDemoStudio Tab 3 Anti-Cogging LUT](Media/gui/esc_demo_tab3_anticogging_lut.png) |

| Tab 4 - 16 kHz 3-Phase Current Scope & Hann FFT | Tab 4 - 16 kHz d-Axis Current Square-Wave Benchmark |
|---|---|
| ![EscDemoStudio Tab 4 3-Phase Scope FFT](Media/gui/esc_demo_tab4_scope_3ph_fft.png) | ![EscDemoStudio Tab 4 Id Step Scope](Media/gui/esc_demo_tab4_scope_id_step.png) |

| Tab 5 - Telemetry Specs, 3-Voice Chime, Flash NVM & Position PID |
|---|
| ![EscDemoStudio Tab 5 Specs and Utilities](Media/gui/esc_demo_tab5_utilities.png) |

### 5.2 Hardware Bring-Up & Engineering Debug GUI (`Tools/esc_debug_gui` - Python PyQt6 + `pyqtgraph`)

For low-level board bring-up, single-FET diagnostics, and Sensorless 6-Step development, the repository includes a 6-tab PyQt6 debugger with live `pyqtgraph` charts, an interactive bring-up verification checklist (Stages 0 - 6), raw ASCII+CRC8 console, CSV export, light/dark themes, and cross-language C99-verified `MOCK_SIM` (`20/20` pytest passing).

![PyQt6 Hardware Bring-Up and Debug GUI (MOCK_SIM)](Media/gui/esc_debug_gui_pyqt6.png)

---

## 6. Engineering Problems Diagnosed, Solved & Hardware Benchmark Proof

Every algorithm upgrade in this project was driven by a concrete physical problem measured directly on the custom DIY PCB (`ESC_BTL_01122026`, `COM23`) and **A2212 1000KV** motor. The experimental plots below demonstrate each problem and verify its engineering solution.

### Problem 1 - Phase W Ground-Loop Cross-Conduction (Shoot-Through) on DIY PCB

- **Observed Problem (`2026-12-07`, pre-mod):** During `FOC_OPEN 1000 mV` testing, Phase W triggered 6 violent shoot-through spikes (`I_Total` surging to `+15.25 A`, `I_W` spiking to `-20.45 A`, `V_bus` sagging from `12.0 V` to `10.44 V`), and dead-time sweeps below `2600 - 2800 ns` drew `183 - 732 mA` of cross-conduction loss.
- **Root Cause:** Phase W's `MGND` return path between gate driver `U7.3 / C13-C14` and low-side MOSFET `Q6.3` traced an `~18 cm` U-shaped loop across the single-layer board, creating inductive ground bounce that false-triggered `Q6` during `Q5` switching transients.
- **Hardware Fix:** Soldered a short `~2 cm` direct `MGND` return jumper (`U7.3 / C13-C14` to `Q6.3`) and added a local `12V_MBUS - MGND` decoupling capacitor right across `Q5.3 - Q6.3`.
- **Verified Post-Mod Result:** Zero shoot-through spikes up to `7.50 A` phase current (`V_bus = 12.013 - 12.044 V`, `I_Total = 325 - 350 mA` at `1000 mV`), and the clean hardware dead-time floor dropped from `3000 ns` down to **`800 ns`** (`I_Total = 42.2 mA`), permitting `1202 ns` nominal dead-time with `+50%` safety margin.

### Problem 2 - Sensorless Phantom BEMF Lock (`~1340 RPM`), Adapter Bus-Pumping Collapse & Speed Envelope Limits

- **Observed Problems (`v2.4 -> v3.2`):**
  1. Uncompensated `3000 ns` inverter dead-time drop (`816 mV`) looked like phantom BEMF in phase with `I_q`, tricking the `v3.1` Ortega observer into a false `~1340 RPM` lock at `6 A`.
  2. Rapid deceleration (`5000 -> 2500 RPM`) on an unregulated `12 V` bench adapter pumped regenerative energy back into the DC bus, triggering a `2,300 mV` hiccup collapse (`9.713 V`).
  3. Sensorless 6-Step (`v2.4`) was limited to `1,691 - 6,400 RPM` (`3.8 : 1` speed ratio) with `141.5 RPM` speed ripple.
- **Solutions Implemented (`v3.2 -> v3.5`):**
  - Lowered dead-time to `1202 ns`, added observer-only dead-time voltage subtraction (`obs_dt_frac`), 2-point `FOC_IDENT` (`Rs = 115 mOhm`, `Ls = 15 uH`), dynamic `FOC_IDENT_FLUX` (`psi_f = 959 uWb`, independently cross-checked at `914.7 uWb`, `R² = 0.99973`), and bumpless `IF_RAMP -> CLOSED` integrator rotation.
  - Added active **Bus-Pumping OVP Braking Clamp** and **Passive Flying-Start** BEMF catch.
  - Added **Hexagonal Overmodulation (`104%`)** and **Field Weakening (`I_d < 0`)** plus **SMO / Hybrid** observers.
- **Verified Hardware Gains (`2026-12-07`, `COM23`):**
  - Bus-pumping voltage swing dropped **`44.2x`** (`2,300 mV -> 52 mV`, `11.945 - 11.997 V`).
  - Passive Flying-Start caught a coasting rotor directly in **`44.3 ms`** (CW) and **`64.6 ms`** (CCW) with `0` faults.
  - No-load power on the 6-step speed profile dropped **`40 - 50%`** (`4.49 W -> 2.47 - 2.60 W`).
  - Closed-loop sensorless speed envelope expanded to **`549.6 - 10,891.8 RPM`** (`+70.2%` higher top speed than 6-Step `6,400 RPM`, `17.5 : 1` to `18.7 : 1` dynamic range), while pushing `OVM 104% + FW 2.5 A` verified safe instantaneous `OCP_PHASE` cutoff without hardware damage.

| 4-Generation Real-Hardware Evolution (`v2.4` 6-Step -> `v3.5` FOC) | Bus-Pumping OVP (`44.2x` Lower Swing), Flying-Start & `10,892 RPM` OVM+FW |
|---|---|
| ![4-Gen Firmware Evolution on Real Hardware](Data/2026-12-07_FOC_v3.5_Comprehensive_Live_Benchmark/plots/01_4gen_evolution_comparison.png) | ![Bus Pumping Flying Start and OVM FW](Data/2026-12-07_FOC_v3.5_Comprehensive_Live_Benchmark/plots/06_bus_pumping_flying_start_and_high_rpm.png) |

| Baseline Reference - Sensorless 6-Step `v2.4` IMC Speed PI Tuning (Real Hardware) |
|---|
| ![Sensorless 6-Step Speed PI Comparison](Data/2026-12-06_A2212_1000KV_Sensorless_v2.4/plots/04_speed_pi_comparison.png) |

### Problem 3 - High-Speed Waveform Noise, Dead-Time Harmonics & USB Dump Stutter

- **Observed Problems:** At light no-load currents (`A1 ~ 175 - 200 mA`, only `7 - 8 mV` at the `INA240` output), ADC quantization noise and `5th / 7th` inverter dead-time harmonics distorted single-shot current waveforms (`THD57 = 37.5%`), while naive `irq_lock()` copying during USB scope dumps risked stalling the `16 kHz` motor ISR.
- **Solutions Implemented (`v3.5`):** Built a `0 irq_lock()` lock-free 512-sample Scope with hardware `THETA0` phase-locked and `STEP` event triggers, `1x / 4x / 8x` coherent averaging, and reference-current dead-time feedforward (`DT = 12 permille`).
- **Verified Hardware Results (`2026-12-07`, `COM23`):**
  - Across `17` consecutive captures (`8,704 / 8,704` samples), **`0` packets dropped** and `5x` back-to-back `16 kHz` USB dumps at `3000 RPM` caused **zero motor stutter** (`2,996.3 -> 3,000.6 RPM`, `ISR max 40.5 us < 52.2 us`, `DMA = 16,008 Hz`).
  - `DT = 12 permille` cut `THD57` more than in half (`29.16% -> 13.86%` at `3000 RPM 4x`), and `8x` coherent averaging increased `SNR_HF` by **`+11.02 dB` to `+11.23 dB`** (`3.3 - 4.1x` noise-floor reduction).
  - Real `8 kHz` `SCOPE_TRIG_STEP` capture (`3000 -> 4200 RPM`) verified `5,736 RPM/s` measured acceleration (matching the `6,000 RPM/s` slew limiter within `4.4%`).

| 16 kHz Scope A/B Harmonics (`THD57`) & Coherent Averaging SNR | 8 kHz STEP Trigger Dynamic Capture & 5x Zero-Stutter USB Stress Test |
|---|---|
| ![16 kHz Scope Harmonics and SNR](Data/2026-12-07_FOC_v3.5_Comprehensive_Live_Benchmark/plots/04_scope_16khz_ab_harmonics_and_snr.png) | ![8 kHz Step Trigger and Zero Stutter](Data/2026-12-07_FOC_v3.5_Comprehensive_Live_Benchmark/plots/05_dynamic_step_8khz_and_zero_stutter.png) |

### Problem 4 - 12N14P Cogging Instability, MT6701 Latency Resonance (`89.8 Hz`) & Trajectory Ramp Lag

- **Observed Problems (`v3.6 - v3.8`):**
  1. On a bare low-inertia A2212 bell (`J ~ 2.2 ukg*m²`), 12N14P magnetic cogging (`+-3.8 mN*m`) pulls the rotor off unstable crests, while aggressive position damping against real MT6701 `I2C1` + internal sensor lag (`~2.4 ms`) caused an `89.8 Hz` (`+-5.1 A`) self-sustained buzz discovered on the internal `2 kHz` scope.
  2. Pure proportional position control without feedforward (`FF = 0%`) produced severe **`38.3°`** ramp-following lag on `180 RPM` trapezoid trajectories and **`27.1°`** phase lag on `0.5 Hz` sinusoid trajectories.
- **Solutions Implemented (`v3.6.2 - v3.9.1`):**
  - Upgraded MT6701 polling to `2 kHz` (`CONFIG_SYS_CLOCK_TICKS_PER_SEC=2000`) with a `320 rad/s` Mechanical PLL and `16 kHz` latency-compensated angle extrapolator (reducing `4000 RPM` angle lag from `49.8°` ZOH to `<0.11°` in C99 SIL).
  - Calibrated `16 kHz` position damping directly from live `COM23` scope data, slashing static holding `Iq` ripple by **`22x`** (`+-5.1 A -> -166..+281 mA`) and locking `17/17` static angles (`0° - 4°` across cogging period and `+1080° / -360°`) within `0.087° - 0.374°`.
  - Added Velocity/Torque/Acceleration **Feed-Forward (`FF = 100%`)** plus a **2-pass CW+CCW 256-bin Self-Learning Anti-Cogging LUT (`FOC_CAL_COGGING`, `8.75 s`)** that cancels Coulomb friction (`DC = -0.25 mA`) and maps exact 12N14P spatial harmonics (`14th = 148 mA`, `12th = 79 mA`, `36th = 60 mA`, `Peak = 308 - 331 mA`, `RMS = 130 - 131 mA`).
  - Controlled A/B/C isolation (`v3.8.0` `200 Hz TRJ`) proved Anti-Cogging alone cut peak position error by `-38.9%` and velocity ripple by `-46.5%` on trapezoids, and cut RMS position error by `-49.4%` and velocity ripple by `-59.1%` on `0.5 Hz` sinusoids.

| 16 kHz d-Axis Current Loop Step (`100 Hz`, `0 <-> +1.5 A`, `Iq ~ 0 A`) | Self-Learned 256-Bin Anti-Cogging LUT & 12N14P Spatial FFT |
|---|---|
| ![FOC Id 100 Hz Square Wave](Data/2026-12-08_FOC_vs_6Step_Report_Bench/plots/01_foc_id_square_100hz.png) | ![Learned 256-Bin Anti-Cogging Map](Data/2026-12-08_FOC_vs_6Step_Report_Bench/plots/11_v380_learned_cogging_map_256bins.png) |

| FOC Trapezoid `FF = 0%` vs `FF = 100% + Anti-Cogging` (`12.2x` Lower RMS) | FOC Sinusoid `0.5 Hz` `FF = 0%` vs `FF = 100% + Anti-Cogging` (`13.1x` Lower RMS) |
|---|---|
| ![FOC Trapezoid FF0 vs FF100](Data/2026-12-08_FOC_vs_6Step_Report_Bench/plots/02_foc_trap_ff0_vs_ff100.png) | ![FOC Sinusoid FF0 vs FF100](Data/2026-12-08_FOC_vs_6Step_Report_Bench/plots/03_foc_sin_ff0_vs_ff100.png) |

| Controlled A/B/C Isolation - Pure P (`FF=0%`) vs Torque/Accel FF vs FF + Anti-Cogging LUT |
|---|
| ![A/B/C Feed-Forward and Anti-Cogging Isolation](Data/2026-12-08_FOC_vs_6Step_Report_Bench/plots/12_v380_trap_abc_torque_ff_anticog.png) |

### Problem 5 - Head-to-Head Hardware Proof: FOC (`v3.9.1`) vs Classic Voltage-Mode Six-Step

To compare FOC against textbook brushless drive on the exact same board, motor, encoder, and `12.0 V` power supply (`COM23`, `2026-12-08 20:00:44`, `v3.9.1-foc-f401`, `V_bus = 11.971 - 12.033 V`, `0` faults, `Data/2026-12-08_FOC_vs_6Step_Report_Bench/live_bench_summary.json`), the firmware runs both **FOC (SVPWM + `FF=100%` + Anti-Cogging 256-bin LUT)** and **Classic Voltage-Mode Six-Step (`Pos P -> Speed PI -> PWM Duty`, `120°` commutation via MT6701, no inner current loop, no FF, no LUT)** on the identical `0° -> 360° -> 0°` (`180 RPM`) trapezoid profile:

| Benchmark Scenario (Real Hardware `COM23`, `v3.9.1-foc-f401`) | Position Error RMS `e_theta` | Position Error Max `e_theta` | Final Static Error | Velocity Error RMS `e_omega` | Key Physical Observation |
|---|---|---|---|---|---|
| **FOC-1 (`Id` `100 Hz` Square `0 <-> +1.5 A` @ `16 kHz`)** | `0°` (Rotor locked) | `0°` | `0°` | `0 RPM` | `Id = -0.011 .. +1.616 A`, `t_r(10 - 90%) ~ 1.19 ms`, clean d-q decoupling (`Iq ~ 0 A`) |
| **FOC-2A (Trapezoid `180 RPM`, `FF = 0%`, LUT OFF)** | `19.309°` | `38.313°` | `0.022°` | `45.16 RPM` | Clear `~38°` ramp-following lag without Feed-Forward |
| **FOC-2B (Trapezoid `180 RPM`, `FF = 100%` + Anti-Cogging)** | **`1.584°`** | **`4.402°`** | `0.110°` | **`24.67 RPM`** | **`12.2x` lower RMS** vs `FF=0%`, **`10.1x` lower RMS** & **`7.3x` lower peak** vs Classic 6-Step, smooth `+-0.5 A` sine currents |
| **FOC-3A (Sinusoid `0.5 Hz`, `FF = 0%`, LUT OFF)** | `17.130°` | `27.092°` | `0.219°` | `32.87 RPM` | Visible sinusoidal phase lag (`+-27.1°` peak error) |
| **FOC-3B (Sinusoid `0.5 Hz`, `FF = 100%` + Anti-Cogging)** | **`1.304°`** | **`4.423°`** | `0.132°` | **`10.31 RPM`** | **`13.1x` lower RMS** & **`3.2x` lower velocity error** vs `FF=0%`, smooth zero-speed crossover |
| **6STEP-1/2 (Classic Voltage-Mode 6-Step, Trapezoid `180 RPM`)** | `16.059°` | `31.999°` | `0.044°` | `38.65 RPM` | Exact **`42` commutations / `360°` rev** (`7 PP x 6`), harsh `+-1.4 A` commutation current spikes & `32°` ramp drag |

| Classic 6-Step - Exact 42 Commutations per Rev & 3-Phase PWM | Head-to-Head Hardware Comparison - FOC vs Classic Six-Step |
|---|---|
| ![Six-Step 42 Commutations and PWM](Data/2026-12-08_FOC_vs_6Step_Report_Bench/plots/04_sixstep_commutation_42_and_pwm.png) | ![FOC vs Six-Step Head to Head](Data/2026-12-08_FOC_vs_6Step_Report_Bench/plots/06_foc_vs_sixstep_head_to_head.png) |

| FOC-2B Full 6-Panel Trajectory & Smooth Sinusoidal Phase Currents | 6STEP-2 Full 6-Panel Trajectory & Trapezoidal Commutation Spikes |
|---|---|
| ![FOC 6-Panel Trapezoid FF100](Data/2026-12-08_FOC_vs_6Step_Report_Bench/plots/02b_foc_trap_ff100_6panels.png) | ![Six-Step 6-Panel Trapezoid](Data/2026-12-08_FOC_vs_6Step_Report_Bench/plots/05_sixstep_trapezoid_6panels.png) |

---

## 7. Build, Flash, Quick-Start & Automated Verification

### 7.1 Build & Flash Firmware (Zephyr RTOS 3.7.0, Windows PowerShell)

```powershell
# Example for FOC v3.9.1 (identical workflow for esc_bringup_zephyr_f401 and esc_sensorless_zephyr_f401)
cd Firmware\esc_foc_zephyr_f401
powershell -ExecutionPolicy Bypass -File build.ps1 -Pristine -KeepDebug
powershell -ExecutionPolicy Bypass -File flash.ps1
```

Pre-built verified Intel HEX binaries are also archived under `Firmware/*/dist/` (e.g., `Firmware/esc_foc_zephyr_f401/dist/esc_foc_f401_zephyr.hex`) for direct flashing via ST-LINK SWD or STM32CubeProgrammer.

### 7.2 Run BLDC ESC Demo Studio (.NET 10 Avalonia) & Headless UI Tests

```powershell
cd Tools\esc_gui_demo
dotnet run --project src\EscDemoStudio\EscDemoStudio.csproj

# Run all 28 unit and Avalonia Headless UI E2E tests
dotnet test EscDemoStudio.sln
```

### 7.3 Run Hardware Bring-Up Debug GUI (Python PyQt6) & Cross-Language Tests

```powershell
cd Tools\esc_debug_gui
python run_gui.py

# Run all 20 protocol, physics simulator, PyQt6 offscreen, and C99 <-> Python tests
$env:QT_QPA_PLATFORM = "offscreen"
$env:PYTHONPATH = "$PWD"
pytest -v tests
```

### 7.4 Run Pure-C99 Host Unit & PMSM SIL Test Suites

```powershell
# Bring-Up firmware tests (3/3 suites)
cd Firmware\esc_bringup_zephyr_f401
python tests\run_host_tests.py

# Sensorless 6-Step firmware tests (4/4 suites)
cd ..\esc_sensorless_zephyr_f401
python tests\run_host_tests.py

# FOC v3.9.1 firmware & PMSM SIL tests (5/5 suites, including 22 FOC control scenarios)
cd ..\esc_foc_zephyr_f401
python tests\run_host_tests.py
```

### Safe First Hardware Bring-Up Checklist

1. **Always remove the propeller** before any bench test, especially on an unregulated `12 V` adapter.
2. Verify that the WeAct Black Pill is **v3.0+ (with the USB `5 V` blocking diode)** before connecting USB-C and `12V_MBUS` simultaneously. Do not press the Black Pill `KEY` button (`PA0`) while measuring Phase U current (`I_U`).
3. Connect USB-C in `EscDemoStudio` (or `esc_debug_gui`), verify `INFO` reports `3.9.1-foc-f401`, and run **Auto Calib (5 Steps)** (`CAL_ZERO -> FOC_IDENT -> FOC_IDENT_FLUX -> ENC_INFO -> FOC_ALIGN`), then click **Save Flash** to persist parameters into Flash Sector 5.
4. For 360° Position Demo: align the pointer to the `0°` scale mark, click **Set Home 0° -> Save Flash**, and trigger **Demo 0-90-180-270-0** or interactive compass angles.
5. Press **`SPACE`** at any moment to trigger immediate **E-STOP** (cuts `TIM1->BDTR.MOE` and all 6 MOSFETs).

---

## 8. Detailed Documentation & Dataset Index

- [Bring-Up Firmware Documentation (`esc_bringup_zephyr_f401`)](Firmware/esc_bringup_zephyr_f401/README.md)
- [Sensorless 6-Step Firmware Documentation (`esc_sensorless_zephyr_f401`)](Firmware/esc_sensorless_zephyr_f401/README.md)
- [FOC Firmware Documentation (`esc_foc_zephyr_f401`)](Firmware/esc_foc_zephyr_f401/README.md)
- [BLDC ESC Demo Studio GUI Documentation (.NET 10 Avalonia)](Tools/esc_gui_demo/README.md)
- [Hardware Bring-Up & Debug GUI Documentation (PyQt6)](Tools/esc_debug_gui/README.md)
- [3D Printing & Assembly Guide (`ESC_A2212_MT6701_Stand`)](3D_Print/ESC_A2212_MT6701_Stand/HUONG_DAN_IN_VA_LAP.md)
- [Hardware Schematic & BOM PDF (`ESC_BTL_01122026.pdf`)](Hardware/ESC_BTL_01122026/ESC_BTL_01122026.pdf)
- [Phase W Hardware Fix & Dead-Time Report (`2026-12-07`)](Data/2026-12-07_FOC_v3.1_PostMod_Test/README.md)
- [4-Generation Comprehensive Live FOC Benchmark (`v2.4 -> v3.5`)](Data/2026-12-07_FOC_v3.5_Comprehensive_Live_Benchmark/README.md)
- [MT6701 Multi-Turn Position Control Verification (`v3.6.2`)](Data/2026-12-08_FOC_v3.6_Position_Control_Verification/README.md)
- [FOC vs Six-Step Trajectory & Anti-Cogging Hardware Report (`v3.8.0 - v3.9.1`)](Data/2026-12-08_FOC_vs_6Step_Report_Bench/README.md)

---

<a id="tai-lieu-tieng-viet"></a>

# Tài liệu Tiếng Việt

## Tổng quan Dự án

Kho mã nguồn này trình bày một nền tảng kỹ thuật hoàn chỉnh từ đầu đến cuối cho việc thiết kế, chế tạo, điều khiển và kiểm định thực nghiệm **bộ điều tốc điện tử (ESC) 3 pha cho động cơ không chổi than (BLDC)** xoay quanh vi điều khiển **STM32F401CCU6 (WeAct Black Pill)** chạy hệ điều hành thời gian thực **Zephyr RTOS 3.7.0**. Nền tảng bao phủ toàn bộ chuỗi kỹ thuật từ phần cứng tới phần mềm:

- **Phần cứng nghịch lưu 3 pha tự thiết kế (`ESC_BTL_01122026` & `DriverFET_04122026`):** Sơ đồ nguyên lý Altium Designer, mạch in tự gia công kèm bộ script DelphiScript tự động bố trí và đi dây, 3 nửa cầu MOSFET bổ phụ `IRF4905 / IRF3205` kích bởi `TC4428ACOA`, bốn bộ khuếch đại đo dòng hai chiều `INA240A1DR` (điện trở shunt `2 mOhm`, độ nhạy `40 mV/A`), bộ so sánh phát hiện điểm cắt không sức phản điện động `LM339DR`, và hàng chân `I2C1` chuyên dụng cho cảm biến góc từ tính 14-bit **MT6701**.
- **Lộ trình 3 thế hệ Firmware Zephyr RTOS 3.7.0:**
  1. `esc_bringup_zephyr_f401` (`v1.0.0-zephyr-f401`): Kiểm thử phần cứng từng bước an toàn và xác minh các cơ chế cắt lỗi điện.
  2. `esc_sensorless_zephyr_f401` (`v2.5.0-sensorless-f401`): Điều khiển 6 bước không cảm biến (Sensorless 6-Step BEMF) băm xung siêu âm `20 kHz` với chuyển mạch micro-giây bằng `TIM2` và bộ điều khiển tốc độ Speed PI tinh chỉnh theo phương pháp IMC.
  3. `esc_foc_zephyr_f401` (`v3.9.1-foc-f401`): Điều khiển tựa theo từ thông (FOC - SVPWM) đầy đủ ở `16 kHz` dùng FPU chính xác đơn, đa bộ quan sát không cảm biến (Ortega Flux Observer, Sliding-Mode Observer, Hybrid), điều khiển vị trí đa vòng có cảm biến MT6701 14-bit, bảng bù Anti-Cogging 256 bin tự học, chế độ Six-Step điều khiển áp cổ điển tích hợp sẵn để đối chiếu trực tiếp, máy hiện sóng nội bộ kích phần cứng `16 kHz`, bộ nhớ bền vững Flash Sector 5 ghi nối tiếp có CRC-32, và nhạc khởi động đa âm 3 bè phát trực tiếp từ cuộn dây động cơ.
- **Hai ứng dụng GUI điều khiển trên máy tính:**
  1. `EscDemoStudio` (`Tools/esc_gui_demo`, .NET 10 + Avalonia UI + Skia): Phần mềm hiện đại giao diện sáng Swiss Cool Slate hỗ trợ 100% tính năng FOC `v3.9.1`, la bàn góc 360° ngược chiều kim đồng hồ (CCW) tương tác trực tiếp, đối chiếu quỹ đạo A/B, phân tích sóng hài Anti-Cogging, máy hiện sóng & FFT `16 kHz`, phát nhạc Chime, quản lý Flash NVM, và bộ mô phỏng vật lý `MOCK_SIM` đầy đủ.
  2. `esc_debug_gui` (`Tools/esc_debug_gui`, Python PyQt6 + `pyqtgraph`): Công cụ kỹ thuật kiểm thử bring-up theo từng giai đoạn, chẩn đoán Sensorless/FOC, cửa sổ dòng lệnh ASCII+CRC8 thô, xuất CSV, và bộ mô phỏng đã đối chiếu chéo với mã nguồn C99.
- **Bộ gá thử nghiệm 2 tầng in 3D & Thước đo góc 360° (`3D_Print/ESC_A2212_MT6701_Stand`):** Khung gá lắp vít in PETG/PLA không cần support trên Bambu Lab A1 được tối ưu cách ly nhiễu từ EMI (khoảng cách đứng `>81 mm` và tách tuyến dây công suất/tín hiệu `>160 mm`), khe hở từ MT6701 chính xác `1.10 mm`, cùng bộ kim chỉ góc cân bằng động và vành thước chia độ 360°.
- **13 Bộ chiến dịch thực nghiệm trên mạch thật (`Data/`):** Kịch bản Python tái lập 100%, dữ liệu thô CSV (`20 Hz` tới `16 kHz`), bản tóm tắt JSON, và hơn 60 biểu đồ chuẩn báo cáo ghi lại toàn bộ các lỗi phần cứng và điều khiển thực tế đã chẩn đoán, xử lý và kiểm chứng trên động cơ **A2212 1000KV (12N14P, 7 cặp cực)**.

### Demo Thực tế trên Mạch thật & Hình ảnh Toàn hệ thống

| Toàn cảnh Bộ gá Thử nghiệm 2 Tầng (Góc nhìn chính diện) | Demo Điều khiển Vị trí 360° FOC Vòng kín (Phần cứng thật) |
|---|---|
| ![Toàn cảnh hệ thống ESC FOC 2 tầng](Media/1796993192900_130933701023947942_7836782918310338998_dd43015af41ab2b7dd1e47f89e36a75b.jpg) | ![Ảnh động Demo Vị trí 360 FOC thực tế](Media/demo_foc_position_360.gif) |

- **Video Demo Thực tế Đầy đủ (có Âm thanh - Nhạc khởi động 3 bè trên động cơ + Demo Vị trí):** [Xem hoặc Tải Video Demo MP4](Media/1796717532027_130933701023947942_g1332091367044801035.mp4)
- **Nội dung video trình diễn trực tiếp trên phần cứng thật (`ESC_BTL_01122026` + A2212 1000KV + MT6701):**
  - `0:03 - 0:06`: Phát giai điệu khởi động Mario đa âm 3 bè trực tiếp qua cuộn dây stator (`ESC_FOC_CHIME`) trong khi trục rotor đứng yên.
  - `0:09 - 0:18`: Chuyển góc vị trí FOC vòng kín nhanh (`90° -> 0° -> 90° -> 180° -> 0°`) khóa chuẩn xác vào vạch chia trên vành thước 360° in 3D.
  - `0:20 - 0:35`: Nhảy từng nấc liên tiếp `15°` (`0° -> 15° -> 30° -> 45° -> 60° -> 75° -> 90° -> 0°`), chứng minh triệt tiêu hiện tượng bật nhảy răng cogging 12N14P.
  - `0:39 - 0:42`: Lệnh quay đa vòng 10 vòng trọn vẹn (`3600°`) và dừng khóa chính xác ngay lại vạch `0°`.

---

## 1. Tổng quan Kiến trúc Hệ thống

Hệ thống phân tách rõ ràng tầng công suất dòng lớn, tầng cảm biến tương tự/từ tính ít nhiễu, tầng điều khiển thời gian thực cứng trên Cortex-M4F, và tầng giám sát/phân tích trên máy tính thành bốn khối độc lập.

```mermaid
flowchart TB
    subgraph HOST["Tầng Máy tính Chủ (Windows / Linux)"]
        GUI1["EscDemoStudio (.NET 10 Avalonia + Skia)"]
        GUI2["esc_debug_gui (Python PyQt6 + pyqtgraph)"]
        BENCH["Bộ Script Đo kiểm & Phân tích Python (Data/)"]
    end

    subgraph MCU["STM32F401CCU6 - Zephyr RTOS 3.7.0 (84 MHz Cortex-M4F)"]
        USB["Luồng usb_rx (ưu tiên 4) - USB-C CDC ACM + CRC8 + Cắt STOP tức thì"]
        TELEM["Luồng telem_led (ưu tiên 6) - Dump Scope không khóa ngắt + TEL/FOC/TRJ + PC13"]
        CTRL["Luồng esc_ctrl (ưu tiên 2) - Đọc MT6701 2 kHz + An toàn/Tốc độ 200 Hz/IWDG"]
        ISR["Ngắt DMA2_Stream0 (ưu tiên 0, 16 kHz) - Clarke/Park/FOC/Vị trí/6-Step/SVPWM"]
        TRIG["Chuỗi Kích Phần cứng - TIM1 OC4REF -> TIM2 One-Pulse -> ADC1 8 kênh DMA"]
        NVM["Bộ nhớ Flash Sector 5 NVM (0x08020000, 128 KB Ghi nối tiếp CRC-32)"]
    end

    subgraph HW["Phần cứng ESC Tự thiết kế (ESC_BTL_01122026 - 150 x 200 mm)"]
        DRV["3x IC Lái cổng TC4428ACOA + Trở 10 Ohm / Diode SS34"]
        INV["Nghịch lưu 3 pha - 3x IRF4905 (P-Kênh trên) + 3x IRF3205 (N-Kênh dưới)"]
        SENS["4x INA240A1DR (2 mOhm, 40 mV/A) + Cầu phân áp 10k/2.4k + ZCD LM339"]
        PWR["Nguồn vào 12V DC + Cầu chì 20A + 3x 1000 uF Bus + 2x SS34 + L78M05CDT 5V"]
    end

    subgraph MECH["Bộ gá 2 Tầng In 3D + Cơ cấu Chấp hành"]
        MOTOR["Động cơ BLDC - A2212 1000KV (12N14P, 7 PP) hoặc EMAX BL2826/06"]
        ENC["Cảm biến từ MT6701 14-Bit (I2C1 400 kHz, Khe từ 1.10 mm)"]
        DIAL["Vành thước chia 360 độ + Kim chỉ góc Cân bằng động"]
    end

    GUI1 <-->|"USB-C CDC ACM (*CRC8)"| USB
    GUI2 <-->|"USB-C CDC ACM (*CRC8)"| USB
    BENCH <-->|"USB-C CDC ACM (*CRC8)"| USB
    USB --> CTRL
    CTRL --> TELEM
    CTRL <--> NVM
    TRIG --> ISR
    ISR -->|"TIM1 16 kHz SVPWM (1202 ns DT)"| DRV
    DRV --> INV
    PWR --> INV
    INV --> MOTOR
    MOTOR --> DIAL
    MOTOR -.->|"Nam châm từ hóa xuyên tâm"| ENC
    ENC -->|"I2C1 PB6/PB7"| CTRL
    INV --> SENS
    SENS -->|"PA0..PA7 + PB1/PB8/PB9"| TRIG
```

### Bảng Thông số Kỹ thuật Chính

| Phân hệ | Thông số chi tiết |
|---|---|
| **Vi điều khiển** | STM32F401CCU6 (WeAct Black Pill, ARM Cortex-M4F @ `84 MHz`, `256 KB` Flash = `128 KB` mã lệnh + `128 KB` Sector 5 NVM, `64 KB` SRAM) |
| **Hệ điều hành RTOS** | Zephyr RTOS `3.7.0` (3 luồng ứng dụng + ngắt DMA `16 kHz` kích phần cứng trễ `0 ns`, watchdog cứng `IWDG 8000 ms`) |
| **Nguồn điện** | Bus DC danh định `12 V` (dải hoạt động `9.0 - 15.5 V`, ngưỡng cắt cứng ISR OVP `18 V`), cầu chì `20 A`, `3x 1000 uF` tụ bus, nguồn `5 V` cách ly `L78M05CDT` |
| **Mạch nghịch lưu 3 pha** | `3x IRF4905` (P-channel kênh trên) + `3x IRF3205` (N-channel kênh dưới) vỏ TO-220, lái bởi `3x TC4428ACOA` (`10 Ohm` + `SS34` xả nhanh) |
| **Băm xung & Thời gian chết** | `16.000 kHz` SVPWM căn giữa (`ARR = 2625`, chu kỳ `62.5 us`) với thời gian chết phần cứng BDTR `1202 ns` (đã đo sạch tới `800 ns` sau sửa mạch) |
| **Đo lường dòng điện** | `4x INA240A1DR` (hệ số khuếch đại `20 V/V`) + `4x 2 mOhm` điện trở shunt (`3` shunt nối tiếp 3 pha `I_U/I_V/I_W` + `1` shunt tổng `I_Total`) = `40 mV/A` đặt tâm tại `VDDA/2` |
| **Đo điện áp & BEMF** | `4x` cầu phân áp `10k / 2.4k` (`U_12V`, `U_U`, `U_V`, `U_W`) + bộ so sánh 4 kênh `LM339DR` với điểm trung tính ảo hình sao `3x 10k` (`PB1/PB8/PB9`) |
| **Cảm biến vị trí từ tính** | Cảm biến từ `MT6701` 14-bit (độ phân giải `0.022°`) trên `I2C1` (`PB6/PB7`, `400 kHz`), đọc ở `2 kHz` kèm vòng khóa pha cơ `320 rad/s` + bộ ngoại suy `16 kHz` |
| **Giao tiếp máy tính** | USB Type-C CDC ACM nguyên bản (`PA11/PA12`), giao thức ASCII `*CRC8` + đường tắt `STOP` không độ trễ (tắt toàn bộ UART vật lý) |
| **Động cơ thử nghiệm chính** | A2212/13T `1000 KV` rotor ngoài (`12N14P`, `7` cặp cực, thực đo `Rs = 115 - 124 mOhm`, `Ls = 15 uH`, `psi_f = 915 - 959 uWb`) |
| **Động cơ thử nghiệm phụ** | EMAX `BL2826/06` rotor ngoài (đặt song song trên gá để so sánh khả năng kéo động cơ công suất lớn hơn) |

### Cấu trúc Thư mục Kho mã nguồn

| Thư mục | Nội dung & Vai trò |
|---|---|
| [`Hardware/`](Hardware/) | Dự án Altium Designer cho mạch ESC chính (`ESC_BTL_01122026`: sơ đồ nguyên lý, mạch in PCB, PDF, BOM, netlist, báo cáo DRC, bộ script DelphiScript tự động bố trí/đi dây) và mạch thử nghiệm nửa cầu độc lập (`DriverFET_04122026`). |
| [`Firmware/`](Firmware/) | Ba bộ firmware Zephyr RTOS `3.7.0` cho STM32F401CCU6 kèm kiểm thử đơn vị/mô phỏng SIL viết bằng C99 thuần và file Intel HEX biên dịch sẵn:<br>- [`esc_bringup_zephyr_f401`](Firmware/esc_bringup_zephyr_f401/) (`v1.0.0-zephyr-f401`): Kiểm thử phần cứng 4 giai đoạn<br>- [`esc_sensorless_zephyr_f401`](Firmware/esc_sensorless_zephyr_f401/) (`v2.5.0-sensorless-f401`): Điều khiển Sensorless 6-Step BEMF `20 kHz`<br>- [`esc_foc_zephyr_f401`](Firmware/esc_foc_zephyr_f401/) (`v3.9.1-foc-f401`): FOC `16 kHz`, Vị trí đa vòng, Anti-Cogging, Six-Step cổ điển, Scope, NVM, Nhạc Chime |
| [`Tools/`](Tools/) | Ứng dụng máy tính và các bộ kiểm thử tự động:<br>- [`esc_gui_demo/`](Tools/esc_gui_demo/): **BLDC ESC Demo Studio** (.NET 10 Avalonia UI + Skia + 28 bài kiểm thử xUnit/Headless UI)<br>- [`esc_debug_gui/`](Tools/esc_debug_gui/): **Hardware Bring-Up & Debug GUI** (Python PyQt6 + `pyqtgraph` + 20 bài kiểm thử pytest & đối chiếu chéo C99) |
| [`3D_Print/ESC_A2212_MT6701_Stand/`](3D_Print/ESC_A2212_MT6701_Stand/) | Mã nguồn CAD tham số CadQuery, file STL/STEP, 3 bàn in `.3mf` sẵn sàng cho Bambu Lab A1 (0 g support), hướng dẫn lắp ráp, và báo cáo kiểm chứng cho bộ gá 2 tầng + thước đo góc 360°. |
| [`Data/`](Data/) | 13 chiến dịch đo thực nghiệm và kiểm chứng SIL theo trình tự thời gian (từ `2026-12-06` Sensorless `v2.4` đến `2026-12-08` FOC `v3.9.1` đối chiếu Six-Step cổ điển), gồm đầy đủ file CSV thô, tóm tắt JSON, script Python vẽ đồ thị và hơn 60 biểu đồ. |
| [`Media/`](Media/) | Ảnh chụp phần cứng thật (mặt trên/dưới PCB, khung gá 2 tầng, góc khóa 0°/270°, động cơ A2212 & EMAX), video MP4 demo thực tế + ảnh động GIF tóm tắt, ảnh PNG sơ đồ nguyên lý, và ảnh chụp giao diện GUI (`Media/gui/`). |

---

## 2. Thiết kế Phần cứng (`ESC_BTL_01122026` & `DriverFET_04122026`)

Bo mạch điều khiển chính (`ESC_BTL_01122026`, kích thước `150 x 200 x 1.6 mm`) được thiết kế trên Altium Designer tối ưu cho gia công mạch thủ công và thuận tiện chích que đo máy hiện sóng, với các đường mạch công suất đắp thiếc tăng tiết diện cùng bộ script DelphiScript tự động bố trí và đi dây (`Hardware/ESC_BTL_01122026/AutoLayout_Script/`). Một bo mạch thử nghiệm nửa cầu 1 pha độc lập (`Hardware/DriverFET_04122026/`) được chế tạo trước đó để kiểm chứng sườn xung đóng cắt `TC4428A` + `IRF4905/IRF3205` và thời gian chết trước khi hợp nhất đủ 3 pha.

### Phân tích Chi tiết Các khối Mạch

1. **Khối Nguồn vào & Nguồn Logic chống sụt áp:**
   - Nguồn `12V` DC đi qua cầu đấu `P1` (`TE 282837-2`), qua cầu chì `20 A` (`F1`) và điện trở shunt đo dòng tổng `R30` (`2 mOhm`) tới ba tụ hóa lọc bus `1000 uF` (`C24`, `C25`, `C26`) tạo thành đường nguồn `12V_MBUS`.
   - Đường nguồn nuôi logic tách từ `12V_MBUS` qua cặp diode Schottky cách ly `SS34` (`D7`, `D8`) nạp vào tụ dự trữ riêng `1000 uF` (`C27`) cấp cho ổn áp `5 V` `L78M05CDT` (`U8`), ngăn các cú sụt áp tức thời khi động cơ kéo dòng lớn làm reset vi điều khiển STM32F401.
   - Mass công suất (`MGND`) và mass tín hiệu/tương tự (`GND`) nối với nhau tại một điểm sao duy nhất qua điện trở cầu `0 Ohm` (`R35`).
2. **Mạch Nghịch lưu 3 Pha Bổ phụ & Khối Lái cổng:**
   - Mỗi nhánh pha ghép một MOSFET P-channel kênh trên `IRF4905` (`Q1`, `Q3`, `Q5`) với một MOSFET N-channel kênh dưới `IRF3205` (`Q2`, `Q4`, `Q6`).
   - Ba IC lái cổng đôi `1.5 A` `TC4428ACOA` (`U2`, `U5`, `U7`) dùng kênh đảo (`IN_A -> OUT_A`) điều khiển FET P kênh trên và kênh không đảo (`IN_B -> OUT_B`) điều khiển FET N kênh dưới, nhờ đó cả 6 chân PWM `TIM1` từ STM32 đều **tích cực mức CAO (Active-HIGH)** kèm điện trở kéo xuống `10k` (`R6`, `R7`, `R15`, `R16`, `R23`, `R24`) bảo đảm 6 MOSFET luôn khóa an toàn khi MCU đang reset.
   - Mỗi cực cổng Gate bố trí điện trở hạn dòng kích mở `10 Ohm` (`R2`, `R5`, `R11`, `R14`, `R20`, `R22`) mắc song song diode Schottky `SS34` (`D1 - D6`) để xả điện tích cổng đóng tắt nhanh, cùng các điện trở giữ khóa an toàn `10k` (`R1`, `R10`, `R19` kéo lên `12V_MBUS` và `R8`, `R17`, `R25` kéo xuống `MGND`).
3. **Đo dòng 3 Pha Nối tiếp & Dòng Tổng (`4x INA240A1DR`):**
   - Ba điện trở shunt pha nối tiếp `R4`, `R13`, `R21` (`2 mOhm` mỗi nhánh) mắc trực tiếp giữa điểm giữa mỗi nửa cầu MOSFET và đầu ra động cơ 3 pha (`J2`), cho phép tái tạo chính xác dòng pha liên tục trong suốt chu kỳ SVPWM.
   - Bốn IC khuếch đại đo dòng chống nhiễu PWM `INA240A1DR` (`U1`, `U3`, `U4`, `U6`, độ lợi `20 V/V`, `REF1 = 3V3`, `REF2 = GND` tạo mức nền `V_ref = VDDA / 2`) cho độ nhạy `40 mV/A` (dải đo hai chiều `~+-41 A`), lọc qua mạch RC `100 Ohm / 10 nF` (`f_c ~ 159 kHz`) đưa vào `PA0 - PA3`.
   - Cực tính đã xác minh theo sơ đồ nguyên lý: `I_Total` (`U6`) có chiều dương `+40 mV/A` (dòng chảy từ nguồn vào bus), còn ba kênh pha `I_U / I_V / I_W` (`U1`, `U3`, `U4`) mắc chiều `-40 mV/A` (điện áp giảm khi dòng chảy ra động cơ), được quy đổi chính xác trong firmware.
4. **Cầu phân áp, Điểm Trung tính Ảo & So sánh Cắt không BEMF (`LM339DR`):**
   - Các cầu phân áp `10k / 2.4k` kèm tụ lọc `10 nF` / `100 nF` chia tỷ lệ điện áp nguồn `12V_MBUS` (`PA4`, hệ số đúng `124 / 24 = 5.1667`) và điện áp 3 đầu pha `MOTOR_U/V/W` (`PA5 - PA7`).
   - Ba điện trở `10k` mắc hình sao (`R39`, `R40`, `R41`) tạo điểm trung tính ảo đưa vào ngõ vào đảo của IC so sánh 4 kênh `U9` (`LM339DR`, ngõ ra cực thu hở kéo lên `3V3` bằng `R36 - R38` `4.7k`), cấp tín hiệu `ZCD_U/V/W` vào `PB1`, `PB8`, `PB9`. Do `R39 - R41` mắc song song lên các cầu phân áp pha, hệ số khuếch đại xoay chiều vi sai cho bài toán bắt trớn BEMF không nguồn (Passive Flying-Start) đạt đúng giá trị giải tích `148 / 24 = 6.1667`.
5. **Cổng Encoder Từ tính (`J1`) & Chỉnh sửa Phần cứng Triệt Bắn thông (`2026-12-07`):**
   - Hàng chân `J1` đưa sẵn bus `I2C1` (`PB6 = SCL`, `PB7 = SDA`, `GND`, `3V3`) cho cảm biến từ 14-bit **MT6701** mà hoàn toàn không xung đột với các chân ZCD `LM339` (`PB1`, `PB8`, `PB9`).
   - Trong quá trình đo mạch thật, Pha W tồn tại vòng hồi tiếp mass `MGND` hình chữ U dài `~18 cm` gây nảy mass và bắn thông khi thời gian chết thấp hơn `2600 ns`. Việc hàn thêm dây câu `MGND` trực tiếp dài `~2 cm` (`U7.3 / C13-C14` tới `Q6.3`) kèm tụ lọc nguồn cục bộ ngay sát `Q5.3 - Q6.3` đã triệt tiêu 100% xung bắn thông xuống tận mức thời gian chết `800 ns` (xem Mục 6, Vấn đề 1).

### Bảng Sơ đồ Chân Đã Xác minh (`ESC_BTL_01122026.NET`)

| Chức năng | Chân STM32F401 | Ngoại vi / Tín hiệu | Kết nối trên Mạch thật |
|---|---|---|---|
| **PWM Kênh trên (U, V, W)** | `PA8`, `PA9`, `PA10` | `TIM1_CH1/2/3` (AF1, Active-HIGH) | `U2.2`, `U5.2`, `U7.2` (`TC4428A` kênh đảo -> `IRF4905`) |
| **PWM Kênh dưới (U, V, W)** | `PB13`, `PB14`, `PB15` | `TIM1_CH1N/2N/3N` (AF1, Active-HIGH) | `U2.4`, `U5.4`, `U7.4` (`TC4428A` không đảo -> `IRF3205`) |
| **Dòng 3 Pha & Dòng Tổng** | `PA0`, `PA1`, `PA2`, `PA3` | `ADC1_IN0..IN3` (`15 cycles`) | `U1`, `U3`, `U4`, `U6` (`INA240A1DR`, `40 mV/A`, `PA0` dùng chung nút `KEY` Black Pill) |
| **Điện áp Bus & 3 Pha** | `PA4`, `PA5`, `PA6`, `PA7` | `ADC1_IN4..IN7` (`15 cycles`) | Cầu phân áp `10k / 2.4k` cho `U_12V`, `U_U`, `U_V`, `U_W` |
| **Ngõ ra So sánh BEMF ZCD** | `PB1`, `PB8`, `PB9` | Ngõ vào số GPIO | `U9` (`LM339DR`) `ZCD_U`, `ZCD_V`, `ZCD_W` (kéo lên `3V3` qua `4.7k`) |
| **Cảm biến Từ MT6701** | `PB6`, `PB7` | `I2C1_SCL`, `I2C1_SDA` (AF4, `400 kHz`) | Header `J1` (`J1.1=SCL`, `J1.2=SDA`, `J1.3=GND`, `J1.4=3V3`) |
| **Giao tiếp USB Máy tính** | `PA11`, `PA12` | `USB_OTG_FS` (`DM`, `DP`) | USB-C CDC ACM nguyên bản (tắt toàn bộ UART vật lý) |
| **Đèn LED Trạng thái** | `PC13` | Ngõ ra GPIO (Active-LOW) | Đèn LED trạng thái có sẵn trên WeAct Black Pill |

### Sơ đồ Nguyên lý, Mạch in PCB & Ảnh Chụp Phần cứng Thật

![Sơ đồ nguyên lý đầy đủ ESC_BTL_01122026](Media/hardware_schematic_esc_btl_01122026.png)

| Bản vẽ Đi dây PCB Tự động trên Altium (`ESC_BTL_01122026`) | Tối ưu độ rộng đường mạch mặt đáy 2 lớp |
|---|---|
| ![Bản vẽ đi dây tự động ESC](Hardware/ESC_BTL_01122026/AutoLayout_Script/routed_preview.png) | ![So sánh tối ưu đi dây mặt đáy](Hardware/ESC_BTL_01122026/AutoLayout_Script/Bottom_2Layer_Pro_Preview.png) |

| Mặt dưới PCB thực tế (STM32F401, 6x MOSFET TO-220, 4x Shunt) | Toàn cảnh Bộ gá 2 Tầng nhìn từ trên xuống |
|---|---|
| ![Mặt dưới mạch ESC thực tế](Media/1796993192976_130933701023947942_7836782918310338998_457ac1d212e96ed14d8dfe761c2361fb.jpg) | ![Nhìn từ trên xuống bộ gá 2 tầng](Media/1796993193065_130933701023947942_7836782918310338998_4a3881ba67d6e13310dc3968168486c7.jpg) |

| Động cơ thử nghiệm chính - A2212/13T 1000KV (12N14P, 7 PP) | So sánh động cơ phụ - EMAX BL2826/06 & A2212 |
|---|---|
| ![Động cơ A2212 1000KV](Media/1796571627675_130933701023947942_7836782918310338998_2f231abd05f3e2c36ab873a01a24fdac.jpg) | ![EMAX BL2826 và A2212 trên gá](Media/1797047411493_130933701023947942_7836782918310338998_f17497ecbf5d70710d80a8ceb22fefb8.jpg) |

---

## 3. Bộ gá Thử nghiệm 2 Tầng In 3D & Thước đo góc 360°

Để thực hiện các phép đo FOC có cảm biến và điều khiển vị trí có độ lặp lại cao mà không bị nhiễu điện từ (EMI) làm sai lệch đường truyền I2C hoặc cảm biến từ, một khung gá mô-đun bắt vít được thiết kế tham số bằng **CadQuery** (`3D_Print/ESC_A2212_MT6701_Stand/`), đã kiểm chứng tự động `0.00 mm³` va chạm hình học BRep và cắt lớp `0 g` support trên Bambu Studio cho máy in **Bambu Lab A1** (vòi phun `0.4 mm`, nhựa PETG/PLA).

- **Tầng dưới (Ray trượt gá mạch ESC `150 x 200 x 1.6 mm`):** Nâng đáy board ESC lên cao `50.0 mm` khỏi mặt bàn giúp bo STM32F401 Black Pill gắn mặt dưới, đầu nạp ST-Link SWD và cáp USB-C hoàn toàn thông thoáng, đồng thời hạ thấp thành ray `65 mm` phía cửa trước để né trọn 3 tụ hóa bus lớn và bó dây nguồn DC.
- **Tầng trên (Cách ly EMI & Khe hở từ MT6701 chính xác):** Tách cụm động cơ A2212 + cảm biến MT6701 lên cao `81.4 mm` so với mặt trên PCB ESC (`90.7 mm` tới đỉnh chip SOP-8), đồng thời tách riêng 2 khe luồn dây dọc hai trụ trái/phải (`>160 mm` khoảng cách): dây công suất 3 pha đi theo trụ phải (`+X`) và dây tín hiệu `I2C1` đi theo trụ trái (`-X`). Khe hở từ danh nghĩa giữa đáy nam châm xuyên tâm trên trục motor và chip MT6701 đạt đúng **`1.10 mm`** (nằm đúng tâm dải làm việc `0.5 - 2.0 mm`), kèm sẵn các tấm đệm tinh chỉnh `+0.5 mm` và `+1.0 mm`.
- **Bộ đo góc 360° (Bàn in 3):** Vành thước chia độ 360° nổi (`10°` vạch nhỏ, `30°` vạch lớn, số nổi `0 / 90 / 180 / 270` theo chiều CCW khớp hoàn toàn với la bàn GUI) kết hợp bộ kim chỉ góc cân bằng động lắp trực tiếp trục `Ø3.17 mm` (`CoM < 0.004 mm` với 3 cỡ lỗ ép tay: `3.22`, `3.30`, `3.38 mm`).

| Ảnh dựng CAD 4 góc cụm lắp ráp hoàn chỉnh | Mặt cắt kiểm chứng khe hở từ MT6701 1.10 mm | Thiết kế Vành thước 360° & Kim cân bằng động |
|---|---|---|
| ![Ảnh dựng CAD 4 góc](3D_Print/ESC_A2212_MT6701_Stand/preview/01_Tong_The_Lap_Rap_4_Goc.png) | ![Mặt cắt cụm A2212 và MT6701](3D_Print/ESC_A2212_MT6701_Stand/preview/02_Mat_Cat_Cum_A2212_MT6701.png) | ![Bộ kim chỉ góc và thước 360](3D_Print/ESC_A2212_MT6701_Stand/preview/06_Bo_Kim_Va_Thuoc_Do_Goc_360.png) |

| Kiểm chứng Giữ góc Thực tế trên Mạch thật - Gốc 0° Home | Kiểm chứng Giữ góc Thực tế trên Mạch thật - Đích 270° |
|---|---|
| ![Kim chỉ góc thực tế tại 0 độ](Media/1796714655241_130933701023947942_7836782918310338998_3858fb148157022fec9b9c5f77fca812.jpg) | ![Kim chỉ góc thực tế tại 270 độ](Media/1796714969284_130933701023947942_7836782918310338998_7e70d55563fcfbf78433c665d85c66ba.jpg) |

---

## 4. Kiến trúc Firmware (Bộ 3 Firmware Zephyr RTOS 3.7.0)

Cả ba bộ firmware đều áp dụng cùng một **kiến trúc phân tách 3 tầng** sạch sẽ, phục vụ trực tiếp cho phát triển hướng kiểm thử (TDD) và mô phỏng phần mềm trong vòng kín (SIL) ngay trên máy tính:

- **`core/` (Mã C99 thuần độc lập phần cứng):** Chứa toàn bộ thuật toán điều khiển, bảng tra toán học LUT, các bộ quan sát góc, bộ đệm Scope, bộ mã hóa Flash NVM, máy trạng thái bảo vệ an toàn, và trình phân tích giao thức ASCII `*CRC8`. Biên dịch trực tiếp trên PC với cờ nghiêm ngặt `-std=c99 -O2 -Wall -Wextra -Werror` chạy cùng mô hình động cơ PMSM 3 pha thời gian liên tục.
- **`drivers/` (Trình điều khiển STM32F401 LL/HAL & Zephyr):** Khởi tạo `TIM1` băm xung bù căn giữa có thời gian chết phần cứng BDTR, chuỗi kích phần cứng `TIM1 OC4REF -> TIM2 One-Pulse -> ADC1 + DMA2_Stream0`, trình đọc `I2C1` MT6701 gắn dấu thời gian chu kỳ CPU `DWT`, trình ghi xóa Flash Sector 5 NVM, và lớp truyền nhận USB-C CDC ACM nguyên bản.
- **`app/` & `src/main.c` (Điều phối Zephyr RTOS):** Lập lịch đa luồng tiền định, nuôi watchdog cứng `IWDG`, truyền dữ liệu Scope không khóa ngắt, và xử lý đường tắt dừng khẩn cấp không độ trễ.

### Tiến hóa qua 3 Kho Firmware

| Dự án Firmware | Phiên bản | Chiến lược Điều khiển | Tính năng Nổi bật |
|---|---|---|---|
| [`esc_bringup_zephyr_f401`](Firmware/esc_bringup_zephyr_f401/) | `1.0.0-zephyr-f401` | Kiểm thử phần cứng (GĐ 1 - 4) | Đọc chỉ-đọc 8 kênh ADC + `VREFINT` + `LM339` ZCD, hiệu chuẩn `CAL_ZERO`, kiểm thử FET đơn và cặp chéo loại trừ lẫn nhau, quét dead-time PWM `TIM1`, quay thử 6 bước vòng hở chậm |
| [`esc_sensorless_zephyr_f401`](Firmware/esc_sensorless_zephyr_f401/) | `2.5.0-sensorless-f401` | Sensorless 6-Step BEMF `20 kHz` | Băm xung siêu âm `20 kHz` `TIM1` lấy mẫu ZCD trong cửa sổ PWM-ON (`~75%`), `TIM2` 32-bit `1 MHz` chuyển mạch chính xác từng micro-giây (`ALIGN -> RAMP -> CLOSED`), che nhiễu flyback `20%`, khởi động Lean V/f + Phase-Pull Handover, Speed PI tối ưu IMC (`Kp=28, Ki=145, Adv=10°`), bảo vệ 2 tầng OCP & kẹt trục |
| [`esc_foc_zephyr_f401`](Firmware/esc_foc_zephyr_f401/) | `3.9.1-foc-f401` | FOC `16 kHz` + Vị trí Đa vòng + Six-Step Cổ điển | FOC FPU chính xác đơn hoàn chỉnh (`128,292 / 131,072 B` Flash), 4 nguồn ước lượng góc (`Ortega`, `SMO`, `Hybrid`, `MT6701`), điều khiển vị trí `16 kHz` + Feed-Forward + bảng Anti-Cogging 256 bin, Six-Step điều khiển áp cổ điển (`Pos P -> Speed PI -> Duty`), Tự nhận dạng Auto-ID v2 (`Rs/Ls/psi_f/DT`), Bắt trớn thụ động Flying-Start, chống bơm áp ngược Bus-Pumping OVP, Quá điều chế (`104%`) + Giảm từ thông Field Weakening, Scope `16 kHz`, Flash Sector 5 NVM, Nhạc khởi động 3 bè |

### Kiến trúc Thời gian Thực & Ngân sách Ngắt trên FOC `v3.9.1`

| Ngữ cảnh / Luồng | Tần số & Độ ưu tiên | Ngân sách Thời gian & Vai trò |
|---|---|---|
| **Chuỗi Kích Phần cứng** (`TIM1_OC4REF -> TIM2_OPM -> ADC1`) | `16.000 kHz` (Phần cứng, trễ `0 ns`) | Tự động kích quét `ADC1 + DMA2_Stream0` 8 kênh (`10.29 us`) đúng vào tâm vùng vector không `(0,0,0)` yên tĩnh, tốn `0` ngắt CPU `TIM1_CC` trong chế độ FOC. |
| **Ngắt `DMA2_Stream0`** (`on_foc_dma_isr_active`) | `16.000 kHz` (Zephyr ưu tiên `0`, cao hơn `OTG_FS` ưu tiên `5`) | Thực thi trọn vẹn trong cửa sổ `52.2 us` giữa hai lần quét (`28.7 us` trung bình / `34.9 us` cực đại ở chế độ Vị trí MT6701, `27.7 - 38.9 us` ở các bộ quan sát không cảm biến, `0` lần tràn). Chạy cắt bảo vệ cứng `62.5 us` (`>20 A` / `>18 V`), Clarke/Park, ước lượng góc hoặc ngoại suy MT6701 `16 kHz`, vòng dòng d-q PI (`350 Hz` băng thông), bù dead-time/H6-PR, SVPWM (`[5%, 95%]` / `104%` OVM) hoặc chuyển mạch Six-Step cổ điển, và đẩy mẫu Scope không khóa ngắt. |
| **Luồng `esc_ctrl`** | Đọc MT6701 `2.000 kHz` (`500 us`) / An toàn & Speed PI `200 Hz` (`5 ms`) (ưu tiên `2`) | Đọc cảm biến `MT6701` qua `I2C1` (`400 kHz`) kèm đóng dấu chu kỳ `DWT->CYCCNT` (dò lại `10 Hz` nếu chưa cắm cảm biến), đánh giá máy trạng thái bảo vệ OCP/UVP/OVP/watchdog/stall, chạy vòng ngoài Speed PI + DOB + bộ sinh quỹ đạo (`200 Hz`), xử lý lệnh USB, và nuôi watchdog `IWDG 8000 ms`. |
| **Luồng `usb_rx`** | Kích theo sự kiện (ưu tiên `4`) | Kiểm tra khung ASCII `*CRC8` và thực thi **đường tắt E-STOP `STOP` không độ trễ**, cắt trực tiếp bit `TIM1->BDTR.MOE` và ép 6 chân Gate về mức THẤP. |
| **Luồng `telem_led`** | `20 - 50 Hz` (`STREAM,<ms>`) / `200 Hz` (`TRJ`) (ưu tiên `6`) | Phát các khung giám sát `TEL`, `FOC`, `TRJ`, xả bộ đệm Scope 512 mẫu (`CAP,...`) có điều tiết băng thông không dùng `irq_lock()`, và điều khiển nhấp nháy LED `PC13`. |

### Chuỗi Xử lý Điều khiển & Ước lượng trên FOC `v3.9.1`

```mermaid
flowchart LR
    subgraph OUTER["Các vòng Chuyển động Ngoài (Quỹ đạo 200 Hz / Vị trí 16 kHz)"]
        TRAJ["Bộ sinh Quỹ đạo (Hình thang / Hình sin / Bước nhảy)"]
        POS["Vòng Vị trí PID 16 kHz + Bù trước Vận tốc/Mô-men/Gia tốc (FF)"]
        COG["Bảng bù Anti-Cogging 256-Bin Tự học"]
        SPD["Speed PI + Bộ quan sát Nhiễu tải (DOB 15 Hz) + Chặn Bơm áp Bus"]
    end

    subgraph INNER["Vòng Dòng điện FOC 16 kHz (FPU Chính xác đơn)"]
        CLARKE["Clarke 3-Shunt khử thứ tự không + Park"]
        PI_DQ["Vòng dòng d-q PI tách kênh (Băng thông 350 Hz) + Giảm từ thông FW"]
        COMP["Bù Dead-Time theo dòng đặt + Bộ lọc Cộng hưởng H6-PR"]
        INVPARK["Park ngược + Bù trễ pha số (1.0*we*Ts)"]
        SVPWM["SVPWM 7 đoạn Min-Max (Tuyến tính 90% / Lục giác OVM 104%)"]
    end

    subgraph SIXSTEP["Chế độ Six-Step Điều áp Cổ điển Tích hợp (STEP6_TRAJ)"]
        S6CTRL["Pos P -> Speed PI -> Duty áp hở dòng (Không FF, Không LUT)"]
        S6COMM["Chuyển mạch 120 độ 6 Sector theo MT6701 (42 bước/vòng)"]
    end

    subgraph ANGLE["Ước lượng Góc & Tốc độ Rotor"]
        EST["Không cảm biến - Ortega / SMO / Hybrid + Vòng khóa pha PLL"]
        MT["Có cảm biến - MT6701 I2C1 2 kHz + Mech-PLL 320 rad/s + Ngoại suy 16 kHz"]
    end

    TRAJ --> POS
    POS -->|"Chế độ FOC"| PI_DQ
    COG -->|"Iq_cog(theta_m)"| PI_DQ
    SPD -->|"Iq_ref"| PI_DQ
    CLARKE --> PI_DQ
    PI_DQ --> COMP
    COMP --> INVPARK
    INVPARK --> SVPWM
    SVPWM -->|"TIM1 CCR1/2/3 (1202 ns DT)"| PLANT["Nghịch lưu 3 pha + Động cơ A2212"]
    TRAJ -->|"Chế độ Đối chiếu 6-Step"| S6CTRL
    S6CTRL --> S6COMM
    S6COMM --> PLANT
    PLANT -->|"Ia, Ib, Ic, Vbus"| CLARKE
    PLANT -->|"I_ab, V_ab"| EST
    PLANT -->|"Góc 14-Bit"| MT
    EST --> CLARKE
    MT --> CLARKE
    MT --> POS
    MT --> S6COMM
```

### Máy Trạng thái Firmware (`15` Trạng thái) & Ma trận Bảo vệ

- **Các trạng thái FOC (`esc_foc_state_t`):** `0: IDLE`, `1: OPEN_VQ`, `2: ALIGN`, `3: IF_RAMP`, `4: CLOSED_IQ`, `5: CLOSED_RPM`, `6: IDENT_RS` (nhận dạng 2 điểm `Rs` + dead-time + DFT `2 kHz` đo `Ls`), `7: ALIGN_ENC` (tự động dò gốc điện và chiều quay MT6701), `8: FLYING_START` (bắt trớn BEMF thụ động), `9: IDENT_FLUX` (đo từ thông động `psi_f`), `10: CLOSED_POS` (điều khiển vị trí đa vòng `16 kHz`), `11: ID_SQUARE` (xung vuông dòng trục d `100 Hz`), `12: STEP6_POS` (quỹ đạo Six-Step điều áp cổ điển), `13: CAL_COGGING` (tự học bảng Anti-Cogging 256 bin 2 lượt CW+CCW trong `8.75 s`), `14: CHIME` (nhạc đa âm 3 bè vector quay phát qua cuộn dây động cơ).
- **Mặt nạ Lỗi Chốt cứng 8-Bit (`fault_mask`):**
  - `0x01 OCP_TOTAL` | `0x02 OCP_PHASE` (cắt cứng tức thời `62.5 us` tại `>20 A` hoặc lọc `3 x 5 ms = 15 ms` quá dòng liên tục tại `I_max = 10 A`)
  - `0x04 UVP` (`< 9.0 V`) | `0x08 OVP` (`> 15.5 V` có lọc, `> 18.0 V` cắt cứng tức thời `62.5 us` ngay trong ISR)
  - `0x10 WATCHDOG` (mất nhịp tim `600 ms` từ máy tính khi động cơ đang chạy) | `0x20 SHOOT_THROUGH_REQ` (khóa liên động kiến trúc từ chối mọi yêu cầu kích đồng thời HI+LO)
  - `0x40 SENSOR` (tràn ADC/DMA hoặc rút nóng dây I2C MT6701 cắt nghịch lưu trong `62.5 us`) | `0x80 STALL` (mất khóa bộ quan sát hoặc kẹt rotor)

### Tóm tắt Giao thức USB-C CDC ACM (`*CRC8`)

Mọi lệnh sử dụng chuỗi ASCII kết thúc bằng `*<HEX_CRC8>\n` (riêng lệnh `STOP` trần được chấp nhận trực tiếp không cần CRC để dừng khẩn cấp tức thời):

| Nhóm Lệnh | Các Lệnh Chính | Chức năng |
|---|---|---|
| **Hệ thống & Tương thích Bring-Up** | `PING`, `INFO`, `STOP`, `CLEAR`, `CAL_ZERO`, `LIMIT`, `STREAM`, `PHASE`, `PAIR`, `PWM`, `STEP6` | Nhịp tim, đọc thông tin firmware, E-STOP, xóa lỗi, hiệu chuẩn `0 A` INA240, đặt ngưỡng an toàn, và chẩn đoán GĐ 1 - 4 |
| **Điều khiển FOC Cốt lõi** | `FOC_OPEN`, `FOC_IQ`, `FOC_RPM`, `FOC_CFG`, `FOC_PI`, `FOC_ADV`, `FOC_V4`, `FOC_V5` | Quay vòng hở SVPWM, vòng kín mô-men/tốc độ (`1=Ortega, 2=MT6701, 3=SMO, 4=Hybrid`), tinh chỉnh thông số động cơ/PI/DOB/OVM/FW/DT/H6 |
| **Tự nhận dạng & Encoder** | `FOC_IDENT`, `FOC_IDENT_FLUX`, `FOC_GET_ID`, `FOC_ALIGN`, `ENC_INFO` | Tự nhận dạng `Rs/Ls/DT`, từ thông động `psi_f`, truy vấn MT6701 14-bit, và căn chỉnh gốc 0 điện/chiều quay |
| **Vị trí, Quỹ đạo & Anti-Cogging** | `FOC_POS`, `FOC_POS_ZERO`, `FOC_HOME_SET`, `FOC_HOME_INFO`, `FOC_POS_CFG`, `FOC_POS_INFO`, `FOC_TRAJ`, `STEP6_TRAJ`, `FOC_CAL_COGGING`, `FOC_COG_EN`, `FOC_COG_INFO`, `FOC_COG_GET` | Điều khiển vị trí đa vòng CCW, gốc `Home 0°` lưu bền vững, chạy quỹ đạo Hình thang/Hình sin/Bước nhảy (FOC đối chiếu 6-Step cổ điển), và tự học/đọc bảng Anti-Cogging 256 bin |
| **Chẩn đoán, Flash NVM & Nhạc** | `FOC_ID_SQ`, `FOC_CAP`, `FOC_CAP_STAT`, `FOC_CAP_GET`, `FOC_CAP_DUMP`, `FOC_PERF`, `FOC_SAVE`, `FOC_LOAD`, `FOC_NVM_RESET`, `FOC_CHIME`, `FOC_BOOTSONG` | Đo xung vuông `Id 100 Hz`, Scope 512 mẫu `16 kHz` / `8 kHz` (`THETA0`/`STEP`, `1x - 8x`), đo tải ISR bằng DWT, lưu tải Flash Sector 5, và phát/chọn nhạc khởi động 3 bè |
| **Các Luồng Telemetry** | `TEL,...`, `FOC,...`, `TRJ,...`, `CAP,...` | Khung đo mạch/FOC `20 - 50 Hz`, luồng quỹ đạo đồng bộ `200 Hz`, và khung mẫu máy hiện sóng `16 kHz` |

---

## 5. Phần mềm Giao diện Điều khiển & Giám sát (GUI)

### 5.1 BLDC ESC Demo Studio (`Tools/esc_gui_demo` - .NET 10 + Avalonia UI + Skia)

`EscDemoStudio` là ứng dụng desktop hiện đại chủ lực được thiết kế theo phong cách sáng Swiss Cool Slate tối giản, không thanh cuộn tràn ở vỏ chính trên màn hình `1280 x 720`, hỗ trợ 100% giao thức `v3.9.1-foc-f401`, và tích hợp sẵn bộ mô phỏng vật lý `MOCK_SIM` phục vụ demo ngoại tuyến cũng như kiểm thử giao diện tự động Avalonia Headless E2E (đạt `28/28` test).

- **Thanh An toàn Toàn cục (TopBar):** Tự động quét cổng USB-C COM (`115200` baud, `*CRC8`) hoặc `MOCK_SIM`, chọn tải động cơ & điện áp bus giả lập, nhãn trạng thái chế độ/lỗi trực quan, nút `Xóa lỗi`, và nút **`E-STOP [SPACE]`** cắt khẩn cấp luôn hiển thị.
- **Thanh Điều khiển Bên trái (Control Rail):**
  1. **Thẻ Hiệu chuẩn Tự động 5 bước (có thể thu gọn):** Chạy tuần tự `CAL_ZERO -> FOC_IDENT (Rs/Ls/DT) -> FOC_IDENT_FLUX -> ENC_INFO -> FOC_ALIGN`, kèm các nút thao tác trực tiếp `Align MT6701`, `Lưu Flash`, và `Tải Flash`.
  2. **4 Chế độ Vận hành:** Tốc độ (`FOC_RPM`), Vị trí đa vòng (`FOC_POS`), Mô-men (`FOC_IQ`), và Vòng hở SVPWM (`FOC_OPEN`), cho phép chọn đủ 4 nguồn góc (`MT6701`, `Hybrid`, `SMO`, `Ortega`) và chiều quay `+ CCW / - CW` khớp đồng bộ với mặt thước 3D.
- **5 Tab Làm việc Chuyên biệt:**
  1. **Giám sát 20 Hz:** Bốn đồ thị Skia tách biệt (Tốc độ thực/đặt RPM, Dòng nguồn `I_Total`, Điện áp nguồn `V_bus`, Dòng mô-men `Iq` thực và đặt).
  2. **Vị trí 360°:** La bàn 360° chiều CCW vẽ bằng Skia (`0°` Đông, `90°` Bắc, `180°` Tây, `270°` Nam) hỗ trợ click/kéo trực tiếp để đặt góc, các nút góc nhanh đơn vòng/đa vòng (`-360°`, `+360°`, `+1080°`), chuỗi tự động `Demo 0-90-180-270-0`, nút `Đặt Home 0°` bền vững, và 2 đồ thị bám góc cùng sai số.
  3. **Quỹ đạo & 6-Step:** Chạy quỹ đạo `200 Hz` Hình thang / Hình sin / Bước nhảy so sánh trực tiếp **FOC (`FF=0%` vs `FF=100%` + Anti-Cogging)** với **Six-Step điều áp cổ điển (`Pos P -> Speed PI -> Duty`)**, tự học và vẽ bản đồ Anti-Cogging 256 bin kèm phân tích hài không gian 12N14P (`bậc 14 / 12 / 36`), và cập nhật tự động bảng đối chiếu A/B.
  4. **Scope & FFT 16 kHz:** Chụp 512 mẫu tốc độ cao có cơ chế tự động bù mẫu rơi (`FOC_CAP_GET`) với hai chế độ: **3 pha & FFT** (`Iu`, `Iv`, `Iw` kèm trung bình hóa đồng pha `1x/2x/4x/8x` `THETA0` + phổ Hann FFT `0 - 4 kHz` hiển thị `THD / f1 / H5 / H7`) và **Bước dòng `Id` (`FOC_ID_SQ`)** (đo thời gian lên `10 - 90%` `t_r`, vọt lố, kiểm tra tách kênh `Iq`, `Vd`, `Iu`, và thời gian thực thi ISR).
  5. **Thông số & Tiện ích:** Hai bảng thông số vận hành & hiệu chuẩn chỉ đọc, trình phát thử & chọn bài khởi động **Chime** đa âm 3 bè, quản lý **Flash Sector 5 NVM**, đo tải ISR 0V (`FOC_PERF 2`), và bộ tinh chỉnh trực tiếp `Position PID`.

> **Ghi chú minh bạch:** Các ảnh chụp giao diện `EscDemoStudio` bên dưới được kết xuất ở độ phân giải `1280 x 720` từ bộ kiểm thử tự động Avalonia Headless E2E chạy với mô hình vật lý tích hợp `MOCK_SIM (v3.9.1-foc-f401-sim)`. Toàn bộ các đồ thị kiểm chứng phần cứng trong Mục 6 đều là dữ liệu đo thực tế 100% trên mạch thật qua cổng `COM23`.

| Tab 1 - Giám sát 20 Hz (Điều khiển Tốc độ FOC) | Tab 2 - La bàn Vị trí 360° CCW & Đáp ứng Đa vòng |
|---|---|
| ![EscDemoStudio Tab 1 Giám sát 20 Hz](Media/gui/esc_demo_tab1_live_monitor.png) | ![EscDemoStudio Tab 2 Vị trí 360](Media/gui/esc_demo_tab2_position_360.png) |

| Tab 3 - Quỹ đạo & Bảng So sánh A/B với Six-Step Cổ điển | Tab 3 - Bản đồ Anti-Cogging 256-Bin Tự học & Phổ Hài |
|---|---|
| ![EscDemoStudio Tab 3 Quỹ đạo và A/B](Media/gui/esc_demo_tab3_trajectory_ab.png) | ![EscDemoStudio Tab 3 Bản đồ Anti-Cogging](Media/gui/esc_demo_tab3_anticogging_lut.png) |

| Tab 4 - Scope Dòng 3 Pha 16 kHz & Phổ Hann FFT | Tab 4 - Đáp ứng Bước Dòng trục d (`Id`) 16 kHz |
|---|---|
| ![EscDemoStudio Tab 4 Scope 3 Pha FFT](Media/gui/esc_demo_tab4_scope_3ph_fft.png) | ![EscDemoStudio Tab 4 Bước dòng Id](Media/gui/esc_demo_tab4_scope_id_step.png) |

| Tab 5 - Thông số Chi tiết, Nhạc 3 Bè Chime, Flash NVM & Position PID |
|---|
| ![EscDemoStudio Tab 5 Thông số và Tiện ích](Media/gui/esc_demo_tab5_utilities.png) |

### 5.2 Ứng dụng Kiểm thử Phần cứng & Gỡ lỗi Kỹ thuật (`Tools/esc_debug_gui` - Python PyQt6 + `pyqtgraph`)

Cho mục đích kiểm thử bring-up cấp thấp, đo từng MOSFET riêng lẻ và phát triển thuật toán Sensorless 6-Step, dự án cung cấp phần mềm gỡ lỗi 6 tab viết bằng PyQt6 với đồ thị thời gian thực `pyqtgraph`, danh sách kiểm tra bring-up tương tác (GĐ 0 - 6), cửa sổ dòng lệnh ASCII+CRC8 thô, xuất file CSV, chuyển đổi giao diện sáng/tối, và bộ mô phỏng `MOCK_SIM` đã đối chiếu chéo với mã nguồn C99 (đạt `20/20` pytest).

![Giao diện PyQt6 Kiểm thử Phần cứng và Gỡ lỗi (MOCK_SIM)](Media/gui/esc_debug_gui_pyqt6.png)

---

## 6. Các Vấn đề Kỹ thuật Thực tế đã Chẩn đoán, Xử lý & Bằng chứng Thực nghiệm

Mỗi nâng cấp phần cứng và thuật toán trong dự án đều xuất phát từ một vấn đề vật lý thực tế đo được trực tiếp trên bo mạch tự gia công (`ESC_BTL_01122026`, `COM23`) và động cơ **A2212 1000KV**. Các đồ thị thực nghiệm dưới đây trình bày rõ từng vấn đề và chứng minh hiệu quả của giải pháp đã áp dụng.

### Vấn đề 1 - Bắn thông (Cross-Conduction) tại Pha W do Vòng Mass Cảm kháng trên PCB Tự gia công

- **Hiện tượng quan sát (`2026-12-07`, trước sửa mạch):** Khi chạy thử `FOC_OPEN 1000 mV`, Pha W xuất hiện 6 xung bắn thông nghiêm trọng (`I_Total` vọt tới `+15.25 A`, `I_W` giật xuống `-20.45 A`, `V_bus` sụt từ `12.0 V` còn `10.44 V`), đồng thời khi quét thời gian chết xuống dưới `2600 - 2800 ns` dòng tiêu thụ tổn hao bắn thông tăng vọt lên `183 - 732 mA`.
- **Nguyên nhân gốc:** Đường hồi mass công suất `MGND` của Pha W từ chân IC lái cổng `U7.3 / C13-C14` về chân nguồn MOSFET dưới `Q6.3` đi vòng chữ U dài `~18 cm` trên mạch một lớp, tạo độ tự cảm vòng gây nảy mass kích mở nhầm `Q6` trong quá trình chuyển mạch `Q5`.
- **Giải pháp phần cứng:** Hàn dây câu `MGND` ngắn trực tiếp dài `~2 cm` nối thẳng `U7.3 / C13-C14` tới `Q6.3` và bổ sung tụ lọc nguồn cục bộ `12V_MBUS - MGND` ngay sát chân `Q5.3 - Q6.3`.
- **Kết quả kiểm chứng sau sửa mạch:** Triệt tiêu hoàn toàn `0` xung bắn thông ngay cả khi dòng pha đạt `7.50 A` (`V_bus = 12.013 - 12.044 V`, `I_Total = 325 - 350 mA` ở `1000 mV`), đồng thời kéo sàn thời gian chết sạch của phần cứng từ `3000 ns` xuống tới **`800 ns`** (`I_Total = 42.2 mA`), cho phép thiết lập thời gian chết danh định `1202 ns` với biên an toàn `+50%`.

### Vấn đề 2 - Khóa Tốc độ Ảo do Sụt áp Dead-Time (`~1340 RPM`), Sập Nguồn do Bơm áp ngược & Giới hạn Dải tốc độ

- **Hiện tượng quan sát (`v2.4 -> v3.2`):**
  1. Sụt áp dead-time ở mức `3000 ns` (`816 mV`) chưa được trừ khỏi đầu vào bộ quan sát nên trùng pha với dòng `I_q` và đóng vai trò như sức phản điện động ảo, khiến bộ quan sát Ortega ở `v3.1` khóa giả tại `~1340 RPM` với dòng `6 A`.
  2. Khi giảm tốc nhanh (`5000 -> 2500 RPM`) trên bộ nguồn adapter `12 V` không hấp thụ năng lượng hãm, năng lượng tái sinh bơm ngược làm nguồn kích bảo vệ hiccup sụt `2,300 mV` xuống `9.713 V`.
  3. Thuật toán Sensorless 6-Step (`v2.4`) bị giới hạn dải tốc độ trong `1,691 - 6,400 RPM` (tỷ số `3.8 : 1`) với độ rung tốc độ lên tới `141.5 RPM`.
- **Giải pháp triển khai (`v3.2 -> v3.5`):**
  - Hạ dead-time xuống `1202 ns`, bổ sung mô hình trừ sụt áp dead-time riêng cho đầu vào bộ quan sát (`obs_dt_frac`), tự nhận dạng 2 điểm `FOC_IDENT` (`Rs = 115 mOhm`, `Ls = 15 uH`), tự nhận dạng từ thông động `FOC_IDENT_FLUX` (`psi_f = 959 uWb`, đối chiếu độc lập đạt `914.7 uWb`, `R² = 0.99973`), và xoay vector tích phân chuyển giao không giật `IF_RAMP -> CLOSED`.
  - Bổ sung mạch kẹp hãm bảo vệ **Bus-Pumping OVP** chủ động và tính năng **Bắt trớn thụ động (Passive Flying-Start)** theo điện áp BEMF pha.
  - Bổ sung **Quá điều chế lục giác Overmodulation (`104%`)**, **Giảm từ thông Field Weakening (`I_d < 0`)** và các bộ quan sát **SMO / Hybrid**.
- **Kết quả kiểm chứng trên mạch thật (`2026-12-07`, `COM23`):**
  - Biên độ dao động điện áp bus khi hãm tốc giảm **`44.2x`** (`2,300 mV -> 52 mV`, giữ phẳng `11.945 - 11.997 V`).
  - Passive Flying-Start bắt thẳng rotor đang quay tự do chỉ trong **`44.3 ms`** (chiều CW) và **`64.6 ms`** (chiều CCW) với `0` lỗi.
  - Công suất tiêu thụ không tải trên biên dạng tốc độ 6 bậc giảm **`40 - 50%`** (`4.49 W -> 2.47 - 2.60 W`).
  - Dải tốc độ vòng kín không cảm biến mở rộng thành **`549.6 - 10,891.8 RPM`** (cao hơn `+70.2%` so với trần `6,400 RPM` của 6-Step, tỷ số dải tốc độ đạt `17.5 : 1` tới `18.7 : 1`), đồng thời khi đẩy tới biên cực hạn `OVM 104% + FW 2.5 A` đã xác nhận mạch bảo vệ `OCP_PHASE` cắt tức thời an toàn không hư hại linh kiện.

| Tiến hóa 4 Thế hệ Firmware trên Mạch thật (`v2.4` 6-Step -> `v3.5` FOC) | Bảo vệ Bus-Pumping OVP (giảm `44.2x`), Flying-Start & Trần `10,892 RPM` OVM+FW |
|---|---|
| ![So sánh tiến hóa 4 thế hệ firmware](Data/2026-12-07_FOC_v3.5_Comprehensive_Live_Benchmark/plots/01_4gen_evolution_comparison.png) | ![Bus Pumping Flying Start và OVM FW](Data/2026-12-07_FOC_v3.5_Comprehensive_Live_Benchmark/plots/06_bus_pumping_flying_start_and_high_rpm.png) |

| Đường cơ sở Đối chiếu - Tối ưu Speed PI theo IMC trên Sensorless 6-Step `v2.4` (Đo thật) |
|---|
| ![So sánh Speed PI trên Sensorless 6-Step](Data/2026-12-06_A2212_1000KV_Sensorless_v2.4/plots/04_speed_pi_comparison.png) |

### Vấn đề 3 - Nhiễu Dạng sóng ở Dòng thấp, Sóng hài Dead-Time & Hiện tượng Giật khi Xả Dữ liệu USB

- **Hiện tượng quan sát:** Ở trạng thái không tải với biên độ dòng cơ bản rất nhỏ (`A1 ~ 175 - 200 mA`, chỉ tương đương `7 - 8 mV` tại ngõ ra `INA240`), nhiễu lượng tử ADC cùng sóng hài bậc `5 / 7` do dead-time làm méo nặng dạng sóng chụp đơn lẻ (`THD57 = 37.5%`), trong khi cách sao chép bộ đệm dùng `irq_lock()` khi truyền USB có nguy cơ làm khựng ngắt điều khiển `16 kHz`.
- **Giải pháp triển khai (`v3.5`):** Xây dựng máy hiện sóng nội bộ 512 mẫu hoàn toàn không khóa ngắt (`0 irq_lock()`) với bộ kích phần cứng khóa pha `THETA0` và kích sự kiện bước nhảy `STEP`, kết hợp trung bình hóa đồng pha `1x / 4x / 8x` và bù trước dead-time theo dòng đặt (`DT = 12 permille`).
- **Kết quả kiểm chứng trên mạch thật (`2026-12-07`, `COM23`):**
  - Xuyên suốt `17` lần chụp liên tiếp (`8,704 / 8,704` mẫu), ghi nhận **`0` gói tin bị rơi** và `5` lần chụp kèm truyền USB `16 kHz` nối tiếp ở `3000 RPM` **không hề làm giật động cơ** (`2,996.3 -> 3,000.6 RPM`, `ISR max 40.5 us < 52.2 us`, `DMA = 16,008 Hz`).
  - Bù `DT = 12 permille` giảm hơn một nửa `THD57` (`29.16% -> 13.86%` ở `3000 RPM 4x`), còn trung bình hóa đồng pha `8x` nâng tỷ số `SNR_HF` thêm **`+11.02 dB` đến `+11.23 dB`** (giảm nền nhiễu cao tần `3.3 - 4.1x`).
  - Phép đo động `8 kHz` dùng kích phần cứng `SCOPE_TRIG_STEP` (`3000 -> 4200 RPM`) xác nhận gia tốc thực `5,736 RPM/s` (khớp với giới hạn đặt `6,000 RPM/s` trong sai số `4.4%`).

| Scope 16 kHz Đối chiếu Sóng hài (`THD57`) & Cải thiện SNR | Chụp Động 8 kHz Kích STEP & Bài kiểm tra 5x Xả USB Không giật |
|---|---|
| ![Scope 16 kHz Sóng hài và SNR](Data/2026-12-07_FOC_v3.5_Comprehensive_Live_Benchmark/plots/04_scope_16khz_ab_harmonics_and_snr.png) | ![Chụp động 8 kHz và stress 5x không giật](Data/2026-12-07_FOC_v3.5_Comprehensive_Live_Benchmark/plots/05_dynamic_step_8khz_and_zero_stutter.png) |

### Vấn đề 4 - Mất ổn định trên Đỉnh Cogging 12N14P, Cộng hưởng Trễ MT6701 (`89.8 Hz`) & Trễ bám Quỹ đạo

- **Hiện tượng quan sát (`v3.6 - v3.8`):**
  1. Trên chuông A2212 không tải quán tính rất nhỏ (`J ~ 2.2 ukg*m²`), mô-men răng từ cogging 12N14P (`+-3.8 mN*m`) kéo lệch rotor tại các đỉnh bất ổn định, còn hệ số giảm chấn quá gắt kết hợp với độ trễ nội bộ + truyền dẫn `I2C1` của MT6701 (`~2.4 ms`) gây dao động tự kích ở `89.8 Hz` (`+-5.1 A`) được phát hiện nhờ máy hiện sóng `2 kHz` tích hợp.
  2. Bộ điều khiển vị trí tỷ lệ thuần không có bù trước (`FF = 0%`) gây trễ bám hàm dốc tới **`38.3°`** trên quỹ đạo hình thang `180 RPM` và trễ pha tới **`27.1°`** trên quỹ đạo hình sin `0.5 Hz`.
- **Giải pháp triển khai (`v3.6.2 - v3.9.1`):**
  - Nâng tần số lấy mẫu MT6701 lên `2 kHz` (`CONFIG_SYS_CLOCK_TICKS_PER_SEC=2000`) kết hợp vòng khóa pha cơ `320 rad/s` và bộ ngoại suy bù trễ `16 kHz` (kéo sai lệch góc ở `4000 RPM` từ `49.8°` ZOH xuống dưới `0.11°` trên mô phỏng C99 SIL).
  - Hiệu chuẩn lại hệ số giảm chấn vòng vị trí `16 kHz` trực tiếp từ dữ liệu máy hiện sóng `COM23`, cắt giảm **`22x`** gợn dòng giữ tĩnh `Iq` (`+-5.1 A -> -166..+281 mA`) và khóa cứng `17/17` góc tĩnh (`0° - 4°` phủ trọn chu kỳ cogging cùng các góc đa vòng `+1080° / -360°`) trong sai số `0.087° - 0.374°`.
  - Tích hợp **Bù trước Vận tốc/Mô-men/Gia tốc (`FF = 100%`)** cùng **Bảng bù Anti-Cogging 256 bin Tự học 2 chiều CW+CCW (`FOC_CAL_COGGING`, `8.75 s`)** giúp triệt tiêu thành phần ma sát Coulomb (`DC = -0.25 mA`) và nhận dạng chính xác các bậc hài không gian đặc trưng 12N14P (`bậc 14 = 148 mA`, `bậc 12 = 79 mA`, `bậc 36 = 60 mA`, `Đỉnh = 308 - 331 mA`, `RMS = 130 - 131 mA`).
  - Thí nghiệm tách bạch A/B/C (`v3.8.0` `200 Hz TRJ`) chứng minh riêng bảng Anti-Cogging giảm thêm `-38.9%` đỉnh sai số vị trí và `-46.5%` gợn vận tốc trên quỹ đạo hình thang, đồng thời giảm `-49.4%` sai số RMS vị trí và `-59.1%` gợn vận tốc trên quỹ đạo hình sin `0.5 Hz`.

| Xung vuông Vòng dòng trục d `16 kHz` (`100 Hz`, `0 <-> +1.5 A`, `Iq ~ 0 A`) | Bản đồ Anti-Cogging 256-Bin Tự học & Phổ FFT Không gian 12N14P |
|---|---|
| ![Xung vuông dòng Id 100 Hz](Data/2026-12-08_FOC_vs_6Step_Report_Bench/plots/01_foc_id_square_100hz.png) | ![Bản đồ Anti-Cogging 256 bin tự học](Data/2026-12-08_FOC_vs_6Step_Report_Bench/plots/11_v380_learned_cogging_map_256bins.png) |

| Quỹ đạo Hình thang FOC `FF = 0%` vs `FF = 100% + Anti-Cogging` (Giảm `12.2x` RMS) | Quỹ đạo Hình sin `0.5 Hz` FOC `FF = 0%` vs `FF = 100% + Anti-Cogging` (Giảm `13.1x` RMS) |
|---|---|
| ![So sánh Hình thang FF0 vs FF100](Data/2026-12-08_FOC_vs_6Step_Report_Bench/plots/02_foc_trap_ff0_vs_ff100.png) | ![So sánh Hình sin FF0 vs FF100](Data/2026-12-08_FOC_vs_6Step_Report_Bench/plots/03_foc_sin_ff0_vs_ff100.png) |

| Thí nghiệm Tách bạch A/B/C - P thuần (`FF=0%`) vs Bù trước FF vs FF + Bảng Anti-Cogging |
|---|
| ![Tách bạch A/B/C Feed-Forward và Anti-Cogging](Data/2026-12-08_FOC_vs_6Step_Report_Bench/plots/12_v380_trap_abc_torque_ff_anticog.png) |

### Vấn đề 5 - Đối chiếu Trực tiếp trên Phần cứng Thật: FOC (`v3.9.1`) vượt trội Six-Step Điều áp Cổ điển

Để so sánh công bằng giữa FOC và phương pháp điều khiển động cơ không chổi than kinh điển trên cùng một bo mạch, cùng động cơ, cùng cảm biến góc và cùng nguồn `12.0 V` (`COM23`, `2026-12-08 20:00:44`, `v3.9.1-foc-f401`, `V_bus = 11.971 - 12.033 V`, `0` lỗi, `Data/2026-12-08_FOC_vs_6Step_Report_Bench/live_bench_summary.json`), firmware thực thi cả **FOC (SVPWM + `FF=100%` + Bảng Anti-Cogging 256 bin)** lẫn **Six-Step Điều áp Cổ điển (`Pos P -> Speed PI -> PWM Duty`, chuyển mạch `120°` theo MT6701, không vòng dòng trong, không FF, không LUT)** trên cùng quỹ đạo hình thang `0° -> 360° -> 0°` (`180 RPM`):

| Kịch bản Kiểm định (Đo thực tế `COM23`, `v3.9.1-foc-f401`) | Sai số Vị trí RMS `e_theta` | Sai số Vị trí Max `e_theta` | Sai số Tĩnh cuối | Sai số Vận tốc RMS `e_omega` | Nhận xét Vật lý Nổi bật |
|---|---|---|---|---|---|
| **FOC-1 (Xung vuông `Id 100 Hz` `0 <-> +1.5 A` @ `16 kHz`)** | `0°` (Rotor đứng yên) | `0°` | `0°` | `0 RPM` | `Id = -0.011 .. +1.616 A`, `t_r(10 - 90%) ~ 1.19 ms`, tách kênh d-q chuẩn (`Iq ~ 0 A`) |
| **FOC-2A (Hình thang `180 RPM`, `FF = 0%`, Tắt LUT)** | `19.309°` | `38.313°` | `0.022°` | `45.16 RPM` | Lộ rõ độ trễ bám hàm dốc `~38°` khi không có bù trước Feed-Forward |
| **FOC-2B (Hình thang `180 RPM`, `FF = 100%` + Anti-Cogging)** | **`1.584°`** | **`4.402°`** | `0.110°` | **`24.67 RPM`** | **Giảm `12.2x` RMS** so với `FF=0%`, **giảm `10.1x` RMS** & **giảm `7.3x` đỉnh** so với 6-Step cổ điển, dòng pha sin mượt `+-0.5 A` |
| **FOC-3A (Hình sin `0.5 Hz`, `FF = 0%`, Tắt LUT)** | `17.130°` | `27.092°` | `0.219°` | `32.87 RPM` | Trễ pha rõ rệt so với đường sin đặt (đỉnh sai số `+-27.1°`) |
| **FOC-3B (Hình sin `0.5 Hz`, `FF = 100%` + Anti-Cogging)** | **`1.304°`** | **`4.423°`** | `0.132°` | **`10.31 RPM`** | **Giảm `13.1x` RMS** & **giảm `3.2x` sai số vận tốc** so với `FF=0%`, đi qua điểm vận tốc `0` mượt mà |
| **6STEP-1/2 (Six-Step Điều áp Cổ điển, Hình thang `180 RPM`)** | `16.059°` | `31.999°` | `0.044°` | `38.65 RPM` | Đếm đúng **`42` bước chuyển mạch / `360°`** (`7 PP x 6`), gai dòng chuyển mạch gắt `+-1.4 A` & trễ dốc `32°` |

| Six-Step Cổ điển - Đúng 42 Bước Chuyển mạch/Vòng & Xung PWM 3 Pha | Đối chiếu Trực tiếp trên Phần cứng Thật - FOC vs Six-Step Cổ điển |
|---|---|
| ![Six-Step 42 lần chuyển mạch và PWM](Data/2026-12-08_FOC_vs_6Step_Report_Bench/plots/04_sixstep_commutation_42_and_pwm.png) | ![Đối chiếu trực tiếp FOC vs Six-Step](Data/2026-12-08_FOC_vs_6Step_Report_Bench/plots/06_foc_vs_sixstep_head_to_head.png) |

| FOC-2B Đủ 6 Đồ thị Quỹ đạo & Dòng điện 3 Pha Hình sin Mượt | 6STEP-2 Đủ 6 Đồ thị Quỹ đạo & Gai Dòng Chuyển mạch Hình thang |
|---|---|
| ![FOC 6 đồ thị hình thang FF100](Data/2026-12-08_FOC_vs_6Step_Report_Bench/plots/02b_foc_trap_ff100_6panels.png) | ![Six-Step 6 đồ thị hình thang](Data/2026-12-08_FOC_vs_6Step_Report_Bench/plots/05_sixstep_trapezoid_6panels.png) |

---

## 7. Hướng dẫn Biên dịch, Nạp mạch, Khởi chạy & Kiểm thử Tự động

### 7.1 Biên dịch & Nạp Firmware (Zephyr RTOS 3.7.0, Windows PowerShell)

```powershell
# Ví dụ cho FOC v3.9.1 (quy trình tương tự cho esc_bringup_zephyr_f401 và esc_sensorless_zephyr_f401)
cd Firmware\esc_foc_zephyr_f401
powershell -ExecutionPolicy Bypass -File build.ps1 -Pristine -KeepDebug
powershell -ExecutionPolicy Bypass -File flash.ps1
```

Các file Intel HEX đã biên dịch và kiểm chứng sẵn cũng được lưu trong `Firmware/*/dist/` (ví dụ `Firmware/esc_foc_zephyr_f401/dist/esc_foc_f401_zephyr.hex`) để nạp trực tiếp qua mạch nạp ST-LINK SWD hoặc phần mềm STM32CubeProgrammer.

### 7.2 Chạy BLDC ESC Demo Studio (.NET 10 Avalonia) & Kiểm thử UI Tự động

```powershell
cd Tools\esc_gui_demo
dotnet run --project src\EscDemoStudio\EscDemoStudio.csproj

# Chạy toàn bộ 28 bài kiểm thử đơn vị và kiểm thử giao diện Headless UI E2E
dotnet test EscDemoStudio.sln
```

### 7.3 Chạy Giao diện Bring-Up & Gỡ lỗi (Python PyQt6) & Kiểm thử Đối chiếu Chéo

```powershell
cd Tools\esc_debug_gui
python run_gui.py

# Chạy toàn bộ 20 bài kiểm thử giao thức, mô phỏng vật lý, PyQt6 offscreen và C99 <-> Python
$env:QT_QPA_PLATFORM = "offscreen"
$env:PYTHONPATH = "$PWD"
pytest -v tests
```

### 7.4 Chạy Các bộ Kiểm thử Đơn vị C99 Thuần & Mô phỏng PMSM SIL trên PC

```powershell
# Kiểm thử firmware Bring-Up (3/3 bộ kiểm thử)
cd Firmware\esc_bringup_zephyr_f401
python tests\run_host_tests.py

# Kiểm thử firmware Sensorless 6-Step (4/4 bộ kiểm thử)
cd ..\esc_sensorless_zephyr_f401
python tests\run_host_tests.py

# Kiểm thử firmware FOC v3.9.1 & mô phỏng PMSM SIL (5/5 bộ kiểm thử, gồm 22 kịch bản FOC)
cd ..\esc_foc_zephyr_f401
python tests\run_host_tests.py
```

### Danh sách Kiểm tra An toàn khi Chạy Mạch thật Lần đầu

1. **Luôn tháo cánh quạt** trước mọi thí nghiệm trên bàn, đặc biệt khi cấp bằng bộ nguồn adapter `12 V` không giới hạn dòng.
2. Kiểm tra chắc chắn bo WeAct Black Pill thuộc phiên bản **v3.0 trở lên (có diode chắn dòng đường USB `5 V`)** trước khi cắm đồng thời cáp USB-C và nguồn `12V_MBUS`. Không nhấn nút `KEY` (`PA0`) trên Black Pill khi đang đo dòng pha U (`I_U`).
3. Kết nối cổng USB-C trong `EscDemoStudio` (hoặc `esc_debug_gui`), xác nhận `INFO` báo đúng `3.9.1-foc-f401`, chạy **Auto Calib (5 bước)** (`CAL_ZERO -> FOC_IDENT -> FOC_IDENT_FLUX -> ENC_INFO -> FOC_ALIGN`), sau đó nhấn **Lưu Flash** để ghi vĩnh viễn vào Flash Sector 5.
4. Với Demo Vị trí 360°: xoay tay đưa kim về vạch `0°`, nhấn **Đặt Home 0° -> Lưu Flash**, rồi chạy **Demo 0-90-180-270-0** hoặc chọn góc trực tiếp trên la bàn.
5. Nhấn phím **`SPACE`** bất cứ lúc nào để kích hoạt dừng khẩn cấp **E-STOP** (cắt ngay `TIM1->BDTR.MOE` và khóa toàn bộ 6 MOSFET).

---

## 8. Danh mục Tài liệu Chi tiết & Bộ Dữ liệu Thực nghiệm

- [Tài liệu Firmware Bring-Up (`esc_bringup_zephyr_f401`)](Firmware/esc_bringup_zephyr_f401/README.md)
- [Tài liệu Firmware Sensorless 6-Step (`esc_sensorless_zephyr_f401`)](Firmware/esc_sensorless_zephyr_f401/README.md)
- [Tài liệu Firmware FOC (`esc_foc_zephyr_f401`)](Firmware/esc_foc_zephyr_f401/README.md)
- [Tài liệu Giao diện BLDC ESC Demo Studio (.NET 10 Avalonia)](Tools/esc_gui_demo/README.md)
- [Tài liệu Giao diện Kiểm thử Phần cứng & Gỡ lỗi (PyQt6)](Tools/esc_debug_gui/README.md)
- [Hướng dẫn In 3D & Lắp ráp Bộ gá (`ESC_A2212_MT6701_Stand`)](3D_Print/ESC_A2212_MT6701_Stand/HUONG_DAN_IN_VA_LAP.md)
- [Sơ đồ Nguyên lý & Bảng Linh kiện BOM PDF (`ESC_BTL_01122026.pdf`)](Hardware/ESC_BTL_01122026/ESC_BTL_01122026.pdf)
- [Báo cáo Sửa lỗi Bắn thông Pha W & Quét Dead-Time (`2026-12-07`)](Data/2026-12-07_FOC_v3.1_PostMod_Test/README.md)
- [Báo cáo Kiểm định Toàn diện 4 Thế hệ FOC (`v2.4 -> v3.5`)](Data/2026-12-07_FOC_v3.5_Comprehensive_Live_Benchmark/README.md)
- [Báo cáo Kiểm chứng Điều khiển Vị trí Đa vòng MT6701 (`v3.6.2`)](Data/2026-12-08_FOC_v3.6_Position_Control_Verification/README.md)
- [Báo cáo Đối chiếu Quỹ đạo FOC vs Six-Step & Anti-Cogging (`v3.8.0 - v3.9.1`)](Data/2026-12-08_FOC_vs_6Step_Report_Bench/README.md)
