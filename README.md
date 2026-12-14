# Distributed Multi-MCU Embedded System & Multi-Channel MPPT Platform (1:15 RC Truck)

A custom-designed **4-node distributed embedded system** combining mixed-signal PCB design (2-layer & 4-layer), real-time `ESP32` / `STM32G474` firmware, `CAN 2.0B` & `ESP-NOW` communications, `I2S` wavetable audio synthesis, and a **3-channel phase-interleaved solar MPPT + Peltier + BMS** refrigerated trailer.

> **3D CAD (Onshape):** `[Add Onshape link here]`

---

## System Architecture

```mermaid
flowchart LR
    R["Remote Control (2S Li-Ion)<br/>ESP32-WROOM-32U<br/>ADC1 + 2x 74HC165 + OLED"] -->|ESP-NOW <2ms| M["Truck Master (4S Li-Ion)<br/>ESP32-WROOM-32U<br/>BTS7960 + Servo + PCNT"]
    M <-->|UART2| S["Truck Secondary<br/>ESP32-WROOM-32<br/>I2S Audio + Lighting + Smoke"]
    M <-->|CAN 2.0B 500kbps| T["Solar Trailer (3S2P Li-Ion)<br/>STM32G474VET6<br/>3x MPPT + Peltier + Boost + BQ76920"]
```

---

## Subsystems

### 1. Handheld Remote Control ([`hardware/remote`](hardware/remote/))
- **MCU:** `ESP32-WROOM-32U` with external $1/2\lambda$ antenna (`U.FL` to `RP-SMA`).
- **Power:** `MP2315` synchronous buck (`8.4 V → 3.3 V`) configured in **Forced CCM** with $C_{FF} = 47\text{ pF}$ for `< 30 mV` ripple; `0.5 A` hold / `1.0 A` trip PPTC protection.
- **Inputs & UI:** 3× analog channels on `ADC1` (`GPIO 34/36/39`, `10-bit`, `1 kΩ + 100 nF` RC filter, 16-sample averaging), 12+ digital buttons via `2× 74HC165` shift registers, `SSD1306` `0.96"` `I2C` OLED.

### 2. Truck Mainboard — Dual-Brain ECU ([`hardware/truck-mb`](hardware/truck-mb/))
- **Power Distribution (4S LiPo, `16.8 V` max):**
  - Dual `MP2315` synchronous bucks (`5.0 V` logic rail & `10.0 V` lighting/auxiliary rail), `SMAJ18CA` / `SM6T22A` TVS protection, `1206` fast-acting fuses (`2 A` / `3 A`), and separate `AMS1117-3.3` LDOs with $\pi$ ferrite-bead filters (`BLM21PG221SN1D`).
  - **4-Layer PCB (`JLCPCB JLC04161H-3313`):** solid `GND` inner plane (`In1`), split power planes (`In2`: `5V`, `10V`, `3.3V1`, `3.3V2`), *Kelvin feedback sensing* via `Net-Tie`, stitching capacitors, and keep-out zones under inductors/antennas.
- **Traction & Odometry (`ESP1`):** External `BTS7960` H-bridge (`20 kHz` PWM, software dead-time, `L_IS/R_IS` current sense clamped via `TL431` + RC filter), optical/Hall odometry via hardware `PCNT` (`0%` CPU overhead), steering servo, `Wi-Fi OTA` boot-mode isolation.
- **Audio, Lighting & Smoke (`ESP2`):**
  - Real-time `I2S + DMA` varispeed wavetable engine → `PCM5102` DAC → `TPA3110`/`TPA3118` Class-D mono (`PBTL`, `16.8 V` supply, AC-coupled anti-pop).
  - Common-cathode high-side lighting via `74HCT595` + `TD62783AD` / `MIC2981`, `TPS92630-Q1` constant-current drivers, and `PT4205` buck LED drivers.
  - `108 kHz` ultrasonic piezo smoke generator (source-switched dual `AO3400` MOSFETs) + diaphragm pump.

### 3. Solar Refrigerated Trailer ([`hardware/trailer-mppt`](hardware/trailer-mppt/))
- **MCU:** `STM32G474VET6` (`HRTIM` high-resolution timer, `5× ADC`, `FDCAN`).
- **Photovoltaic & MPPT:** `9 × 3 W` solar panels (`3× 3P` arrays with per-panel Schottky blocking diodes) driving **3× synchronous buck MPPT channels** phase-interleaved at `120°` (`250 kHz`, `IRLML0060TRPbF` + `MIC4605-1YM`), simultaneous `V/I` ADC sampling (`INA180A2` + `50 mΩ` shunt), P&O / Incremental Conductance + PI control.
- **Thermal & Energy Export:** `1×` synchronous buck (`AON7934`) for `TEC1-12706` Peltier with single-GPIO discrete H-bridge polarity reversal; `1×` unidirectional synchronous boost (`12 V → 16.8 V`) to export surplus energy to the truck with hardware `COMP2 + HRTIM_FLT` overvoltage clamp.
- **BMS & CAN:** Custom `3S` BMS based on `BQ7692003PW` (`I2C` with CRC, `10 mΩ` shunt, Coulomb counter, `< 0°C` charge lockout). `CAN 2.0B` (`500 kbps`) via `MCP2562-E/SN` transceivers.

---

## Repository Structure

```text
.
├── README.md
├── LICENSE                    # GNU GPLv3
├── .gitignore
├── hardware/
│   ├── truck-mb/              # 4-layer Truck Mainboard (KiCad + Production)
│   ├── remote/                # 2-layer Remote Control (KiCad + iBOM)
│   └── trailer-mppt/          # STM32G474 + 3x MPPT + Peltier + BMS (KiCad)
├── firmware/
│   ├── truck-master/          # ESP32 Master (ESP-NOW, BTS7960, PCNT, Servo)
│   ├── truck-secondary/       # ESP32 Secondary (I2S Audio, Lighting, Smoke)
│   ├── remote/                # ESP32 Remote (ADC1, 74HC165, OLED, ESP-NOW)
│   └── trailer-stm32/         # STM32G474 (HRTIM MPPT, Peltier PID, BQ76920, FDCAN)
├── simulations/               # LTspice schematics (.asc) & PV/Buck/Clamp models
├── measurements/              # Oscilloscope captures, IR thermography & test logs
└── docs/
    └── design-decisions.md    # Engineering trade-offs, issues & solutions
```

---

## Key Engineering Highlights & Bench Validation
- **Power Integrity (`MP2315` @ `3.3 V`):** Measured `50 mV` AAM pulse-skipping at no load, `35 mVpp` CCM ripple at `183 mA`, and `70 mVpp` max droop during `330 mA` load transient (minimum `3.23 V`, well above ESP32 `2.6 V` brownout).
- **Motor Drive EMI & Protection:** Identified `20.2 A` peak brush-motor current spikes at `1 kHz` PWM and `14 Vpp` Back-EMF at `8–10 km/h`; resolved via `20 kHz` PWM, `1000–2200 µF` bulk + TVS clamping, and `TL431` + RC current-sense protection.
- **Thermal Validation (`MC7805`):** Measured `62°C` bare (matching `62.6°C` theoretical), `48°C` with airflow, and `38°C` with aluminum heatsink (`T_J ≈ 41.4°C`).

See [`docs/design-decisions.md`](docs/design-decisions.md) and [`measurements/`](measurements/) for detailed technical notes and test data.
