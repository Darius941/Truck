# Distributed Multi-MCU Embedded System & Multi-Channel MPPT Platform (1:15 RC Truck)

A custom-designed **4-node distributed embedded system** combining mixed-signal PCB design (2-layer & 4-layer), real-time `ESP32` / `STM32G474` firmware, `CAN 2.0B` & `ESP-NOW` communications, `I2S` wavetable audio synthesis, and a **3-channel phase-interleaved solar MPPT + Peltier + BMS** refrigerated trailer.

> **3D CAD (Onshape):** [1:15 RC Truck — Full 3D Assembly](https://cad.onshape.com/documents/4c9b5ca20104cde47580186c/w/17a39ce8d1e981c48ed2bff7/e/29f9de1f569fe9631913cb97?renderMode=0&uiState=6b2fbed98377cd7bca29d1f8)

<table>
  <tr>
    <td align="center" width="60%">
      <img src="docs/images/truck_side_profile.jpg" alt="1:15 Scale RC Truck — Side Profile & Chassis" width="100%" /><br/>
      <sub><b>1:15 Scale RC Truck — Side Profile & Chassis</b></sub>
    </td>
    <td align="center" width="40%">
      <img src="docs/images/truck_front_lights_remote.jpg" alt="Truck Lighting & Handheld Remote (OLED)" width="100%" /><br/>
      <sub><b>Truck Lighting & Handheld Remote (OLED)</b></sub>
    </td>
  </tr>
</table>

---

## System Architecture

```mermaid
flowchart LR
    R["Remote Control (2S Li-Ion)<br/>ESP32-WROOM-32<br/>ADC1 + 2x 74HC165 + OLED"] -->|ESP-NOW <2ms| M["Truck Master (4S Li-Ion)<br/>ESP32-WROOM-32U<br/>BTS7960 + Servo + PCNT"]
    M <-->|UART2| S["Truck Secondary<br/>ESP32-WROOM-32<br/>I2S Audio + Lighting + Smoke"]
    S <-->|CAN 2.0B 500kbps<br/>GPIO21/22 + SN65HVD230| T["Solar Trailer (3S2P Li-Ion)<br/>STM32G474VET6 (FDCAN2)<br/>3x MPPT + Peltier + Boost + BQ76920"]
```

---

## Subsystems

### 1. Handheld Remote Control ([`hardware/remote`](hardware/remote/) · [Schematic PDF](hardware/remote/TRU_Schematic.pdf) · [iBOM](hardware/remote/TRU_ibom.html))
- **MCU:** `ESP32-WROOM-32` (on-board PCB antenna, `75 × 50 mm` 2-layer PCB).
- **Power:** Single `MP2315` synchronous buck directly to `3.3 V` (`2S` Li-ion `7.5–8.4 V → 3.3 V`, `L1 = 4.7 µH`, `R_AAM = 68 kΩ`, `C_FF = 100 pF`, no LDO), `800 mA` PPTC polyfuse (`F1`), `SM6T12CA` TVS protection (`D2`), `220 Ω @ 100 MHz` ferrite bead (`FB1`).
- **Inputs & UI:** `3×` analog channels (`Throttle&Brake`, `Steering`, `Retarder`, `100 nF` decoupling, `10-bit`, 16-sample averaging), `15+` buttons/switches (`2× 74HC165` shift registers, keyswitch `SW8`, SP3T indicator `SW13`), `SSD1306` `0.96"` `I2C` OLED (`J3`).

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/tru_pcb_assembled_top.jpg" alt="Assembled TRU PCB (Top)" width="100%" /><br/>
      <sub><b>Assembled TRU PCB (Top)</b></sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/tru_kicad_3d_top.jpg" alt="TRU KiCad 3D Render (Top)" width="100%" /><br/>
      <sub><b>KiCad 3D Render (Top)</b></sub>
    </td>
  </tr>
</table>

<details>
  <summary>More Remote PCB views (Bottom & 3D Render)</summary>
  <table>
    <tr>
      <td align="center" width="50%">
        <img src="docs/images/tru_pcb_assembled_bottom.jpg" alt="Assembled TRU PCB (Bottom)" width="100%" /><br/>
        <sub><b>Assembled TRU PCB (Bottom)</b></sub>
      </td>
      <td align="center" width="50%">
        <img src="docs/images/tru_kicad_3d_bottom.jpg" alt="TRU KiCad 3D Render (Bottom)" width="100%" /><br/>
        <sub><b>KiCad 3D Render (Bottom)</b></sub>
      </td>
    </tr>
  </table>
</details>

### 2. Truck Mainboard — Dual-Brain ECU ([`hardware/truck-mb`](hardware/truck-mb/) · [Schematic PDF](hardware/truck-mb/TCU_Schematic.pdf) · [iBOM](hardware/truck-mb/TCU_ibom.html))
- **Power Distribution (4S Li-ion, `16.8 V` max):**
  - `1× MP2315` synchronous buck (`5.0 V @ 2.5 A`, `L201 = 5.6 µH`, `F201 = 2 A`) feeding two separate `AMS1117-3.3` linear regulators (`U101`, `U102` — one per ESP32) with `220 Ω @ 100 MHz` $\pi$ ferrite-bead filters (`FB101`, `FB102` / `BLM21PG221SN1D`), plus a second `MP2315` (`10.0 V @ 3 A`, `L202 = 10 µH`, `F202 = 3 A`) for lighting/auxiliary loads; `SM6T22A` TVS protection (`D101`).
  - **4-Layer PCB:** solid `GND` inner plane (`In1`), split power planes (`In2`: `5V`, `10V`, `3.3V1`, `3.3V2`), *Kelvin feedback sensing* via `Net-Tie`, stitching capacitor (`C225`), and keep-out zones under inductors/antennas.
- **Traction & Odometry (`ESP1`, `ESP32-WROOM-32U`):** External U.FL-to-RP-SMA antenna, external `BTS7960` H-bridge (`20 kHz` PWM, software dead-time, local input bulk cap, `L_IS/R_IS` current sense clamped via `SS24` Schottky diode `D501`), Hall RPM odometry via hardware `PCNT` (`0%` CPU overhead), steering servo, `Wi-Fi OTA` boot-mode isolation.
- **Audio, Lighting, Smoke & CAN (`ESP2`, `ESP32-WROOM-32`):**
  - Real-time `I2S + DMA` varispeed wavetable engine → `PCM5102` DAC → `TPA3110` Class-D mono (`PBTL`, `16.8 V` supply, single-side grounded `3.5 mm` audio link to prevent ground loops).
  - Common-cathode high-side lighting via `2× 74HCT595` + `TD62783AD`, `AO3403` P-MOSFET switches, `2× TPS92630-Q1` constant-current drivers, and `PT4205` buck LED driver (`68 µH`).
  - `108 kHz` ultrasonic piezo smoke generator (`L7805` + `2310` NMOS, source-switched dual `AO3400` driver stage) + diaphragm pump.
  - `CAN 2.0B` (`500 kbps`) link to trailer via `GPIO 21/22` + `SN65HVD230`.

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/tcu_pcb_assembled_top.jpg" alt="Assembled 4-Layer TCU PCB (Top)" width="100%" /><br/>
      <sub><b>Assembled 4-Layer TCU PCB (Top)</b></sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/tcu_kicad_3d_top.jpg" alt="TCU KiCad 3D Render (Top)" width="100%" /><br/>
      <sub><b>KiCad 3D Render (Top)</b></sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs/images/chassis_drivetrain_bts7960.jpg" alt="Underside Drivetrain & BTS7960 H-Bridge" width="100%" /><br/>
      <sub><b>Underside Drivetrain & BTS7960 H-Bridge</b></sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/images/planetary_gearbox.jpg" alt="3D-Printed Planetary Gearbox" width="70%" /><br/>
      <sub><b>3D-Printed Planetary Gearbox</b></sub>
    </td>
  </tr>
</table>

<details>
  <summary>More Hardware & Fabrication Photos (Bare PCBs, Bottom Views, Lighting)</summary>
  <table>
    <tr>
      <td align="center" width="50%">
        <img src="docs/images/pcbs_bare_and_stencil.jpg" alt="Bare Fabricated PCBs & SMD Solder Stencil" width="100%" /><br/>
        <sub><b>Bare Fabricated PCBs & SMD Solder Stencil</b></sub>
      </td>
      <td align="center" width="50%">
        <img src="docs/images/tcu_pcb_assembled_bottom.jpg" alt="Assembled TCU PCB (Bottom)" width="100%" /><br/>
        <sub><b>Assembled TCU PCB (Bottom)</b></sub>
      </td>
    </tr>
    <tr>
      <td align="center" width="50%">
        <img src="docs/images/tcu_kicad_3d_bottom.jpg" alt="TCU KiCad 3D Render (Bottom)" width="100%" /><br/>
        <sub><b>TCU KiCad 3D Render (Bottom)</b></sub>
      </td>
      <td align="center" width="50%">
        <img src="docs/images/headlight_cluster_lit.jpg" alt="Custom Multi-LED Headlight Cluster" width="100%" /><br/>
        <sub><b>Custom Multi-LED Headlight Cluster</b></sub>
      </td>
    </tr>
  </table>
</details>

### 3. Solar Refrigerated Trailer ([`hardware/trailer-mppt`](hardware/trailer-mppt/))
*Hierarchical KiCad schematics complete (`Trailer`, `MPPT`, `Battery`, `Thermals`, `Lights`, `Interface`, `TruckChargingCircuit`); PCB layout in progress.*
- **MCU & Power (`3.3 V`-only logic):** `STM32G474VET6` (`LQFP100`, `170 MHz`, `HRTIM`, `5× ADC`, `FDCAN`, internal `2.9 V` `VREFBUF`, `16 MHz` HSE + `32.768 kHz` LSE RTC, `Tag-Connect TC2030-NL` SWD + `SWO`). Single `3.3 V` rail via `MP2315` (`U14`, `1 A` design margin, `L5 = 6.8–10 µH`, T-feedback `40.2 kΩ / 12.7 kΩ / 33 kΩ` + `33 pF`, `100 kΩ` `EN`, `1 A` fuse + dual `SS24` OR-ing from `VBUS` & `BMS_Wake`) — no `5 V` rail on the trailer.
- **Photovoltaic & 3× Interleaved MPPT:** `9 × 3 W` Cellevia `CL-SM3P` solar panels (`3× 3P` banks: roof + left + right, per-panel `1N5819` Schottky blocking diodes) driving **3× synchronous buck MPPT channels** (`HRTIM A/B/E`, phase-interleaved at `120°`, `250 kHz`, `IRLML0060T` + `MIC4605-1YM`, `100 µH`), simultaneous `V/I` ADC sampling (`ADC1/2/3`, `50 mΩ` shunt + `INA180A2` gain 50), DCM asynchronous fallback below `~100 mA`; thesis comparison of **fixed-step P&O vs Incremental Conductance + PI** with Peltier load-step tracking freeze.
- **Thermal, Surplus Export & Brakes:** Synchronous buck (`HRTIM_C`, `MIC4605-1YM` + `AON7934`) driving `TEC1-12706` Peltier with single-GPIO discrete H-bridge polarity reversal, `SHT31` (`I2C`, dew-point anti-frost) + fail-safe analog NTCs; unidirectional synchronous boost (`HRTIM_D`, `3S → 16.8 V`) for surplus export (`> 12.3 V` + MPPT in CV) with hardware `COMP2 + HRTIM_FLT` overvoltage clamp; 3-axle servo-actuated mechanical band brakes (fail-safe on uncoupling).
- **BMS, Datalogging, UI & CAN:** Custom `3S` BMS based on `BQ7692003PW` (`3.3 V` LDO + `I2C` CRC, High-Side `PACK+` protection FETs, `10 mΩ` shunt, `±20 A` Coulomb counter, `< 0°C` charge lockout); **`M24C64-WDW6TP`** (`8 KB` `I2C` EEPROM) temperature datalogger; `2× 74HC595` + `MIC2981` lighting + multiplexed 7-segment display; `CAN 2.0B` (`500 kbps`) via `SN65HVD230`.

---

## Repository Structure

```text
.
├── README.md
├── LICENSE                    # GNU GPLv3
├── .gitignore
├── hardware/
│   ├── truck-mb/              # 4-layer Truck Mainboard (KiCad + PDF Schematic + iBOM)
│   ├── remote/                # 2-layer Remote Control (KiCad + PDF Schematic + iBOM)
│   └── trailer-mppt/          # STM32G474 + 3x MPPT + Peltier + BMS + Lights/UI (KiCad schematics)
├── firmware/
│   ├── truck-master/          # ESP32 Master (ESP-NOW, BTS7960, PCNT, Servo)
│   ├── truck-secondary/       # ESP32 Secondary (I2S Audio, Lighting, Smoke)
│   ├── remote/                # ESP32 Remote (ADC1, 74HC165, OLED, ESP-NOW)
│   └── trailer-stm32/         # STM32G474 (HRTIM MPPT, Peltier PID, BQ76920, FDCAN)
├── simulations/               # LTspice schematics (.asc) & PV/Buck/Clamp models
├── measurements/              # Oscilloscope captures, IR thermography & test logs
└── docs/
    ├── design-decisions.md    # Engineering trade-offs, issues & solutions
    └── images/                # Project photos, KiCad 3D renders & PCB layer plots
```

---

See [`docs/design-decisions.md`](docs/design-decisions.md) and [`measurements/`](measurements/) for detailed engineering notes, schematics rationale, and bench test data.
