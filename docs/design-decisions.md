# Engineering Design Decisions & Trade-offs

This document summarizes the key architectural choices, hardware/firmware issues encountered during bring-up, and the applied engineering solutions across the project.

---

## 1. Power Electronics & Power Integrity

| Decision / Issue | Root Cause / Trade-off | Applied Solution |
| :--- | :--- | :--- |
| **Dual `MP2315` (`5 V` & `10 V`) vs `LM2596` / `L7981`** | Asynchronous bucks lose `~1–1.2 W` in the freewheeling Schottky diode at `2–3 A`; `MP2315` synchronous FET (`40 mΩ`) reduces conduction loss ~3×. | Selected `MP2315GJ-P` (`500 kHz`, `24 V` max) with `1206` fast-acting fuses (`3 A` on `10 V`, `1.5–2 A` on `5 V`) and `SMAJ18CA` / `SM6T22A` TVS protection. |
| **Separate `AMS1117-3.3` per ESP32 + $\pi$ filter** | A single LDO for `2× ESP32` (`1 A` RF peaks) dissipates `1.7 W` (exceeding SOT-223 limits) and `AMS1117` loses PSRR above `100 kHz`. | Used two independent `AMS1117-3.3` rails in a star topology, each preceded by a `BLM21PG221SN1D` (`220 Ω @ 100 MHz`, `DCR = 45 mΩ`) $\pi$ filter and stabilized with low-ESR/tantalum output capacitance. |
| **`EN` pin `8 V` pull-up on `MP2315` (`10 V`)** | Internal `~100 kΩ` pull-up to `VIN` drives `EN` to `8 V`, risking damage to `74HC595` (`3.3/5 V`). | Added a `10 kΩ` pull-down resistor on `EN` to keep idle voltage below `1.2 V`. |
| **4-Layer PCB Layout (`JLC04161H-3313`)** | Crossing split power planes (`5 V` / `10 V`) on `In2` breaks high-speed return paths (`AC Ground`); GND fill under `MP2315` inductor adds parasitic `SW` capacitance. | Solid `GND` plane on `In1`, split power islands on `In2`, `0.1 µF` stitching capacitor across the `5 V / 10 V` split, *Kelvin* `FB` sensing via `Net-Tie`, and copper keep-out under inductors. |

---

## 2. Motor Drive (`BTS7960`), Current Sensing & Odometry

| Decision / Issue | Root Cause / Trade-off | Applied Solution |
| :--- | :--- | :--- |
| **`20.2 A` peak spikes & `14 Vpp` Back-EMF** | `1 kHz` PWM caused discontinuous motor current (`20.2 A` peaks on `49 mΩ` shunt); on `4S` (`16.8 V`), `14 Vpp` Back-EMF exceeds `MP2315` `24 V` limit. | Raised PWM to `20 kHz`, added `1000–2200 µF / 35–50 V` bulk capacitance + TVS on `BTS7960` input, `100 nF` CBB + common-mode choke on motor leads, and Star Grounding. |
| **`L_IS / R_IS` `5 V` fault risk & `TL431` topology** | `BTS7960` outputs `4.5–5 mA` (`5 V` on `1 kΩ`) during faults, threatening ESP32 `3.3 V` ADC; placing RC filter before `TL431` caused `10–15%` reading error. | Placed `TL431` (`Vclamp = 3.3 V`) **before** the RC low-pass filter (`500 Ω + 100 nF`), with shielded sense wires grounded only at the main PCB. |
| **Low-overhead Odometry** | Software interrupts (`PCINT`) add CPU jitter under motor EMI. | Optical/Hall sensor routed through RC filter (`1–10 kΩ + 10–100 nF`) into ESP32 hardware **`PCNT`** peripheral (`0%` CPU overhead). |

---

## 3. Lighting, Audio & Ultrasonic Smoke Generator

- **Common-Cathode Lighting:** Chassis ground prevented low-side drivers (`ULN2803`, `PT4115`). Used `74HCT595` (`V_IH = 2.0 V` native `3.3 V` compatibility) driving `TD62783AD` / `MIC2981` on `10 V`, plus `TPS92630-Q1` (`FAULT` Wired-OR, `R_ref = 1.2 kΩ` for `100 mA`) and `PT4205` (`R_sense = 2 Ω` for `100 mA` floating roof spots).
- **Audio (`PCM5102` + `TPA3110`/`TPA3118`):** Eliminated turn-on pop/oscillation and ground loops via `1 µF` AC coupling, `10 kΩ` pull-downs on `XSMT`/`SD` with sequenced firmware un-mute, single-point shielded RCA ground, and a closed 3" speaker enclosure.
- **108 kHz Smoke Generator:** Commercial MCU driver had `> 500 ms` boot delay and `1 kΩ` gate series resistors caused linear-region MOSFET failure at `108 kHz`. Implemented *source-switching* with a second `AO3400` MOSFET, RTV silicone mounting (replacing rigid epoxy), `1%` glycerin + distilled water flush cycle, and a diaphragm air pump.

---

## 4. Solar Trailer (`STM32G474`, MPPT, BMS, CAN)

- **3× Phase-Interleaved Buck MPPT (`120°` via `HRTIM`):** Distributed `3× 3P` channels prevent partial-shading mismatch losses across roof and side panels; per-panel Schottky diodes (`1N5819`/`SS14`) prevent reverse currents and nighttime battery drain.
- **MOSFET Selection at `10 W` (`IRLML0060TRPbF` vs `AON7934` / `STL8DN6LF6AG`):** At `~0.8 A` and low-irradiance (`1 W`) conditions, gate charge (`Q_g = 2.5 nC`) dominates daily efficiency over `R_DS(on)`; `MCP14700` (`UVLO ≈ 4.1 V`) enables `6–8 V` gate drive at `250 kHz`.
- **BMS (`BQ7692003PW`) High-Side Re-architecture:** Moving protection FETs to High-Side (`PACK+` common-source P-MOSFETs + `2N7002`) preserves a common ground with `STM32G474` and `CAN`, reduces standby draw to `~75 µA`, and supports `BMS_WAKE` + `< 0°C` charge lockout in firmware.
- **`CAN 2.0B` (`500 kbps`):** Selected `MCP2562-E/SN` (`5 V` differential bus, `3.3 V` `VIO` logic) with `120 Ω` end terminations (`60 Ω` bus impedance) for noise immunity over the truck–trailer umbilical.
