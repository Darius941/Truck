# Engineering Design Decisions & Trade-offs

This document summarizes the key architectural choices, hardware/firmware issues encountered during bring-up, and the applied engineering solutions verified against the fabricated PCBs and current schematics.

---

## 1. Power Electronics & Power Integrity (TCU & TRU)

| Decision / Issue | Root Cause / Trade-off | Applied Solution |
| :--- | :--- | :--- |
| **Dual `MP2315` (`5 V` & `10 V`) vs `LM2596` / `L7981`** | Asynchronous bucks lose `~1–1.2 W` in the freewheeling Schottky diode at `2–3 A`; `MP2315` synchronous FET (`40 mΩ`) reduces conduction loss ~3×. | Selected `MP2315GJ-P` (`500 kHz`, `24 V` max) with `1206` fast-acting fuses (`F201 = 2 A` on `5 V`, `F202 = 3 A` on `10 V`) and `SM6T22A` TVS (`D101`) on TCU (`SM6T12CA` + `800 mA` PPTC `F1` on TRU). |
| **Separate `AMS1117-3.3` per ESP32 + $\pi$ filter** | A single LDO for `2× ESP32` (`1 A` RF peaks) dissipates `1.7 W` (exceeding SOT-223 limits) and `AMS1117` loses PSRR above `100 kHz`. | Used two independent `AMS1117-3.3` rails (`U101`, `U102`) in a star topology, each preceded by a `BLM21PG221SN1D` (`220 Ω @ 100 MHz`, `DCR = 45 mΩ`) $\pi$ filter and stabilized with `100 µF / 10 V` tantalum (`C103`, `C107`) + electrolytic bulk capacitance. |
| **4-Layer PCB Layout (`JLC04161H-3313`)** | Crossing split power planes (`5 V` / `10 V`) on `In2` breaks high-speed return paths (`AC Ground`); GND fill under `MP2315` inductor adds parasitic `SW` capacitance. | Solid `GND` plane on `In1`, split power islands on `In2`, `0.1 µF` stitching capacitor (`C225` on `B.Cu`) across the `5 V / 10 V` split, *Kelvin* `FB` sensing via `Net-Tie`, and copper keep-out under inductors/antennas. |
| **Remote Control Direct `3.3 V` `MP2315` (TRU)** | Compact 2-layer `75 × 50 mm` board powered from `2S` Li-ion (`7.5–8.4 V`) uses a **single direct `3.3 V` buck** (no LDO, unlike the TCU's `5 V` buck + `2×` LDOs) for high efficiency and low heat. | `L1 = 4.7 µH`, `R_AAM = 68 kΩ`, `C_FF = 100 pF`, `800 mA` PPTC polyfuse (`F1`), `SM6T12CA` TVS (`D2`), and `220 Ω @ 100 MHz` ferrite bead (`FB1`). |
| **Trailer `3.3 V`-Only Rail (`MP2315` `U14`, `Battery.kicad_sch`)** | Dropping the `5 V` rail removes a redundant converter and lets every IC (`74HC595`, `SN65HVD230`, `INA180A2`, `BQ7692003`, `SHT31`, `M24C64`) share a single `3.3 V` logic domain. | `1 A` design margin (`~180–260 mA` real load), T-network feedback `40.2 kΩ / 12.7 kΩ / 33 kΩ` + `33 pF` `C_FF` (`V_OUT = 3.295 V`), `R67 = 100 kΩ` on `EN` (`I_EN = 61 µA < 100 µA` Zener limit), `L5 = 6.8–10 µH`, `R68 = 64.9 kΩ` (AAM), `1 A` fast-acting fuse ahead of `C63`/`C64` + dual `SS24` OR-ing (`VBUS` / `BMS_Wake`), `~9.6 mV` theoretical ripple. |

### 4-Layer TCU PCB Stackup (`JLC04161H-3313`)

<table>
  <tr>
    <td align="center" width="50%">
      <img src="images/tcu_layer1_fcu.jpg" alt="TCU Layer 1 — F.Cu" width="100%" /><br/>
      <sub><b>Layer 1 — F.Cu</b></sub>
    </td>
    <td align="center" width="50%">
      <img src="images/tcu_layer2_in1_gnd.jpg" alt="TCU Layer 2 — In1.Cu Solid GND Plane" width="100%" /><br/>
      <sub><b>Layer 2 — In1.Cu (Solid GND Plane)</b></sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="images/tcu_layer3_in2_pwr.jpg" alt="TCU Layer 3 — In2.Cu Split Power Planes" width="100%" /><br/>
      <sub><b>Layer 3 — In2.Cu (Split 5V / 10V / 3.3V Planes)</b></sub>
    </td>
    <td align="center" width="50%">
      <img src="images/tcu_layer4_bcu.jpg" alt="TCU Layer 4 — B.Cu" width="100%" /><br/>
      <sub><b>Layer 4 — B.Cu</b></sub>
    </td>
  </tr>
</table>

### Rev 1.0 Errata & Rev 2.0 Planned Improvements (TCU)
- **TCU `MP2315 (5 V) → 2× AMS1117-3.3` Topology:** On the TCU, a single `5 V` `MP2315` switching regulator feeds two separate `AMS1117-3.3` linear regulators (one per ESP32), trading conversion efficiency (`~59%` along `5 V → 3.3 V`) for simplicity and low RF/audio rail noise (whereas the Remote uses a single direct `3.3 V` `MP2315` buck). See [`measurements/README.md`](../measurements/README.md) for the Thermal Master P1 IR captures. *Rev 2.0 option:* replace the LDOs with a dedicated `3.3 V` synchronous buck.
- **Master↔Secondary `UART` TX/RX Swap (`GPIO 16/17`):** Physically crossed on Rev 1.0 PCB; remapped in ESP32 firmware with zero hardware impact (no board respin required).

---

## 2. Motor Drive (`BTS7960`), Current Sensing & Odometry

| Decision / Issue | Root Cause / Trade-off | Applied Solution |
| :--- | :--- | :--- |
| **`20.2 A` peak spikes & `14 Vpp` Back-EMF** | `1 kHz` PWM caused discontinuous motor current (`20.2 A` peaks on `49 mΩ` shunt); on `4S` (`16.8 V`), `14 Vpp` Back-EMF threatens `MP2315` `24 V` limit. | Raised PWM to `20 kHz` with software dead-time, external `BTS7960` (`IBT-2`) with local bulk capacitor on motor driver input, Star Grounding, and `SM6T22A` TVS (`D101`) + bulk input capacitance on TCU. |
| **`L_IS / R_IS` `5 V` fault protection** | `BTS7960` outputs `4.5–5 mA` (`5 V` on `1 kΩ`) during faults, exceeding the `3.3 V` ESP32 ADC limit; `TL431` was evaluated and rejected due to bias current non-linearity. | Implemented Schottky diode clamping (`D501`, `SS24`) on the TCU sense input with resistive limiting, protecting the ESP32 ADC without `TL431`. |
| **Low-overhead Odometry** | Software interrupts (`PCINT`) add CPU jitter under motor EMI. | Hall RPM sensor routed into the ESP32 hardware **`PCNT`** peripheral (`0%` CPU overhead). |

---

## 3. Lighting, Audio & Ultrasonic Smoke Generator

- **Common-Cathode Lighting:** Chassis ground prevented low-side drivers (`ULN2803`, `PT4115`). Used `2× 74HCT595` (`U301`, `U302`; `V_IH = 2.0 V` native `3.3 V` compatibility) driving **`TD62783AD`** (`U303`, cost-optimized pin-to-pin replacement for `MIC2981`) on `10 V`, `AO3403` P-MOSFET switches (`LedDriverControl.kicad_sch`), `2× TPS92630-Q1` (`U402` with `R414 = 2 kΩ` for `60 mA`/ch Reverse/Fog/Brake; `U403` with `R415 = 1.5 kΩ` for `~100 mA`/ch DRL/Low/High Beam), and `PT4205` (`U401`, `L401 = 68 µH`, `R405 = 2 Ω` for `100 mA` floating roof projectors).
- **Audio (`PCM5102` + `TPA3110`):** `GY-PCM5102` (`Amplifier601`) mounted on TCU (`I2S + DMA` from Secondary ESP32) feeding an external `TPA3110` Class-D mono amplifier and a closed 3" speaker enclosure (eliminating acoustic short-circuit). The `3.5 mm` jack audio cable between `PCM5102` and `TPA3110` connects `GND` on **only one side** (`Audio.kicad_sch`) to avoid ground loops.
- **108 kHz Smoke Generator:** Powered via on-board `L7805` / `MC7805` (`U502`, `10 V → 5 V`, bench-validated at `62°C` continuous bare / `38°C` with heatsink; `45.8°C` in-truck after `3 min` because the diaphragm pump and ultrasonic piezo nebulizer are pulsed at ~`90%` duty rather than `100%` continuous) with `2310` NMOS switching (`Q502`, `SmokeGen.kicad_sch`). Commercial MCU driver had `> 500 ms` boot delay and `1 kΩ` gate series resistors caused linear-region MOSFET failure at `108 kHz`; resolved via *source-switching* (`2× AO3400`), RTV silicone mounting, `1%` glycerin + distilled water flush cycle, and a diaphragm air pump.

---

## 4. Solar Trailer (`STM32G474VET6`, MPPT, Thermal, BMS, CAN, Mechanics — *Schematics Complete, PCB In Design*)

- **3× Phase-Interleaved Buck MPPT (`HRTIM A/B/E`, `120°`, `250 kHz`):** Distributed `3× 3P` Cellevia `CL-SM3P` panels (`18.2 V @ 0.17 A`, `3.7 kg` total; roof + left + right) prevent partial-shading mismatch losses; per-panel `1N5819` Schottky diodes prevent reverse currents and nighttime battery drain. Uses `IRLML0060TRPbF` (`Q_g = 2.5 nC`) + `3× MIC4605-1YM` half-bridge drivers (`U6–U8`, adaptive dead-time & shoot-through protection), `100 µH` shielded inductors, and `SS14` diodes (`D6–D8`). Below `~100 mA`, channels fall back to asynchronous DCM (`MPPTxL = 0`) to prevent reverse boost from the battery.
  - **Simultaneous Sensing & Rejected Alternative:** `3× INA180A2` (gain `50`, `50 mΩ` shunt, switched via PMOS `Q7` in sleep) feed dedicated `ADC1/2/3` channels triggered by `HRTIM`. Inductor DCR sensing was evaluated and rejected because each bank has an independent input and shunt losses are `< 30 mW` at `< 1 A`.
  - **Honest `120°` Interleaving Trade-off:** Because a low-ESR Li-ion battery absorbs `100–250 kHz` ripple directly, voltage-ripple reduction on this system is marginal; the primary real benefit is lower output-capacitor RMS current. Interleaving is retained because `HRTIM` phase offset is free in hardware (zero CPU overhead, zero extra parts).
  - **Algorithm Research & Load-Step Freeze:** Hardware serves as an experimental platform comparing **fixed-step P&O vs Incremental Conductance + PI** (`dI/dV = -I/V` avoids divide-by-zero). A **tracking-freeze window** after Peltier load steps prevents all 3 channels from misinterpreting shared bus voltage drops as irradiance changes.
- **Thermal Control (`TEC1-12706` + `SHT31`):** Single Peltier coupled to an AMD Wraith Prism cooler (`40 × 40 mm` base matches one TEC; dual TEC rejected due to uneven copper base; DC compressor `PURSWAVE ST14DC12H` rejected for `~8 W` solar budget & weight). Driven by a continuous synchronous buck (`HRTIM_C`, `MIC4605-1YM` + `AON7934`) rather than on/off PWM to avoid reverse thermal conduction when idle, with a single-GPIO discrete H-bridge discharging `V_Buck` to `0 V` (`5–10 ms`) before polarity reversal. `SHT31` (`0x44`, `I2C`) enables **dew-point anti-frost** detection alongside fail-safe analog NTCs (`TH1`/`TH2`).
- **BMS (`BQ7692003PW`, `3S`) & Hardware Protection:** High-Side `PACK+` protection (`2× PMOS` `Q23/Q24` + `2× NMOS` `Q22/Q25`) preserving a common ground with `STM32G474`, `BMS_Wake` (`SW2`) with `2× SS24` (`D10/D11`) diode-OR to `TS1` and `MP2315` (`U14`), `I2C` with CRC, `10 mΩ` shunt (`SCD 15.5 A`, `OCD 7.8 A`, `±20 A` Coulomb counter), `REGOUT (3.3 V) → VBAT`, and `< 0°C` charge lockout (`TH3`). `BQ_Alert` routes to `PE12` EXTI (not `HRTIM_FLT1`, since `CC_READY` pulses `ALERT` every `250 ms`). `VBUS` sensing on `PA7` drives `ADC2_IN4 + COMP2_INP → HRTIM_FLT` for fast hardware overvoltage clamping (`~13.5 V`).
- **`CAN 2.0B` (`500 kbps`, `3.3 V`-only Trailer Rail), Truck-Charging Boost & OVP:** Selected **`SN65HVD230`** (`FDCAN2` on `STM32` ↔ `TWAI` on Secondary `ESP32` `GPIO 21/22`) with `120 Ω` end terminations and standby pin control in `Stop 1`. Ground is referenced to the truck BMS `P-` (isolated CAN rejected for cost); because charging through `P-` bypasses `C-` on separate-port BMSes, safe charging/OVP relies on: (1) **CAN heartbeat + dual-sensor cross-check** between trailer `V_ChgTrk` and truck `MainESP` 4S voltage (`> 0.3–0.5 V` mismatch or `> 1 s` timeout disables Boost), (2) **periodic brief Boost-OFF voltage checks** (measuring at `I = 0` to eliminate umbilical wire/diode voltage-drop error on the shared charging line), and (3) internal `COMP → HRTIM_FLT` + `2 A` fuse + `SMBJ17A/18A` TVS (no external `TL431` OVP stage). Using an **asynchronous Boost** (`1×` Low-Side MOSFET + `40 V` Schottky, `~0.16 W` loss at `0.4 A`) physically blocks `16.8 V → 12.6 V` back-feed on failure, and placing a blocking Schottky diode (and/or fuse) at the **truck end** of the umbilical protects the cable itself if severed or shorted (source-side protection, even though the 1:15 scale model lacks a grounded metal chassis).
- **External I2C EEPROM (`M24C64-WDW6TP`, `8 KB`, `SOIC-8`) for Temperature Datalogging:** Chosen over `STM32G474` internal Flash (`10k` erase cycles, `2 KB` page erase) and `24C16` (claims all `0x50–0x57` addresses) for higher endurance (`4M` write cycles, byte/32 B page writes), persistence across full-chip firmware erases, and cheap, pin-to-pin replaceable/upgradable storage (`24C32`–`24C512` / I2C FRAM on the same `SOIC-8` footprint and 16-bit addressing). Stores `4,096` `int16_t` samples (`~42.6 days @ 15 min` / `~170 days @ 1 h`) or `1,365` timestamped `6 B` records. Logs are fetched on demand via `CAN → ESP-NOW` to the remote, with SWD/`Tag-Connect` (`TC2030-NL`) debug dump fallback (no USB-C port needed on the trailer board).
- **Low-Power (`Stop 1` + `LSE` RTC) & Local UI:** `Stop 1` (`~7 µA` MCU average, `2 min` RTC wakeup via `32.768 kHz` `LSE` crystal) with EXTI wakeup from solar panel `V_OC` comparator, tractor presence pin, or 3 local buttons (`1 MΩ` external pull-ups). Multiplexed 7-segment display driven directly via `Q26–Q28` NPN digit transistors; `Tag-Connect TC2030-NL` SWD + `SWO` (`PB3`).
- **Mechanical Trailer Brakes:** 3-axle servo-actuated capstan band brakes ($T_2 = T_1 e^{\mu\theta}$, spring-steel tape on metal drums, fail-safe auto-apply on uncoupling) selected over regenerative/dynamic braking (rejected analytically: `7 kg @ 1 m/s = 3.5 J` vs `67 kJ` `3S` pack, and braking torque vanishes at low speed).
