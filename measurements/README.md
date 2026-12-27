# Bench Measurements & Validation

This directory stores oscilloscope captures (`Rigol DHO804`), IR thermal images (`Thermal Master P1`), and experimental validation logs.

## Summary of Recorded Results

### 1. TRU (Remote Control) — `MP2315` `3.3 V` Buck Rail (Bench Validation)
*Captured on the standalone TRU PCB (unloaded / discrete resistor loads) so AAM pulse-skipping behavior is clearly visible at no load.*

| Test Condition | Input (`V_IN`) | Load | Measured Ripple / Droop | Notes |
| :--- | :---: | :---: | :---: | :--- |
| No-load (AAM mode) | `~6–8 V` | `0 mA` | `50 mV` peak every `14 ms` (~1.5%) | Normal pulse-skipping behavior |
| Steady CCM | `6.0 V` | `18 Ω` (`183 mA`) | `32.75 mVpp` (~`35 mVpp`, ~1.0%) | Clean switching waveform (see Rigol capture below) |
| Soft-start rise time | `~6–8 V` | `11 Ω` (`300 mA`) | `RiseTime = 1.34 ms` | Smooth monotonic ramp, no overshoot |
| Load transient | `5.5 V` | `10 Ω` (`330 mA`) | `70 mVpp` max (~2.1%) | `V_min = 3.23 V` (safe margin above `2.6 V` ESP32 BOD) |
| 2S Li-Ion max | `8.2 V` | Active | `110 mVpp` (`3.24–3.35 V`) | Within `3.0–3.6 V` ESP32 spec |

#### Oscilloscope Captures (`MP2315` 3.3 V Rail)

<table>
  <tr>
    <td align="center" width="33%">
      <img src="mp2315_3v3_noload_aam.png" alt="MP2315 3.3V No-load AAM pulse skipping" width="100%" /><br/>
      <sub><b>No-load AAM pulse-skipping (~50 mV / ~14 ms)</b></sub>
    </td>
    <td align="center" width="33%">
      <img src="mp2315_3v3_18ohm_ripple.png" alt="MP2315 3.3V 18 ohm CCM ripple" width="100%" /><br/>
      <sub><b>Steady CCM ripple @ 18 Ω (32.75 mVpp)</b></sub>
    </td>
    <td align="center" width="33%">
      <img src="mp2315_3v3_11ohm_risetime.png" alt="MP2315 3.3V 11 ohm soft-start rise time" width="100%" /><br/>
      <sub><b>Soft-start rise time @ 11 Ω (1.34 ms)</b></sub>
    </td>
  </tr>
</table>

### 2. TCU (Truck Mainboard) — Live Motor Load & Hard-Brake Power Integrity
*Captured directly on the running truck (`Rigol DHO804`, AC-coupled `~` on `CH1`).*

#### A. Hard-Brake Transient & Bus Isolation (`2nd Gear`, `25%` Duty → Hard Brake)
| Measurement Point | Coupling / Scale | Measured Result | Notes |
| :--- | :---: | :---: | :--- |
| **Motor connector** | AC, `5 V/div`, `1 ms/div` | **`-11.28 V`** braking spikes | `20.0 kHz` PWM drive (`+12.33 V` / `-4.5 V` around AC mean) transitioning into active brake |
| **`BTS7960` power-in** | AC, `500 mV/div`, `1 ms/div` | **`~809 mVpp`** (`+392 / -417 mV`) | `20 kHz` drive ripple → `5 kHz` (`200 µs`) braking pulses |
| **TCU board power-in** | AC, `100 mV/div`, `2 ms/div` | **`~300 mVpp`** (`+174 / -126 mV`) | Smooth recovery, no sharp braking spikes (~`2.7×` attenuation via Star Grounding + local bulk cap at `BTS7960`) |

<table>
  <tr>
    <td align="center" width="33%">
      <img src="tcu_motor_hard_brake.png" alt="Motor connector 20 kHz PWM to hard brake (-11.28 V spike)" width="100%" /><br/>
      <sub><b>Motor connector: `20 kHz` → hard brake (`-11.28 V` spikes)</b></sub>
    </td>
    <td align="center" width="33%">
      <img src="bts7960_vin_hard_brake.png" alt="BTS7960 power-in AC-coupled hard brake (~809 mVpp)" width="100%" /><br/>
      <sub><b>`BTS7960` power-in: `~809 mVpp` (`5 kHz` brake pulses)</b></sub>
    </td>
    <td align="center" width="33%">
      <img src="tcu_vin_hard_brake.png" alt="TCU board power-in AC-coupled hard brake (~300 mVpp)" width="100%" /><br/>
      <sub><b>TCU power-in: `~300 mVpp` (`~2.7×` attenuated)</b></sub>
    </td>
  </tr>
</table>

#### B. Power-Tree Ripple Attenuation (Normal Motor Load at `25%` Duty)
| Rail / Probe Point | Coupling / Scale | Measured Ripple / Droop | Notes |
| :--- | :---: | :---: | :--- |
| **TCU `V_BAT` input** | AC, `50 mV/div`, `100 µs/div` | **`133.5 mVpp`** (`+54.9 / -78.5 mV`) | `20 kHz` motor PWM ripple coupled onto `4S` bus |
| **TCU `5 V` `MP2315` output** | AC, `50 mV/div`, `10 µs/div` | **`36.1 mVpp`** (`0.72%`, `+17.6 / -18.5 mV`) | Clean CCM switching under live load |
| **TCU `10 V` `MP2315` output** | AC, `50 mV/div`, `5 µs/div` | **`62.5 mVpp`** (`0.62%`, `+36.9 / -25.6 mV`) | Clean CCM switching (`520.9 kHz`) |
| **`ESP #1` (Master) `3.3 V` (`U101`)** | AC, `10 mV/div`, `10 ms/div` | **`43.1 mVpp`** (`-28.7 mV` max droop) | Shows `20 ms` (`50 Hz`) ESP-NOW RX/TX bursts; `< 10 mVpp` baseline between packets |
| **`ESP #2` (Secondary) `3.3 V` (`U102`)** | AC, `5 mV/div`, `20 ms/div` | **`12.65 mVpp`** (`0.38%`, `+6.46 / -6.19 mV`) | Completely isolated from `ESP #1` RF bursts (dual LDO + $\pi$ ferrite-bead star rails for I2S audio) |

<table>
  <tr>
    <td align="center" width="33%">
      <img src="tcu_vbat_25pct_load.png" alt="TCU V_BAT input ripple at 25% duty (133.5 mVpp)" width="100%" /><br/>
      <sub><b>TCU `V_BAT` input (`133.5 mVpp`, `20 kHz` motor PWM)</b></sub>
    </td>
    <td align="center" width="33%">
      <img src="tcu_5v_buck_25pct_load.png" alt="TCU 5 V MP2315 output ripple at 25% duty (36.1 mVpp)" width="100%" /><br/>
      <sub><b>TCU `5 V` `MP2315` (`36.1 mVpp`, `0.72%`)</b></sub>
    </td>
    <td align="center" width="33%">
      <img src="tcu_10v_buck_25pct_load.png" alt="TCU 10 V MP2315 output ripple at 25% duty (62.5 mVpp)" width="100%" /><br/>
      <sub><b>TCU `10 V` `MP2315` (`62.5 mVpp`, `520.9 kHz`)</b></sub>
    </td>
  </tr>
</table>

<table>
  <tr>
    <td align="center" width="50%">
      <img src="tcu_esp1_3v3_espnow_load.png" alt="ESP #1 Master 3.3 V rail showing 20 ms ESP-NOW bursts" width="100%" /><br/>
      <sub><b>`ESP #1` (Master) `3.3 V` — `43.1 mVpp` (`20 ms` ESP-NOW RX/TX bursts)</b></sub>
    </td>
    <td align="center" width="50%">
      <img src="tcu_esp2_3v3_25pct_load.png" alt="ESP #2 Secondary 3.3 V rail clean under load (12.65 mVpp)" width="100%" /><br/>
      <sub><b>`ESP #2` (Secondary) `3.3 V` — `12.65 mVpp` (isolated from `ESP #1` RF bursts)</b></sub>
    </td>
  </tr>
</table>

### 3. Thermal & Power-Chain Validation

#### IR Thermography (`Thermal Master P1`)
*Stabilized for `3 min` under each load condition; harnesses disconnected immediately before capture for an unobstructed PCB view. Supply voltages: **`15.6 V`** (TCU, `4S` Li-ion) and **`7.5 V`** (TRU, `2S` Li-ion).*

| Board & Condition | `V_BAT` | Hotspot (`Max`) | Center | `Min` | Notes |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **TCU — Idle** | `15.6 V` | **`27.0°C`** | `18.9°C` | `15.7°C` | `1× 5 V MP2315 → 2× AMS1117-3.3` (one per ESP32); lights & smoke OFF |
| **TCU — All Lights ON** | `15.6 V` | **`38.8°C`** | `29.3°C` | `16.9°C` | LED driver stage (`TPS92630-Q1` / `PT4205` / `TD62783AD`) |
| **TCU — Smoke Generator Active** | `15.6 V` | **`45.8°C`** | `27.4°C` | `12.8°C` | `L7805` (`U502`); pump & piezo nebulizer pulsed (~`90%` duty, not `100%` continuous) |
| **TRU — Handheld Remote** | `7.5 V` | **`29.7°C`** | `24.0°C` | `15.6°C` | Single direct `3.3 V` `MP2315` buck (no LDO); hotspot on `ESP32` module |

<table>
  <tr>
    <td align="center" width="50%">
      <img src="tcu_idle_thermal.jpg" alt="TCU Idle IR Thermal Capture (15.6 V, 3 min)" width="85%" /><br/>
      <sub><b>TCU — Idle (`15.6 V`, `3 min`, Max `27.0°C`)</b></sub>
    </td>
    <td align="center" width="50%">
      <img src="tcu_all_lights_thermal.jpg" alt="TCU All Lights ON IR Thermal Capture (15.6 V, 3 min)" width="85%" /><br/>
      <sub><b>TCU — All Lights ON (`15.6 V`, `3 min`, Max `38.8°C`)</b></sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="tcu_smoke_gen_thermal.jpg" alt="TCU Smoke Generator Active IR Thermal Capture (15.6 V, 3 min)" width="100%" /><br/>
      <sub><b>TCU — Smoke Generator Active (`15.6 V`, `3 min`, Max `45.8°C`)</b></sub>
    </td>
    <td align="center" width="50%">
      <img src="tru_thermal.jpg" alt="TRU Handheld Remote IR Thermal Capture (7.5 V, 3 min)" width="100%" /><br/>
      <sub><b>TRU — Handheld Remote (`7.5 V`, `3 min`, Max `29.7°C`)</b></sub>
    </td>
  </tr>
</table>

#### `MC7805` / `L7805` (`10 V → 5 V`, Smoke Subsystem — Continuous-Duty Bench Baseline)
Ambient temperature $T_A = 22^\circ\text{C}$, continuous average load $I_{avg} = 125\text{ mA}$ ($P_D = 0.625\text{ W}$):
- **Bare TO-220 (natural convection):** `62°C` measured (vs. `62.6°C` calculated, `< 1%` error).
- **With forced airflow:** `48°C` measured.
- **With aluminum heatsink + thermal compound:** `38°C` heatsink (`T_J ≈ 41.4°C`, well below `125°C` limit).

### 4. Traction Motor & `BTS7960` — Current & Back-EMF
- **Current spikes (`49 mΩ` shunt, `80%` PWM at `1 kHz`):** `0.99 V` peak $\Rightarrow$ **`20.2 A` peak** (`6 A` average) $\rightarrow$ resolved by increasing PWM frequency to `20 kHz`.
- **Back-EMF (`8–10 km/h`):** `14 Vpp` measured on oscilloscope $\rightarrow$ mitigated with `1000–2200 µF / 35–50 V` bulk capacitance + TVS clamping on `4S` (`16.8 V`).

---

## 5. Planned Validation — Solar Trailer & MPPT Research

*Measurements below are planned for the upcoming trailer PCB bring-up and outdoor testing (not yet recorded).*

| Subsystem / Experiment | Target Metrics & Verification Goal |
| :--- | :--- |
| **Trailer `MP2315` (`U14`, `3.3 V` rail)** | Compare measured ripple vs `~9.6 mV` theoretical (`L5 = 6.8 µH`, `2× 22 µF`, `40.2 kΩ / 12.7 kΩ / 33 kΩ` + `33 pF`) and verify `I_EN = 61 µA`. |
| **PV Array `P-V` Curves** | Experimental `P-V` sweeps under direct (`1000 W/m²`), oblique (`400 W/m²`), diffuse (`100 W/m²`), and shaded (`50 W/m²`) conditions. |
| **P&O (Fixed Step) vs IncCond + PI** | Startup convergence time, steady-state oscillation amplitude, irradiance step response, and full-day tracking efficiency. |
| **`120°` Interleaving vs Unsynchronized** | Output voltage ripple and output-capacitor RMS current comparison across active banks (plus DCM behavior on shaded bank). |
| **Peltier Load-Step Perturbation** | Multi-channel MPPT tracking stability **with vs without** a tracking-freeze window during Peltier switching transients. |
| **BMS (`BQ7692003PW`) & `SHT31`** | Verify `SCD` (`15.5 A`), `OCD` (`7.8 A`), `< 0°C` charge lockout (`TH3`), Coulomb counter accuracy, and `SHT31` dew-point anti-frost trigger. |

---

*Additional raw USB `Rigol DHO804` `.png` captures and `Thermal Master P1` IR photos (e.g., `mc7805_thermal.png`) can be added directly in this folder.*
