# Bench Measurements & Validation

This directory stores oscilloscope captures (`Rigol DHO804`), IR thermal images (`Thermal Master P1`), and experimental validation logs.

## Summary of Recorded Results

### 1. `MP2315` (`3.3 V` Buck Rail) — Oscilloscope Validation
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
      <img src="mp2315_3v3_noload_aam.jpg" alt="MP2315 3.3V No-load AAM pulse skipping" width="100%" /><br/>
      <sub><b>No-load AAM pulse-skipping (~50 mV / ~14 ms)</b></sub>
    </td>
    <td align="center" width="33%">
      <img src="mp2315_3v3_18ohm_ripple_bench.jpg" alt="MP2315 3.3V 18 ohm CCM ripple and bench setup" width="100%" /><br/>
      <sub><b>Steady CCM ripple @ 18 Ω (32.75 mVpp) & bench setup</b></sub>
    </td>
    <td align="center" width="33%">
      <img src="mp2315_3v3_11ohm_risetime.jpg" alt="MP2315 3.3V 11 ohm soft-start rise time" width="100%" /><br/>
      <sub><b>Soft-start rise time @ 11 Ω (1.34 ms)</b></sub>
    </td>
  </tr>
</table>

### 2. Thermal & Power-Chain Validation

#### `MC7805` / `L7805` (`10 V → 5 V`, Smoke Subsystem)
Ambient temperature $T_A = 22^\circ\text{C}$, average load $I_{avg} = 125\text{ mA}$ ($P_D = 0.625\text{ W}$):
- **Bare TO-220 (natural convection):** `62°C` measured (vs. `62.6°C` calculated, `< 1%` error).
- **With forced airflow:** `48°C` measured.
- **With aluminum heatsink + thermal compound:** `38°C` heatsink (`T_J ≈ 41.4°C`, well below `125°C` limit).

#### Truck Mainboard (`TCU`) `AMS1117-3.3` LDOs & Rail Efficiency (Rev 1.0)
- **Master `ESP32-WROOM-32U` LDO (`U101`, active RF TX):** **`68°C`** measured (acceptable for Rev 1.0).
- **Secondary `ESP32-WROOM-32` LDO (`U102`):** **`45°C`** measured.
- **Overall `MP2315 (5 V) → AMS1117 (3.3 V)` chain efficiency:** **`≈ 59%`** (documented Rev 1.0 baseline; Rev 2.0 target is `~90%` via a dedicated `3.3 V` synchronous buck).

### 3. Traction Motor & `BTS7960` — Current & Back-EMF
- **Current spikes (`49 mΩ` shunt, `80%` PWM at `1 kHz`):** `0.99 V` peak $\Rightarrow$ **`20.2 A` peak** (`6 A` average) $\rightarrow$ resolved by increasing PWM frequency to `20 kHz`.
- **Back-EMF (`8–10 km/h`):** `14 Vpp` measured on oscilloscope $\rightarrow$ mitigated with `1000–2200 µF / 35–50 V` bulk capacitance + TVS clamping on `4S` (`16.8 V`).

---

## 4. Planned Validation — Solar Trailer & MPPT Research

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
