# Bench Measurements & Validation

This directory stores oscilloscope captures (`Rigol DHO804`), IR thermal images (`Thermal Master P1`), and experimental validation logs.

## Summary of Recorded Results

### 1. `MP2315` (`3.3 V` Buck Rail) — Oscilloscope Validation
| Test Condition | Input (`V_IN`) | Load | Measured Ripple / Droop | Notes |
| :--- | :---: | :---: | :---: | :--- |
| No-load (AAM mode) | `~6–8 V` | `0 mA` | `50 mV` peak every `14 ms` (~1.5%) | Normal pulse-skipping behavior |
| Steady CCM | `6.0 V` | `18 Ω` (`183 mA`) | `35 mVpp` (~1.0%) | Clean switching waveform |
| Load transient | `5.5 V` | `10 Ω` (`330 mA`) | `70 mVpp` max (~2.1%) | `V_min = 3.23 V` (safe margin above `2.6 V` ESP32 BOD) |
| 2S Li-Ion max | `8.2 V` | Active | `110 mVpp` (`3.24–3.35 V`) | Within `3.0–3.6 V` ESP32 spec |

### 2. `MC7805` (`10 V → 5 V`, Smoke Subsystem) — Thermal Validation
Ambient temperature $T_A = 22^\circ\text{C}$, average load $I_{avg} = 125\text{ mA}$ ($P_D = 0.625\text{ W}$):
- **Bare TO-220 (natural convection):** `62°C` measured (vs. `62.6°C` calculated, `< 1%` error).
- **With forced airflow:** `48°C` measured.
- **With aluminum heatsink + thermal compound:** `38°C` heatsink (`T_J ≈ 41.4°C`, well below `125°C` limit).

### 3. Traction Motor & `BTS7960` — Current & Back-EMF
- **Current spikes (`49 mΩ` shunt, `80%` PWM at `1 kHz`):** `0.99 V` peak $\Rightarrow$ **`20.2 A` peak** (`6 A` average) $\rightarrow$ resolved by increasing PWM frequency to `20 kHz`.
- **Back-EMF (`8–10 km/h`):** `14 Vpp` measured on oscilloscope $\rightarrow$ mitigated with `1000–2200 µF / 35–50 V` bulk capacitance + TVS clamping on `4S` (`16.8 V`).

---

*Add oscilloscope `.png` captures and thermal photos in this folder (e.g., `mp2315_transient.png`, `mc7805_thermal.png`).*
