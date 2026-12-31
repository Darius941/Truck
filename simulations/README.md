# LTspice Simulations

This directory contains circuit simulations used to validate power-stage behavior before hardware bring-up.

---

## 1. MPPT Buck Converter — Duty-Cycle Sweep (`MPPT.asc`)

Conceptual LTspice simulation validating the photovoltaic cell model and demonstrating the power-transfer gain of Maximum Power Point Tracking (MPPT) on a fixed `10 Ω` load.

### Simulation Parameters
- **PV panel model:** Current source `I_sc = 500 mA`, `.model PV_Diode D(Is=1e-10 N=36)`, `R_shunt = 1 kΩ`, `R_series = 10 mΩ`, `C_in = 1 mF`
- **Buck stage:** `f_sw = 25 kHz` (`T = 40 µs`), `L = 220 µH`, `C_out = 220 µF`, `R_load = 10 Ω`
- **Sweep & measurement:** `.step param D 0.1 1.0 0.05`, `.meas TRAN AvgPowerOutput AVG V(Vo)*I(Rload) FROM 20m TO 25m`

![MPPT Buck Converter — Output Power vs. Duty Cycle](mppt_power_vs_duty.png)

### Key Result
- **Maximum Power Point (MPP):** **`8.91 W`** at **`D = 0.50`**
- **No MPPT (`D = 1.00`, direct connection):** **`4.66 W`**
- **Power loss without MPPT:** **`-4.24 W` (`-47.6%`)**

*(Note: This `25 kHz` resistive-load simulation validates the PV model and steady-state MPP behavior; the final trailer PCB implements a 3-channel `250 kHz` synchronous `120°`-interleaved buck stage using `IRLML0060TRPbF` + `MIC4605-1YM` into the `3S` Li-ion pack.)*

### `.meas` Sweep Data (`20–25 ms` window)

| Step | Duty Cycle (`D`) | `AVG(V(Vo)*I(Rload))` [W] | % of MPP | Notes |
| :---: | :---: | :---: | :---: | :--- |
| 1 | `0.10` | `1.12` | `12.5%` | |
| 2 | `0.15` | `2.27` | `25.4%` | |
| 3 | `0.20` | `3.48` | `39.0%` | |
| 4 | `0.25` | `4.87` | `54.7%` | |
| 5 | `0.30` | `6.35` | `71.3%` | |
| 6 | `0.35` | `7.38` | `82.8%` | |
| 7 | `0.40` | `8.20` | `92.1%` | |
| 8 | `0.45` | `8.83` | `99.2%` | |
| **9** | **`0.50`** | **`8.91`** | **`100.0%`** | **MPP Peak** |
| 10 | `0.55` | `8.83` | `99.2%` | |
| 11 | `0.60` | `8.83` | `99.1%` | |
| 12 | `0.65` | `8.76` | `98.3%` | |
| 13 | `0.70` | `8.43` | `94.6%` | |
| 14 | `0.75` | `7.85` | `88.1%` | |
| 15 | `0.80` | `7.25` | `81.4%` | |
| 16 | `0.85` | `6.59` | `74.0%` | |
| 17 | `0.90` | `5.94` | `66.7%` | |
| 18 | `0.95` | `5.29` | `59.3%` | |
| **19** | **`1.00`** | **`4.66`** | **`52.4%`** | **No MPPT (`-47.6%`)** |
