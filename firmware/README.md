# Firmware

ESP32 firmware (Arduino IDE / ESP32 Arduino Core 3.x) for the truck and handheld remote control.

## Nodes
| Directory | Board / MCU | Role |
| :--- | :--- | :--- |
| [`libraries/TruckProtocol/`](libraries/TruckProtocol/) | Shared header | `ESP-NOW` / `UART` packet structs, button/gear/fault constants, calibration & checksum helpers |
| [`remote/remote_esp32/`](remote/remote_esp32/) | `ESP32-WROOM-32` | `74HC165` buttons, 3× 16-sample averaged analog inputs, `SSD1306` OLED, `ESP-NOW` TX/telemetry, 5 s WDT |
| [`truck-master/truck_master_esp32/`](truck-master/truck_master_esp32/) | `ESP32-WROOM-32U` | `ESP-NOW` RX/telemetry, `BTS7960` motor drive (`20 kHz` PWM + `5 kHz` brake), `PCNT` RPM, steering servo, virtual gearbox, `UART2` bridge, 5 s WDT |
| [`truck-secondary/truck_secondary_esp32/`](truck-secondary/truck_secondary_esp32/) | `ESP32-WROOM-32` | Dual-core isolated `I2S + DMA` wavetable audio (`PCM5102`), `2× 74HCT595` lighting, high beam, PWM smoke generator, interim `UART1` trailer link, 5 s WDT |
| `trailer-stm32/` | `STM32G474VET6` | *Hardware prototyping in progress* |

## Setup (`TruckProtocol` & `secrets.h`)
1. Copy [`libraries/TruckProtocol/`](libraries/TruckProtocol/) into your Arduino sketchbook `libraries/` folder (or pass `--libraries firmware/libraries` when compiling with `arduino-cli`).
2. Device-specific ESP32 MAC addresses are kept out of Git via `*secrets*.h` in `.gitignore`:

```bash
cp firmware/remote/remote_esp32/secrets.h.example firmware/remote/remote_esp32/secrets.h
cp firmware/truck-master/truck_master_esp32/secrets.h.example firmware/truck-master/truck_master_esp32/secrets.h
```

Edit each `secrets.h` with the peer ESP32's STA MAC address (`{0xXX, 0xXX, 0xXX, 0xXX, 0xXX, 0xXX}`).

Note: Master and Secondary must be flashed together because `SlaveReply` (`0xBB`) uses a 5-byte frame with an XOR checksum.

## Dependencies
- **ESP32 Arduino Core 3.x** (uses `ledcAttach()`, `esp_task_wdt_reconfigure()`, and `esp_now` `wifi_tx_info_t` callback signatures)
- **Libraries:** `TruckProtocol` (included in `firmware/libraries/`), `Adafruit GFX Library`, `Adafruit SSD1306` (Remote), `Meccanoid` (Truck Master)

## Audio Assets
The 9 included `.h` wavetables (`16-bit PCM @ 16 kHz`) in `truck-secondary/truck_secondary_esp32/` are converted from *Scania V8 Stock Sound Mod* and *Sound Fixes Pack* community sound packs (unused `rev_sound_data.h` omitted). These third-party audio assets remain under their original licenses and are excluded from the repository's GPLv3 license; verify redistribution terms before republishing them separately.
