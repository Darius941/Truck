# Firmware

ESP32 firmware (Arduino IDE / ESP32 Arduino Core 3.x) for the truck and handheld remote control.

## Nodes
| Directory | Board / MCU | Role |
| :--- | :--- | :--- |
| [`remote/remote_esp32/`](remote/remote_esp32/) | `ESP32-WROOM-32` | `74HC165` buttons, 3× analog inputs, `SSD1306` OLED, `ESP-NOW` TX/telemetry, 5 s WDT |
| [`truck-master/truck_master_esp32/`](truck-master/truck_master_esp32/) | `ESP32-WROOM-32U` | `ESP-NOW` RX/telemetry, `BTS7960` motor drive (`20 kHz` PWM + `5 kHz` brake), `PCNT` RPM, steering servo, virtual gearbox, `UART2` bridge |
| [`truck-secondary/truck_secondary_esp32/`](truck-secondary/truck_secondary_esp32/) | `ESP32-WROOM-32` | Dual-core isolated `I2S + DMA` wavetable audio (`PCM5102`), `2× 74HCT595` lighting, high beam, PWM smoke generator, interim `UART1` trailer link |
| `trailer-stm32/` | `STM32G474VET6` | *Hardware prototyping in progress* |

## Setup (`secrets.h`)
Device-specific ESP32 MAC addresses are kept out of Git via `*secrets*.h` in `.gitignore`:

```bash
cp firmware/remote/remote_esp32/secrets.h.example firmware/remote/remote_esp32/secrets.h
cp firmware/truck-master/truck_master_esp32/secrets.h.example firmware/truck-master/truck_master_esp32/secrets.h
```

Edit each `secrets.h` with the peer ESP32's STA MAC address (`{0xXX, 0xXX, 0xXX, 0xXX, 0xXX, 0xXX}`).

## Dependencies
- **ESP32 Arduino Core 3.x** (uses `ledcAttach()` and `esp_now` `wifi_tx_info_t` callback signatures)
- **Libraries:** `Adafruit GFX Library`, `Adafruit SSD1306` (Remote), `Meccanoid` (Truck Master)

## Audio Assets
The 9 included `.h` wavetables (`16-bit PCM @ 16 kHz`) in `truck-secondary/truck_secondary_esp32/` are converted from *Scania V8 Stock Sound Mod* and *Sound Fixes Pack* community sound packs (unused `rev_sound_data.h` omitted). Verify redistribution terms before republishing audio headers separately.
