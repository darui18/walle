# Wall-E ESP-IDF Controller

This repository contains a Wall-E robot controller converted from Arduino sketches to native **ESP-IDF** projects, plus the existing Raspberry Pi / Flask web interface.

## ESP-IDF projects

### Main robot firmware

The repository root is an ESP-IDF project:

```bash
idf.py set-target esp32
idf.py build
idf.py flash monitor
```

Main firmware files live in `main/`:

- `walle_main.cpp` starts from `app_main()` and replaces Arduino `setup()` / `loop()` with a FreeRTOS-friendly ESP-IDF loop.
- `Pca9685.*` drives the PCA9685 servo board directly through ESP-IDF I2C APIs.
- `MotorController.*` drives the track motors with ESP-IDF GPIO and LEDC PWM APIs.
- `OledDisplay.*` draws the battery indicator on an SSD1306-compatible 128x64 OLED without Arduino/U8g2.
- `animations.*` contains the Wall-E servo animation presets.
- `walle_config.hpp` centralizes ESP32 GPIO, I2C, UART, ADC, and LEDC channel settings.

The ESP-IDF API calls in the firmware are documented with Chinese code comments so you can see what each API/function does at the call site.

### Servo calibration firmware

`wall-e_calibration/` is a separate ESP-IDF project used to calibrate servo min/max positions:

```bash
cd wall-e_calibration
idf.py set-target esp32
idf.py build
idf.py flash monitor
```

Serial monitor commands during calibration:

- `a`: decrease by 10 PWM counts
- `d`: increase by 10 PWM counts
- `z`: decrease by 1 PWM count
- `c`: increase by 1 PWM count
- `n`: confirm the current position and move to the next calibration point

After calibration, copy the printed `preset` array into `main/walle_main.cpp`.

## Default ESP32 wiring

Adjust these values in `main/walle_config.hpp` if your board uses different pins.

| Function | Default GPIO |
| --- | --- |
| Left motor direction | GPIO12 |
| Right motor direction | GPIO13 |
| Left motor PWM | GPIO10 |
| Right motor PWM | GPIO11 |
| Left brake | GPIO9 |
| Right brake | GPIO8 |
| Servo enable / PCA9685 OE | GPIO7 |
| Buzzer | GPIO4 |
| External UART RX | GPIO2 |
| External UART TX | GPIO3 |
| I2C SDA | GPIO21 |
| I2C SCL | GPIO22 |

> Note: Some ESP32 modules reserve GPIO6-GPIO11 for flash. If your board does, move the PWM/brake pins in `main/walle_config.hpp` before flashing.

## Web interface

The Flask web interface remains under `web_interface/`. It sends the same serial command protocol as before, so it can talk to the ESP32 over USB serial or a configured UART bridge.
