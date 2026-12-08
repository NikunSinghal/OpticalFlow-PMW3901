# LiteWing PMW3901MB + VL53L1X Optical Flow & ToF Fusion

STM32F411CEU6 firmware + Python live Kalman fusion & graphing dashboard for the **LiteWing Positioning Module** (**PMW3901MB** over SPI1 + **VL53L1X** ToF over I2C1, streamed via USB CDC Virtual COM Port).

## Hardware Wiring (STM32F411CEU6)

| LiteWing Signal | STM32F411 Pin | Peripheral |
|---|---|---|
| 3V3 | 3.3V | Power |
| GND | GND | Ground |
| PMW3901 SCK | `PA5` | `SPI1_SCK` (1.5 MHz, Mode 3) |
| PMW3901 MISO | `PA6` | `SPI1_MISO` |
| PMW3901 MOSI | `PA7` | `SPI1_MOSI` |
| PMW3901 CS | `PA4` | `PMW_CS` (GPIO Output) |
| VL53L1X SCL | `PB6` | `I2C1_SCL` (400 kHz) |
| VL53L1X SDA | `PB7` | `I2C1_SDA` (400 kHz) |
| USB D- / D+ | `PA11` / `PA12` | `USB_OTG_FS` (CDC VCP) |

## Build & Flash (STM32CubeIDE)

1. Open `OpticalFLOW.ioc` in STM32CubeIDE and run **Device Configuration Tool Code Generation** (`Alt+K` or `Ctrl+S`) so CubeMX generates the `SPI1`, `I2C1`, `USB_OTG_FS`, `USB_DEVICE` middleware, and `96 MHz / 48 MHz USB` clock files while preserving all `USER CODE` sections in `Core/Src/main.c` and `Core/Inc/main.h`.
2. Build (`Ctrl+B`) and flash to the STM32F411CEU6.

## Python Live Visualization

Install dependencies:

```bash
pip install -r tools/requirements.txt
```

Run with hardware connected over USB:

```bash
python tools/flow_visualizer.py
# Or specify port and CSV logging:
python tools/flow_visualizer.py --port COM5 --csv flight_log.csv
```

Test without hardware (synthetic simulation) or replay a log:

```bash
python tools/flow_visualizer.py --demo
python tools/flow_visualizer.py --replay flight_log.csv --recompute
```

Press **`R`** in the graph window to clear the trajectory and buffers.
