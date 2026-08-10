# Hardware

## AI-Thinker camera pin map

| Camera signal | GPIO |
| --- | ---: |
| Power-down | 32 |
| Reset | not connected (`-1`) |
| XCLK | 0 |
| SCCB SDA / SCL | 26 / 27 |
| D7…D0 | 35, 34, 39, 36, 21, 19, 18, 5 |
| VSYNC / HREF / PCLK | 25 / 23 / 22 |

The camera is configured for grayscale QQVGA frames (160 × 120), 20 MHz XCLK, and one frame buffer. The implementation discards the first capture and uses the next frame.

## Other peripherals

| Function | Peripheral | GPIO | Notes |
| --- | --- | ---: | --- |
| Servo | LEDC timer 1/channel 1 | 14 | 50 Hz, 500–2500 µs nominal |
| Indicator LED | digital output | 33 | confirm active polarity on the board |
| Harp host TX/RX | UART0 | 1 / 3 | 921600 baud; console disabled |
| Sync RX | UART2 remapped | 2 | receiver only, 100 kbit/s |
| Diagnostics | Bluetooth Classic | n/a | SPP rather than UART text logs |

UART2 is valid when remapped to GPIO2. Avoid its default flash-connected pins.

## Servo geometry

The default dispenser configuration is:

| Parameter | Default |
| --- | ---: |
| Speed | 90°/s |
| Rest angle | 93° |
| Dispense angle | 5° |
| Host position | 0–100% interpolated rest → dispense |

Confirm servo direction, horn alignment, endpoints, and obstruction behavior before attaching the mechanism. The firmware does not currently implement current sensing or a mechanical timeout.

## Boot and strapping pins

GPIO0 and GPIO2 participate in ESP32 boot strapping. Camera XCLK uses GPIO0 and sync uses GPIO2 after boot; external circuits must not force boot-invalid levels during reset. UART0 also emits ROM boot text before the application takes control.

## PSRAM

The detector allocates a 40 KiB TensorFlow Lite Micro arena from PSRAM and aborts detector initialization if PSRAM is unavailable.

## Power

Do not power a loaded servo from a marginal ESP32-CAM regulator. Use a supply sized for stall current, share ground, and protect the ESP32 rail from servo transients. Camera, Wi-Fi, Bluetooth, and servo activity can overlap and create significant current peaks.
