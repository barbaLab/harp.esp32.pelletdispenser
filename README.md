# Harp ESP32 Pellet Dispenser

Firmware for an AI-Thinker-style ESP32-CAM Harp device that combines a servo pellet dispenser with camera-based pellet detection. Harp messages use TCP or UART0, synchronization is received on UART2/GPIO2, and diagnostic logs use Bluetooth Classic SPP.

This repository is an application of [`harp.core.esp32`](https://github.com/barbaLab/harp.core.esp32), not the core component itself.

## Device summary

| Item | Value |
| --- | --- |
| Target | original ESP32 with camera and PSRAM |
| Device name / tag | `Pellet Dispenser` / `PD` |
| `WhoAmI` | 1 |
| Hardware version | 1.0 |
| Firmware version | 0.1 |
| Host transport | TCP or UART0 (TX GPIO1, RX GPIO3, 921600 baud) |
| Diagnostics | Bluetooth SPP device `ESP32CAM-LOG` |
| Synchronization | receiver on UART2 RX GPIO2; no sync TX |
| App register range | 36–41 |

## Functionality

- **Status LED:** on-board monochrome indicator with mode control.
- **Dispenser:** servo target expressed as 0–100%, interpolated between configured rest and dispense angles.
- **Detector:** grayscale ESP32-CAM capture, background differencing, 48 × 48 ROI, and an embedded TensorFlow Lite Micro classifier.
- **Monitoring:** one-shot detection or repeated detection every 500 ms.
- **Networking:** optional Wi-Fi/TCP client from the core at addresses 32–35.

## Register overview

| Address | Register | Access | Purpose |
| ---: | --- | --- | --- |
| 36 | `STATUS_LED_MODE` | R/W | indicator mode |
| 37 | `DISPENSER_POSITION` | R/W | target/reported position, 0–100% |
| 38 | `DISPENSER_CONFIG` | R/W | `[speed, rest angle, dispense angle]` |
| 39 | `DETECTOR_OPERATION` | R/W | background capture, one-shot, or monitoring |
| 40 | `DETECTOR_CLASS` | R | latest classification |
| 41 | `DETECTOR_CONFIDENCE` | R | latest model confidence |

See the [complete register map](docs/register-map.md). Application registers start at 36 because addresses 32–35 are reserved for networking.

## Hardware defaults

| Device | Configuration |
| --- | --- |
| Camera | AI-Thinker ESP32-CAM pin map, grayscale QQVGA 160 × 120, 20 MHz XCLK |
| PSRAM | required for the detector tensor arena |
| Servo | GPIO14, 50 Hz, LEDC timer 1/channel 1 |
| Indicator LED | GPIO33 |
| Sync RX | UART2 on GPIO2 |
| Harp UART | UART0 on GPIO1/3 |

The camera occupies LEDC timer 0/channel 0, so the servo deliberately uses a separate timer/channel. See [Hardware](docs/hardware.md).

## Build

ESP-IDF 6 or later is required. The `harp_core_esp32` dependency resolves from the upstream Git repository:

```yaml
dependencies:
  harp_core_esp32:
    git: https://github.com/barbaLab/harp.core.esp32.git
    version: main
```

If you need to use a local copy of `harp.core.esp32`, replace the `git:` field with an absolute or relative `path:` pointing to that directory. Then:

```sh
idf.py set-target esp32
idf.py build
idf.py flash
```

Disable the ESP-IDF console on UART0. Text logs on the Harp UART corrupt binary frames. The application initializes Bluetooth SPP, waits through a three-second boot countdown, and then starts its Harp and application tasks on separate CPU cores.

## Detector workflow

1. Write the background-capture bit to address 39 with the dispenser empty.
2. Write the one-shot bit for one classification, or the monitor bit for a classification every 500 ms.
3. Wait for an event on address 39.
4. Read class at address 40 and confidence at address 41.
5. Write zero to address 39 to stop monitoring.

Background capture is a prerequisite in the current implementation. See [Detector](docs/detector.md).

## Current limitations

- A dispenser command received while motion is active is acknowledged but ignored.
- Detector inference can consume stale/uninitialized tensor input if detection runs before background and centroid initialization.
- Detector reset/reinitialization does not fully release model/interpreter allocations.
- Application registers marked non-volatile are not persisted by the current core.
- Repeated module resets may duplicate tasks or timers and need regression testing.
- The repository currently contains no test suite.