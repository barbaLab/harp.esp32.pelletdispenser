# Application register map

Application registers occupy addresses 36–41. Addresses 32–35 are the ESP32 core network extension.

| Address | Register | Type / count | Access | Reset default | Events / behavior |
| ---: | --- | --- | --- | --- | --- |
| 36 | `STATUS_LED_MODE` | U8 × 1 | R/W | module default | indicator mode |
| 37 | `DISPENSER_POSITION` | Float × 1 | R/W | 0% | event on completed motion |
| 38 | `DISPENSER_CONFIG` | Float × 3 | R/W | `[90, 93, 5]` | speed/rest/dispense; write currently defective |
| 39 | `DETECTOR_OPERATION_CTRL` | U8 × 1 | R/W | 0 | event after capture/detection/monitor tick |
| 40 | `DETECTOR_OUTPUT_CLASS` | U8 × 1 | R | Unknown | latest class |
| 41 | `DETECTOR_OUTPUT_CONFIDENCE` | Float × 1 | R | current | maximum classifier score |

## Dispenser

`DISPENSER_POSITION` accepts 0–100%. Zero maps to the configured rest angle and 100 maps to the configured dispense angle. Motion is speed limited, and a completion event is emitted on address 37.

A write during active motion is currently acknowledged but ignored. Wait for the completion event before sending another target.

`DISPENSER_CONFIG` is three IEEE-754 floats, in this order:

| Index | Field | Unit |
| ---: | --- | --- |
| 0 | servo speed | degrees/second |
| 1 | rest position | degrees |
| 2 | dispense position | degrees |

## Detector
### Detector operation bits

| Bit | Operation |
| ---: | --- |
| 0 | capture background |
| 1 | run one detection |
| 2 | monitor continuously at 500 ms intervals |

Exactly one operation bit should be set. Writing zero stops monitoring while a monitor run is active; if the detector is not already monitoring, the write is acknowledged without changing the register. A one-shot operation clears after completion. If the detector is already busy with a one-shot operation, a new one-shot request is acknowledged without being queued. Requests with more than one bit set are rejected with a write error.

Completion is signaled with an event on address 39. Read addresses 40 and 41 for the classification result.

### Detector classes

| Value | Class |
| ---: | --- |
| 0 | Invalid |
| 1 | Multiple pellets |
| 2 | No pellet |
| 3 | Single pellet |
| 255 | Unknown |

Confidence is the maximum output score from the embedded classifier; the firmware does not apply a separate acceptance threshold.

### LED

`STATUS_LED_MODE` selects how the indicator behaves:

| Value | Mode | Note |
| ---: | --- | --- |
| 0 | Off | LED is off. |
| 1 | On | LED stays on at full brightness. |
| 2 | Auto | controlled by other subsystems (WiFi, BT, OTA). |
| 3 | Blink | user-configurable period; see `set_blink_period_ms`. |
| 4 | Fault | fast blink indicating an error condition. |

Values greater than 4 are rejected with a write error. The LED mode is applied immediately on write; no event is emitted for LED mode changes. The compiled default mode is **Off**.

**Note:** This register controls the monochromatic status LED (typically red) on the ESP-CAM module or an externally wired indicator, *not* the camera flash LED used for illumination. The flash LED is (will be) managed separately by the camera subsystem and is not exposed via this register.

Two drivers are supported via Kconfig:

| Config | Driver |
| --- | --- |
| `STATUS_LED_MONO` | Single-color LED driven by GPIO (active-low). Color/brightness writes are no-ops. |
| `STATUS_LED_NEOPIXEL` | WS2812-style RGB LED via `esp_led_strip`. Supports `set_color(r, g, b)` and `set_brightness(value)`. Mono drivers ignore these calls. |

## Persistence

The current ESP32 core persists eligible core/network registers only. Application settings return to compiled defaults after reboot even if an app descriptor is marked non-volatile.
