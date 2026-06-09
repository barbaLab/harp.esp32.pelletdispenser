"""Pytest integration tests for board LED controls over USB CDC.

Board behaviour under test
--------------------------
- REG_LED_MODE  controls StatusLed mode (Off / On / Auto / Blink / Fault).
- REG_LED_STATE is mirrored by firmware as current status LED state.
- REG_FLASH_LED_STATE directly controls the flash LED GPIO state.

Run::

    pytest test/wired/test_led_controls.py --hardware
"""
import time

import pytest

from harp.serial.device import Device

# App register base: CORE_EXTENSION_START=32, COUNT=5 → APP_REG_START=37
APP_REG_START     = 37
REG_LED_STATE     = APP_REG_START + 0
REG_LED_MODE      = APP_REG_START + 1
REG_FLASH_LED_STATE = APP_REG_START + 2

MODE_OFF   = 0
MODE_ON    = 1
MODE_AUTO  = 2
MODE_BLINK = 3
MODE_FAULT = 4

pytestmark = pytest.mark.hardware


# ---------------------------------------------------------------------------
# Fixtures
# ---------------------------------------------------------------------------

@pytest.fixture(autouse=True)
def reset_leds(wired_device: Device):
    """Ensure LEDs are off before and after each test."""
    wired_device.write_u8(REG_LED_MODE, MODE_OFF)
    wired_device.write_u8(REG_LED_STATE, 0)
    wired_device.write_u8(REG_FLASH_LED_STATE, 0)
    time.sleep(0.05)
    yield
    try:
        wired_device.write_u8(REG_LED_STATE, 0)
        wired_device.write_u8(REG_FLASH_LED_STATE, 0)
    except Exception:
        pass


# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------

def test_status_led_on_off(wired_device: Device) -> None:
    """Write 1 / 0 to REG_LED_STATE and verify the read-back value."""
    reply = wired_device.write_u8(REG_LED_STATE, 1)
    assert not reply.is_error, "write REG_LED_STATE=1 returned error"
    assert int(wired_device.read_u8(REG_LED_STATE).payload) == 1

    reply = wired_device.write_u8(REG_LED_STATE, 0)
    assert not reply.is_error, "write REG_LED_STATE=0 returned error"
    assert int(wired_device.read_u8(REG_LED_STATE).payload) == 0


@pytest.mark.parametrize("mode,expected_state", [
    (MODE_OFF,   0),
    (MODE_ON,    1),
    (MODE_AUTO,  1),
    (MODE_BLINK, 1),
    (MODE_FAULT, 1),
])
def test_led_mode_sets_state(
    wired_device: Device, mode: int, expected_state: int
) -> None:
    """Each LED mode must set REG_LED_STATE to the documented value."""
    reply = wired_device.write_u8(REG_LED_MODE, mode)
    assert not reply.is_error, f"write REG_LED_MODE={mode} returned error"
    actual = int(wired_device.read_u8(REG_LED_STATE).payload)
    assert actual == expected_state, (
        f"LED mode {mode}: expected LED_STATE={expected_state}, got {actual}"
    )


def test_led_mode_invalid_rejected(wired_device: Device) -> None:
    """Firmware must reject an out-of-range LED mode value."""
    reply = wired_device.write_u8(REG_LED_MODE, 5)
    assert reply.is_error, "expected error reply for invalid LED mode 5"


def test_flash_led_on_off(wired_device: Device) -> None:
    """Write 1 / 0 to REG_FLASH_LED_STATE and verify round-trip."""
    reply = wired_device.write_u8(REG_FLASH_LED_STATE, 1)
    assert not reply.is_error, "write FLASH_LED_STATE=1 returned error"
    assert int(wired_device.read_u8(REG_FLASH_LED_STATE).payload) == 1

    reply = wired_device.write_u8(REG_FLASH_LED_STATE, 0)
    assert not reply.is_error, "write FLASH_LED_STATE=0 returned error"
    assert int(wired_device.read_u8(REG_FLASH_LED_STATE).payload) == 0
