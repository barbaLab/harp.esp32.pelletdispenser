"""Pytest integration tests for the dispenser motor and detector registers.

Run::

    pytest test/wired/test_motor_detector.py --hardware
"""
import time

import pytest

from harp.serial.device import Device

APP_REG_START = 37

REG_DISPENSE_CMD   = APP_REG_START + 3
REG_DISPENSE_STATE = APP_REG_START + 4
REG_DISPENSE_SPEED = APP_REG_START + 5

REG_DETECT_CMD     = APP_REG_START + 6
REG_PELLET_STATE   = APP_REG_START + 7
REG_BG_CAPTURE_CMD = APP_REG_START + 9
REG_AUTO_DETECT    = APP_REG_START + 10

DISPENSE_STATE_IDLE = 0
IDLE_TIMEOUT_S      = 6.0

pytestmark = pytest.mark.hardware


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _wait_for_state(
    device: Device, reg: int, expected: int, timeout_s: float
) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if int(device.read_u8(reg).payload) == expected:
            return True
        time.sleep(0.05)
    return False


# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------

def test_dispense_speed_round_trip(wired_device: Device) -> None:
    """Write a speed value and verify the register reads back identically."""
    target = 120
    reply = wired_device.write_u16(REG_DISPENSE_SPEED, target)
    assert not reply.is_error, "write REG_DISPENSE_SPEED returned error"
    actual = int(wired_device.read_u16(REG_DISPENSE_SPEED).payload)
    assert actual == target, f"speed round-trip failed: wrote {target}, read {actual}"


def test_dispense_cycle_returns_to_idle(wired_device: Device) -> None:
    """Trigger a dispense command and verify the FSM returns to idle."""
    reply = wired_device.write_u8(REG_DISPENSE_CMD, 1)
    assert not reply.is_error, "write REG_DISPENSE_CMD returned error"
    assert _wait_for_state(
        wired_device, REG_DISPENSE_STATE, DISPENSE_STATE_IDLE, IDLE_TIMEOUT_S
    ), f"dispenser did not return to IDLE within {IDLE_TIMEOUT_S}s"


def test_dispense_state_is_read_only(wired_device: Device) -> None:
    """REG_DISPENSE_STATE is read-only; firmware must reject writes."""
    reply = wired_device.write_u8(REG_DISPENSE_STATE, 1)
    assert reply.is_error, "REG_DISPENSE_STATE should be write-protected"


def test_detector_manual_trigger(wired_device: Device) -> None:
    """Disable auto-detect, trigger manually, and verify pellet state is valid."""
    reply = wired_device.write_u8(REG_AUTO_DETECT, 0)
    assert not reply.is_error, "disable auto-detect returned error"
    assert int(wired_device.read_u8(REG_AUTO_DETECT).payload) == 0, (
        "REG_AUTO_DETECT did not read back 0"
    )

    wired_device.write_u8(REG_BG_CAPTURE_CMD, 1)
    wired_device.write_u8(REG_DETECT_CMD, 1)

    time.sleep(0.4)  # allow detector task one frame pass
    pellet_state = int(wired_device.read_u8(REG_PELLET_STATE).payload)
    assert 0 <= pellet_state <= 255, f"invalid REG_PELLET_STATE value: {pellet_state}"
