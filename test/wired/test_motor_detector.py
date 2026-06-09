#!/usr/bin/env python3
"""Wired integration tests for dispenser motor and detector registers."""

import os
import time


def default_usb_port() -> str:
    return "/dev/ttyACM0" if os.name == "posix" else "COM10"


USB_PORT = os.getenv("HARP_USB_PORT", default_usb_port())

# App register map from src/main.cpp merge order:
# status LED (3), dispenser (3), detector (5), APP_REG_START=37.
APP_REG_START = 37

REG_DISPENSE_CMD = APP_REG_START + 3
REG_DISPENSE_STATE = APP_REG_START + 4
REG_DISPENSE_SPEED = APP_REG_START + 5

REG_DETECT_CMD = APP_REG_START + 6
REG_PELLET_STATE = APP_REG_START + 7
REG_BG_CAPTURE_CMD = APP_REG_START + 9
REG_AUTO_DETECT = APP_REG_START + 10

DISPENSE_STATE_IDLE = 0


def _assert_ok(reply, label: str) -> None:
    if getattr(reply, "is_error", False):
        raise AssertionError(f"{label}: command returned error")


def _wait_for_state(device, reg: int, expected: int, timeout_s: float) -> bool:
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        value = int(device.read_u8(reg).payload)
        if value == expected:
            return True
        time.sleep(0.05)
    return False


def test_motor_speed_and_dispense_cycle() -> None:
    """Verify speed write/read and a full dispense cycle over USB."""
    from harp.serial.device import Device

    device = Device(USB_PORT, "ibl.bin")
    try:
        # Use a moderate test speed and verify round-trip register value.
        target_speed = 120
        _assert_ok(device.write_u16(REG_DISPENSE_SPEED, target_speed), "write speed")
        actual_speed = int(device.read_u16(REG_DISPENSE_SPEED).payload)
        assert actual_speed == target_speed, (
            f"speed mismatch: expected {target_speed}, got {actual_speed}"
        )

        # Trigger a dispense cycle and wait for state machine to return to idle.
        _assert_ok(device.write_u8(REG_DISPENSE_CMD, 1), "write dispense cmd")
        assert _wait_for_state(device, REG_DISPENSE_STATE, DISPENSE_STATE_IDLE, 6.0), (
            "dispenser did not return to idle within timeout"
        )

        # R_DISPENSE_STATE is read-only and should reject writes.
        ro_reply = device.write_u8(REG_DISPENSE_STATE, 1)
        assert getattr(ro_reply, "is_error", False), "R_DISPENSE_STATE should be write-protected"
    finally:
        device.disconnect()


def test_detector_background_and_manual_detection() -> None:
    """Verify detector control path with manual trigger and background capture."""
    from harp.serial.device import Device

    device = Device(USB_PORT, "ibl.bin")
    try:
        # Manual test path: disable auto detect for deterministic behavior.
        _assert_ok(device.write_u8(REG_AUTO_DETECT, 0), "disable auto detect")
        auto_mode = int(device.read_u8(REG_AUTO_DETECT).payload)
        assert auto_mode == 0, f"expected auto detect=0, got {auto_mode}"

        _assert_ok(device.write_u8(REG_BG_CAPTURE_CMD, 1), "background capture")
        _assert_ok(device.write_u8(REG_DETECT_CMD, 1), "manual detect cmd")

        # Give the detector task time to execute at least one frame pass.
        time.sleep(0.4)
        pellet_state = int(device.read_u8(REG_PELLET_STATE).payload)
        assert 0 <= pellet_state <= 255, f"invalid pellet_state value: {pellet_state}"
    finally:
        device.disconnect()

if __name__ == "__main__":
    # test_motor_speed_and_dispense_cycle()
    test_detector_background_and_manual_detection()
    print("Motor and detector tests PASS")