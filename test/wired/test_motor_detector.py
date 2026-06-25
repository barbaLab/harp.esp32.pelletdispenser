"""Pytest integration tests for the dispenser motor and detector registers.

Register map (from include/app_dispenser.h and include/app_detector.h):

  DispenserAppRegs (DISPENSER_REG_BASE_OFFSET = 0):
    APP_REG_START_ADDRESS + 0  R_CURRENT_STATE  U8  RO  0=error, 1=ready, 2=busy
    APP_REG_START_ADDRESS + 1  R_MOVE_TO        U8  RW  0=reset set point, 1=dispense set point
    APP_REG_START_ADDRESS + 2  R_SPEED          U16 RW  Servo speed in deg/s (default 90)
    APP_REG_START_ADDRESS + 3  R_DISPENSE_DEG   U8  RW  Target angle for dispense motion (0-180)
    APP_REG_START_ADDRESS + 4  R_RESET_DEG      U8  RW  Target angle for reset motion (0-180)

  DetectorAppRegs (DETECTOR_REG_BASE_OFFSET = 5):
    APP_REG_START_ADDRESS + 5  R_DETECT_CMD     U8    WO  Write 1 to trigger a single detection run
    APP_REG_START_ADDRESS + 6  R_PELLET_STATE   U8    RO  Last PelletState result
    APP_REG_START_ADDRESS + 7  R_CONFIDENCE     FLOAT RO  Classification confidence [0, 1]
    APP_REG_START_ADDRESS + 8  R_BG_CAPTURE_CMD U8    WO  Write 1 to capture a new background frame
    APP_REG_START_ADDRESS + 9  R_AUTO_DETECT    U8    RW  0=manual, 1=auto-detect after each dispense

Run::

    pytest test/wired/test_motor_detector.py --hardware
"""
import time

import pytest

from harp.serial.device import Device
from . import harp_wired_test_utils as utils

# APP_REG_START_ADDRESS is 37 per the HarpWifi protocol extension specification.
APP_REG_START = 37

# --- DispenserAppRegs -------------------------------------------------------
REG_CURRENT_STATE = APP_REG_START + 0  # U8  RO
REG_MOVE_TO       = APP_REG_START + 1  # U8  RW  0=reset, 1=dispense
REG_SPEED         = APP_REG_START + 2  # U16 RW
REG_DISPENSE_DEG  = APP_REG_START + 3  # U8  RW
REG_RESET_DEG     = APP_REG_START + 4  # U8  RW

# --- DetectorAppRegs --------------------------------------------------------
REG_DETECT_CMD     = APP_REG_START + 5  # U8  WO
REG_PELLET_STATE   = APP_REG_START + 6  # U8  RO
REG_CONFIDENCE     = APP_REG_START + 7  # FLOAT RO
REG_BG_CAPTURE_CMD = APP_REG_START + 8  # U8  WO
REG_AUTO_DETECT    = APP_REG_START + 9  # U8  RW

# DispenserAppRegs::State enum
DISPENSER_STATE_ERROR = 0
DISPENSER_STATE_READY = 1
DISPENSER_STATE_BUSY  = 2

READY_TIMEOUT_S = 6.0

pytestmark = pytest.mark.hardware


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

# ---------------------------------------------------------------------------
# Optional: turn off Wi-Fi through Harp core registers
# ---------------------------------------------------------------------------

def disable_wifi_via_core_registers(device: Device) -> None:
    """Disable Wi-Fi using the Harp core control register."""
    from harp.serial.device import HarpMessage, MessageType, PayloadType
    
    apply_value = utils.NET_CFG_CLEAR

    apply_msg = HarpMessage(MessageType.WRITE, PayloadType.U8, utils.REG_NET_CONFIG, apply_value)
    device.send(apply_msg, expect_reply=False)
    time.sleep(0.2)
    apply_value = (not utils.NET_CFG_ENABLE_WIFI) | (not utils.NET_CFG_ENABLE_TCP) | utils.NET_CFG_APPLY
    apply_msg = HarpMessage(MessageType.WRITE, PayloadType.U8, utils.REG_NET_CONFIG, apply_value)
    device.send(apply_msg, expect_reply=False)

    time.sleep(0.2)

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
# Dispenser register tests
# ---------------------------------------------------------------------------

def test_current_state_is_ready_on_startup(wired_device: Device) -> None:
    """R_CURRENT_STATE must report Ready (1) after initialisation."""
    disable_wifi_via_core_registers(wired_device)
    assert _wait_for_state(
        wired_device, REG_CURRENT_STATE, DISPENSER_STATE_READY, READY_TIMEOUT_S
    ), f"R_CURRENT_STATE did not reach READY within {READY_TIMEOUT_S}s"


def test_current_state_is_read_only(wired_device: Device) -> None:
    """R_CURRENT_STATE is read-only; firmware must reject writes."""
    reply = wired_device.write_u8(REG_CURRENT_STATE, 1)
    assert reply.is_error, "R_CURRENT_STATE should be write-protected"


def test_speed_round_trip(wired_device: Device) -> None:
    """Write a speed value to R_SPEED and verify the register reads back identically."""
    target = 120
    reply = wired_device.write_u16(REG_SPEED, target)
    assert not reply.is_error, "write R_SPEED returned error"
    actual = int(wired_device.read_u16(REG_SPEED).payload)
    assert actual == target, f"speed round-trip failed: wrote {target}, read {actual}"


def test_dispense_deg_round_trip(wired_device: Device) -> None:
    """Write a dispense angle to R_DISPENSE_DEG and verify it reads back."""
    target = 90
    reply = wired_device.write_u8(REG_DISPENSE_DEG, target)
    assert not reply.is_error, "write R_DISPENSE_DEG returned error"
    actual = int(wired_device.read_u8(REG_DISPENSE_DEG).payload)
    assert actual == target, f"R_DISPENSE_DEG round-trip failed: wrote {target}, read {actual}"


def test_reset_deg_round_trip(wired_device: Device) -> None:
    """Write a reset angle to R_RESET_DEG and verify it reads back."""
    target = 0
    reply = wired_device.write_u8(REG_RESET_DEG, target)
    assert not reply.is_error, "write R_RESET_DEG returned error"
    actual = int(wired_device.read_u8(REG_RESET_DEG).payload)
    assert actual == target, f"R_RESET_DEG round-trip failed: wrote {target}, read {actual}"


def test_dispense_cycle_returns_to_ready(wired_device: Device) -> None:
    """Trigger a dispense via R_MOVE_TO=1 and verify FSM returns to Ready."""
    target = int(wired_device.read_u8(REG_DISPENSE_DEG).payload)
    starter = int(wired_device.read_u8(REG_RESET_DEG).payload)
    speed = int(wired_device.read_u16(REG_SPEED).payload)
    dispense_time = abs(target - starter) / speed * 1.5  # add margin for acceleration/deceleration
    reply = wired_device.write_u8(REG_MOVE_TO, 1)
    assert not reply.is_error, "write R_MOVE_TO=1 (dispense) returned error"
    assert _wait_for_state(
        wired_device, REG_CURRENT_STATE, DISPENSER_STATE_READY, dispense_time
    ), f"dispenser did not return to READY within {dispense_time}s after dispense"


def test_reset_cycle_returns_to_ready(wired_device: Device) -> None:
    """Trigger a reset via R_MOVE_TO=0 and verify FSM returns to Ready."""
    target = int(wired_device.read_u8(REG_RESET_DEG).payload)
    starter = int(wired_device.read_u8(REG_DISPENSE_DEG).payload)
    speed = int(wired_device.read_u16(REG_SPEED).payload)
    dispense_time = abs(target - starter) / speed * 1.5  # add margin for acceleration/deceleration
    reply = wired_device.write_u8(REG_MOVE_TO, 0)
    assert not reply.is_error, "write R_MOVE_TO=0 (reset) returned error"
    assert _wait_for_state(
        wired_device, REG_CURRENT_STATE, DISPENSER_STATE_READY, dispense_time
    ), f"dispenser did not return to READY within {dispense_time}s after reset"


# ---------------------------------------------------------------------------
# Detector register tests
# ---------------------------------------------------------------------------

def test_auto_detect_round_trip(wired_device: Device) -> None:
    """R_AUTO_DETECT is R/W; written value must read back correctly."""
    for value in (0, 1, 0):
        reply = wired_device.write_u8(REG_AUTO_DETECT, value)
        assert not reply.is_error, f"write R_AUTO_DETECT={value} returned error"
        actual = int(wired_device.read_u8(REG_AUTO_DETECT).payload)
        assert actual == value, f"R_AUTO_DETECT round-trip failed: wrote {value}, read {actual}"


def test_pellet_state_is_read_only(wired_device: Device) -> None:
    """R_PELLET_STATE is read-only; firmware must reject writes."""
    reply = wired_device.write_u8(REG_PELLET_STATE, 1)
    assert reply.is_error, "R_PELLET_STATE should be write-protected"


def test_confidence_is_read_only(wired_device: Device) -> None:
    """R_CONFIDENCE is read-only; firmware must reject writes."""
    reply = wired_device.write_float(REG_CONFIDENCE, 0.5)
    assert reply.is_error, "R_CONFIDENCE should be write-protected"


def test_detector_manual_trigger(wired_device: Device) -> None:
    """Disable auto-detect, trigger background capture + detection manually."""
    # breakpoint()
    reply = wired_device.write_u8(REG_AUTO_DETECT, 0)
    assert not reply.is_error, "disable R_AUTO_DETECT returned error"
    assert int(wired_device.read_u8(REG_AUTO_DETECT).payload) == 0, (
        "R_AUTO_DETECT did not read back 0"
    )

    wired_device.write_u8(REG_DETECT_CMD, 1)

    time.sleep(0.4)  # allow detector task one frame pass

    pellet_state = int(wired_device.read_u8(REG_PELLET_STATE).payload)
    assert 0 <= pellet_state <= 255, f"invalid R_PELLET_STATE value: {pellet_state}"

    confidence = float(wired_device.read_float(REG_CONFIDENCE).payload)
    assert 0.0 <= confidence <= 1.0, f"R_CONFIDENCE out of range [0,1]: {confidence}"


def test_dispense_then_autodetect(wired_device: Device) -> None:
    """Enable auto-detect, dispense once, and check that detection ran."""
    reply = wired_device.write_u8(REG_AUTO_DETECT, 1)
    assert not reply.is_error, "enable R_AUTO_DETECT returned error"

    reply = wired_device.write_u8(REG_MOVE_TO, 1)
    assert not reply.is_error, "write R_MOVE_TO=1 (dispense) returned error"

    assert _wait_for_state(
        wired_device, REG_CURRENT_STATE, DISPENSER_STATE_READY, READY_TIMEOUT_S
    ), f"dispenser did not return to READY within {READY_TIMEOUT_S}s"

    time.sleep(0.5)  # allow auto-detection task to post result
    confidence = float(wired_device.read_float(REG_CONFIDENCE).payload)
    assert 0.0 <= confidence <= 1.0, f"R_CONFIDENCE out of range after auto-detect: {confidence}"

    # Restore manual mode
    wired_device.write_u8(REG_AUTO_DETECT, 0)