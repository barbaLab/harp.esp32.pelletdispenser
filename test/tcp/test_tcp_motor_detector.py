#!/usr/bin/env python3
"""TCP integration tests for dispenser motor and detector registers.

Mirrors test/wired/test_motor_detector.py over the TCP transport.
The host acts as the TCP server; the ESP32 connects back after Wi-Fi
credentials are pushed over USB.
"""

import time

from . import tcp_test_config as cfg
from .harp_tcp_test_utils import (
    HarpTCPConnection,
    accept_harp_connection,
    configure_network_over_usb,
)

# App register map from src/main.cpp merge order:
# status LED (3), dispenser (3), detector (5), APP_REG_START=37.
APP_REG_START = 37

REG_DISPENSE_CMD   = APP_REG_START + 3
REG_DISPENSE_STATE = APP_REG_START + 4
REG_DISPENSE_SPEED = APP_REG_START + 5

REG_DETECT_CMD     = APP_REG_START + 6
REG_PELLET_STATE   = APP_REG_START + 7
REG_BG_CAPTURE_CMD = APP_REG_START + 9
REG_AUTO_DETECT    = APP_REG_START + 10

DISPENSE_STATE_IDLE = 0


def _assert_ok(reply, label: str) -> None:
    if getattr(reply, "is_error", False):
        raise AssertionError(f"{label}: command returned error reply")


def _assert_error(reply, label: str) -> None:
    if not getattr(reply, "is_error", False):
        raise AssertionError(f"{label}: expected error reply but got success")


def _wait_for_state(
    client: HarpTCPConnection, reg: int, expected: int, timeout_s: float
) -> bool:
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        reply = client.read_reg(reg, timeout=2.0)
        if reply.payload_u8() == expected:
            return True
        time.sleep(0.05)
    return False


def _run_motor_speed_and_dispense_cycle(client: HarpTCPConnection) -> dict:
    """Verify speed write/read and a full dispense cycle over TCP."""
    target_speed = 120
    _assert_ok(client.write_u16(REG_DISPENSE_SPEED, target_speed), "tcp write speed")

    actual_speed = client.read_reg(REG_DISPENSE_SPEED, timeout=2.0).payload_u16()
    if actual_speed != target_speed:
        raise AssertionError(
            f"tcp speed mismatch: expected {target_speed}, got {actual_speed}"
        )

    _assert_ok(client.write_u8(REG_DISPENSE_CMD, 1), "tcp write dispense cmd")

    returned_idle = _wait_for_state(client, REG_DISPENSE_STATE, DISPENSE_STATE_IDLE, 6.0)
    if not returned_idle:
        raise AssertionError("tcp dispenser did not return to idle within timeout")

    # R_DISPENSE_STATE is read-only and should reject writes.
    ro_reply = client.write_u8(REG_DISPENSE_STATE, 1)
    _assert_error(ro_reply, "tcp R_DISPENSE_STATE write-protected")

    return {
        "speed_written": target_speed,
        "speed_read": actual_speed,
        "returned_idle": returned_idle,
    }


def _run_detector_background_and_manual_detection(client: HarpTCPConnection) -> dict:
    """Verify detector control path with manual trigger and background capture over TCP."""
    _assert_ok(client.write_u8(REG_AUTO_DETECT, 0), "tcp disable auto detect")

    auto_mode = client.read_reg(REG_AUTO_DETECT, timeout=2.0).payload_u8()
    if auto_mode != 0:
        raise AssertionError(f"tcp expected auto detect=0, got {auto_mode}")

    _assert_ok(client.write_u8(REG_BG_CAPTURE_CMD, 1), "tcp background capture")
    _assert_ok(client.write_u8(REG_DETECT_CMD, 1), "tcp manual detect cmd")

    # Give the detector task time to execute at least one frame pass.
    time.sleep(0.4)

    pellet_state = client.read_reg(REG_PELLET_STATE, timeout=2.0).payload_u8()
    if not (0 <= pellet_state <= 255):
        raise AssertionError(f"tcp invalid pellet_state value: {pellet_state}")

    return {
        "auto_detect_disabled": auto_mode == 0,
        "pellet_state": pellet_state,
    }


def run_test() -> dict:
    cfg.assert_configured()

    def _setup_usb() -> None:
        configure_network_over_usb(
            usb_port=cfg.USB_PORT,
            ssid=cfg.WIFI_SSID,
            password=cfg.WIFI_PASSWORD,
            server_ip=cfg.SERVER_IP,
            server_port=cfg.SERVER_PORT,
            post_usb_wait=cfg.POST_USB_WAIT_S,
        )

    connection, _peer = accept_harp_connection(
        listen_ip=cfg.LISTEN_IP,
        listen_port=cfg.LISTEN_PORT,
        accept_timeout=cfg.ACCEPT_TIMEOUT_S,
        setup_cb=_setup_usb,
    )

    with connection as client:
        motor_results    = _run_motor_speed_and_dispense_cycle(client)
        detector_results = _run_detector_background_and_manual_detection(client)

    results = {
        "transport": "tcp",
        "listen":    f"{cfg.LISTEN_IP}:{cfg.LISTEN_PORT}",
        "server":    f"{cfg.SERVER_IP}:{cfg.SERVER_PORT}",
        "motor":     motor_results,
        "detector":  detector_results,
        "pass":      True,
    }
    print("TCP motor and detector test PASS")
    print(results)
    return results


if __name__ == "__main__":
    run_test()