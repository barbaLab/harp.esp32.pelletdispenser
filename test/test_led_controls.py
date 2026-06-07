#!/usr/bin/env python3
"""Wired and TCP tests for board LED controls.

Board behavior under test:
- REG_LED_MODE controls StatusLed mode (Off/On/Auto/Blink/Fault).
- REG_LED_STATE is mirrored by firmware as current status LED state.
- REG_FLASH_LED_STATE directly controls the flash LED GPIO state.
"""

import time

import tcp_test_config as cfg
from harp_tcp_test_utils import (
    accept_harp_connection,
    configure_network_over_usb,
)


# App register base from core_registers.h:
# CORE_EXTENSION_START_ADDRESS=32, CORE_EXTENSION_REG_COUNT=5 -> APP_REG_START=37.
APP_REG_START = 37
REG_LED_STATE = APP_REG_START + 0
REG_LED_MODE = APP_REG_START + 1
REG_FLASH_LED_STATE = APP_REG_START + 2

MODE_OFF = 0
MODE_ON = 1
MODE_AUTO = 2
MODE_BLINK = 3
MODE_FAULT = 4


def _assert_u8_value(value: int, expected: int, label: str) -> None:
    if value != expected:
        raise AssertionError(f"{label}: expected {expected}, got {value}")


def _assert_reply_ok(reply, label: str) -> None:
    if getattr(reply, "is_error", False):
        raise AssertionError(f"{label}: write returned error reply")


def _assert_reply_error(reply, label: str) -> None:
    if not getattr(reply, "is_error", False):
        raise AssertionError(f"{label}: expected error reply")


def run_test_wired() -> dict:
    """Validate board LED controls over USB CDC (wired Harp transport)."""
    from harp.serial.device import Device

    device = Device(cfg.USB_PORT, "ibl.bin")
    results = {}
    try:
        # Ensure known start state.
        _assert_reply_ok(device.write_u8(REG_LED_MODE, MODE_OFF), "wired LED_MODE=OFF")
        _assert_reply_ok(device.write_u8(REG_LED_STATE, 0), "wired LED_STATE=0")
        _assert_reply_ok(device.write_u8(REG_FLASH_LED_STATE, 0), "wired FLASH_LED_STATE=0")
        time.sleep(0.1)

        # Status LED direct ON/OFF write (also updates mode internally).
        _assert_reply_ok(device.write_u8(REG_LED_STATE, 1), "wired LED_STATE=1")
        led_on = int(device.read_u8(REG_LED_STATE).payload)
        _assert_u8_value(led_on, 1, "wired LED_STATE after ON")

        _assert_reply_ok(device.write_u8(REG_LED_STATE, 0), "wired LED_STATE=0")
        led_off = int(device.read_u8(REG_LED_STATE).payload)
        _assert_u8_value(led_off, 0, "wired LED_STATE after OFF")

        # Board-specific mode behavior: OFF->0 and ON/AUTO/BLINK/FAULT -> 1.
        _assert_reply_ok(device.write_u8(REG_LED_MODE, MODE_OFF), "wired LED_MODE=OFF")
        mode_off_state = int(device.read_u8(REG_LED_STATE).payload)
        _assert_u8_value(mode_off_state, 0, "wired LED_STATE after MODE_OFF")

        _assert_reply_ok(device.write_u8(REG_LED_MODE, MODE_ON), "wired LED_MODE=ON")
        mode_on_state = int(device.read_u8(REG_LED_STATE).payload)
        _assert_u8_value(mode_on_state, 1, "wired LED_STATE after MODE_ON")

        _assert_reply_ok(device.write_u8(REG_LED_MODE, MODE_AUTO), "wired LED_MODE=AUTO")
        mode_auto_state = int(device.read_u8(REG_LED_STATE).payload)
        _assert_u8_value(mode_auto_state, 1, "wired LED_STATE after MODE_AUTO")

        _assert_reply_ok(device.write_u8(REG_LED_MODE, MODE_BLINK), "wired LED_MODE=BLINK")
        mode_blink_state = int(device.read_u8(REG_LED_STATE).payload)
        _assert_u8_value(mode_blink_state, 1, "wired LED_STATE after MODE_BLINK")

        _assert_reply_ok(device.write_u8(REG_LED_MODE, MODE_FAULT), "wired LED_MODE=FAULT")
        mode_fault_state = int(device.read_u8(REG_LED_STATE).payload)
        _assert_u8_value(mode_fault_state, 1, "wired LED_STATE after MODE_FAULT")

        # Invalid mode must be rejected by firmware write handler.
        invalid_mode_reply = device.write_u8(REG_LED_MODE, 5)
        _assert_reply_error(invalid_mode_reply, "wired LED_MODE invalid")

        # Flash LED direct ON/OFF control.
        _assert_reply_ok(device.write_u8(REG_FLASH_LED_STATE, 1), "wired FLASH_LED_STATE=1")
        flash_on = int(device.read_u8(REG_FLASH_LED_STATE).payload)
        _assert_u8_value(flash_on, 1, "wired FLASH_LED_STATE after ON")

        _assert_reply_ok(device.write_u8(REG_FLASH_LED_STATE, 0), "wired FLASH_LED_STATE=0")
        flash_off = int(device.read_u8(REG_FLASH_LED_STATE).payload)
        _assert_u8_value(flash_off, 0, "wired FLASH_LED_STATE after OFF")

        results = {
            "transport": "wired",
            "usb_port": cfg.USB_PORT,
            "status_led": {"on": led_on, "off": led_off},
            "status_led_by_mode": {
                "off": mode_off_state,
                "on": mode_on_state,
                "auto": mode_auto_state,
                "blink": mode_blink_state,
                "fault": mode_fault_state,
            },
            "flash_led": {"on": flash_on, "off": flash_off},
            "pass": True,
        }
        print("Wired LED control test PASS")
        print(results)
        return results
    finally:
        try:
            device.write_u8(REG_LED_STATE, 0)
            device.write_u8(REG_FLASH_LED_STATE, 0)
        except Exception:
            pass
        device.disconnect()


def run_test_tcp() -> dict:
    """Validate board LED controls over TCP Harp transport."""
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
        # Ensure known start state.
        _assert_reply_ok(client.write_u8(REG_LED_MODE, MODE_OFF), "tcp LED_MODE=OFF")
        _assert_reply_ok(client.write_u8(REG_LED_STATE, 0), "tcp LED_STATE=0")
        _assert_reply_ok(client.write_u8(REG_FLASH_LED_STATE, 0), "tcp FLASH_LED_STATE=0")

        # Status LED direct ON/OFF write (also updates mode internally).
        _assert_reply_ok(client.write_u8(REG_LED_STATE, 1), "tcp LED_STATE=1")
        led_on = client.read_reg(REG_LED_STATE).payload_u8()
        _assert_u8_value(led_on, 1, "tcp LED_STATE after ON")

        _assert_reply_ok(client.write_u8(REG_LED_STATE, 0), "tcp LED_STATE=0")
        led_off = client.read_reg(REG_LED_STATE).payload_u8()
        _assert_u8_value(led_off, 0, "tcp LED_STATE after OFF")

        # Board-specific mode behavior: OFF->0 and ON/AUTO/BLINK/FAULT -> 1.
        _assert_reply_ok(client.write_u8(REG_LED_MODE, MODE_OFF), "tcp LED_MODE=OFF")
        mode_off_state = client.read_reg(REG_LED_STATE).payload_u8()
        _assert_u8_value(mode_off_state, 0, "tcp LED_STATE after MODE_OFF")

        _assert_reply_ok(client.write_u8(REG_LED_MODE, MODE_ON), "tcp LED_MODE=ON")
        mode_on_state = client.read_reg(REG_LED_STATE).payload_u8()
        _assert_u8_value(mode_on_state, 1, "tcp LED_STATE after MODE_ON")

        _assert_reply_ok(client.write_u8(REG_LED_MODE, MODE_AUTO), "tcp LED_MODE=AUTO")
        mode_auto_state = client.read_reg(REG_LED_STATE).payload_u8()
        _assert_u8_value(mode_auto_state, 1, "tcp LED_STATE after MODE_AUTO")

        _assert_reply_ok(client.write_u8(REG_LED_MODE, MODE_BLINK), "tcp LED_MODE=BLINK")
        mode_blink_state = client.read_reg(REG_LED_STATE).payload_u8()
        _assert_u8_value(mode_blink_state, 1, "tcp LED_STATE after MODE_BLINK")

        _assert_reply_ok(client.write_u8(REG_LED_MODE, MODE_FAULT), "tcp LED_MODE=FAULT")
        mode_fault_state = client.read_reg(REG_LED_STATE).payload_u8()
        _assert_u8_value(mode_fault_state, 1, "tcp LED_STATE after MODE_FAULT")

        # Invalid mode must be rejected by firmware write handler.
        invalid_mode_reply = client.write_u8(REG_LED_MODE, 5)
        _assert_reply_error(invalid_mode_reply, "tcp LED_MODE invalid")

        # Flash LED direct ON/OFF control.
        _assert_reply_ok(client.write_u8(REG_FLASH_LED_STATE, 1), "tcp FLASH_LED_STATE=1")
        flash_on = client.read_reg(REG_FLASH_LED_STATE).payload_u8()
        _assert_u8_value(flash_on, 1, "tcp FLASH_LED_STATE after ON")

        _assert_reply_ok(client.write_u8(REG_FLASH_LED_STATE, 0), "tcp FLASH_LED_STATE=0")
        flash_off = client.read_reg(REG_FLASH_LED_STATE).payload_u8()
        _assert_u8_value(flash_off, 0, "tcp FLASH_LED_STATE after OFF")

        results = {
            "transport": "tcp",
            "listen": f"{cfg.LISTEN_IP}:{cfg.LISTEN_PORT}",
            "server": f"{cfg.SERVER_IP}:{cfg.SERVER_PORT}",
            "status_led": {"on": led_on, "off": led_off},
            "status_led_by_mode": {
                "off": mode_off_state,
                "on": mode_on_state,
                "auto": mode_auto_state,
                "blink": mode_blink_state,
                "fault": mode_fault_state,
            },
            "flash_led": {"on": flash_on, "off": flash_off},
            "pass": True,
        }
        print("TCP LED control test PASS")
        print(results)
        return results


if __name__ == "__main__":
    # run_test_wired()
    run_test_tcp()
