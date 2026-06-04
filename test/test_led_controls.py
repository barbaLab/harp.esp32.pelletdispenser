#!/usr/bin/env python3
"""Wired and TCP tests for status LED + flash LED controls."""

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


def _assert_u8_value(value: int, expected: int, label: str) -> None:
    if value != expected:
        raise AssertionError(f"{label}: expected {expected}, got {value}")


def run_test_wired() -> dict:
    """Validate LED state writes over USB CDC (wired Harp transport)."""
    from harp.serial.device import Device

    device = Device(cfg.USB_PORT, "ibl.bin")
    results = {}
    try:
        # Ensure known start state.
        device.write_u8(REG_LED_MODE, 0)
        device.write_u8(REG_LED_STATE, 0)
        device.write_u8(REG_FLASH_LED_STATE, 0)
        time.sleep(0.1)

        # Status LED ON/OFF via LED_STATE.
        device.write_u8(REG_LED_STATE, 1)
        led_on = int(device.read_u8(REG_LED_STATE).payload)
        _assert_u8_value(led_on, 1, "wired LED_STATE after ON")

        device.write_u8(REG_LED_STATE, 0)
        led_off = int(device.read_u8(REG_LED_STATE).payload)
        _assert_u8_value(led_off, 0, "wired LED_STATE after OFF")

        # Flash LED ON/OFF via FLASH_LED_STATE.
        device.write_u8(REG_FLASH_LED_STATE, 1)
        flash_on = int(device.read_u8(REG_FLASH_LED_STATE).payload)
        _assert_u8_value(flash_on, 1, "wired FLASH_LED_STATE after ON")

        device.write_u8(REG_FLASH_LED_STATE, 0)
        flash_off = int(device.read_u8(REG_FLASH_LED_STATE).payload)
        _assert_u8_value(flash_off, 0, "wired FLASH_LED_STATE after OFF")

        results = {
            "transport": "wired",
            "usb_port": cfg.USB_PORT,
            "status_led": {"on": led_on, "off": led_off},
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
    """Validate LED state writes over TCP Harp transport using tcp_test_config.py."""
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
        reply = client.write_u8(REG_LED_MODE, 0)
        if reply.is_error:
            raise AssertionError("TCP write failed: LED_MODE=0")

        reply = client.write_u8(REG_LED_STATE, 0)
        if reply.is_error:
            raise AssertionError("TCP write failed: LED_STATE=0")

        reply = client.write_u8(REG_FLASH_LED_STATE, 0)
        if reply.is_error:
            raise AssertionError("TCP write failed: FLASH_LED_STATE=0")

        # Status LED ON/OFF via LED_STATE.
        reply = client.write_u8(REG_LED_STATE, 1)
        if reply.is_error:
            raise AssertionError("TCP write failed: LED_STATE=1")
        led_on = client.read_reg(REG_LED_STATE).payload_u8()
        _assert_u8_value(led_on, 1, "tcp LED_STATE after ON")

        reply = client.write_u8(REG_LED_STATE, 0)
        if reply.is_error:
            raise AssertionError("TCP write failed: LED_STATE=0")
        led_off = client.read_reg(REG_LED_STATE).payload_u8()
        _assert_u8_value(led_off, 0, "tcp LED_STATE after OFF")

        # Flash LED ON/OFF via FLASH_LED_STATE.
        reply = client.write_u8(REG_FLASH_LED_STATE, 1)
        if reply.is_error:
            raise AssertionError("TCP write failed: FLASH_LED_STATE=1")
        flash_on = client.read_reg(REG_FLASH_LED_STATE).payload_u8()
        _assert_u8_value(flash_on, 1, "tcp FLASH_LED_STATE after ON")

        reply = client.write_u8(REG_FLASH_LED_STATE, 0)
        if reply.is_error:
            raise AssertionError("TCP write failed: FLASH_LED_STATE=0")
        flash_off = client.read_reg(REG_FLASH_LED_STATE).payload_u8()
        _assert_u8_value(flash_off, 0, "tcp FLASH_LED_STATE after OFF")

        results = {
            "transport": "tcp",
            "listen": f"{cfg.LISTEN_IP}:{cfg.LISTEN_PORT}",
            "server": f"{cfg.SERVER_IP}:{cfg.SERVER_PORT}",
            "status_led": {"on": led_on, "off": led_off},
            "flash_led": {"on": flash_on, "off": flash_off},
            "pass": True,
        }
        print("TCP LED control test PASS")
        print(results)
        return results


if __name__ == "__main__":
    run_test_wired()
