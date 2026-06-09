#!/usr/bin/env python3
"""TCP tests for board LED controls."""

import pytest

from . import tcp_test_config as cfg
from .harp_tcp_test_utils import accept_harp_connection, configure_network_over_usb

APP_REG_START = 37
REG_LED_STATE = APP_REG_START + 0
REG_LED_MODE = APP_REG_START + 1
REG_FLASH_LED_STATE = APP_REG_START + 2

MODE_OFF = 0
MODE_ON = 1
MODE_AUTO = 2
MODE_BLINK = 3
MODE_FAULT = 4


@pytest.mark.hardware
def test_tcp_led_controls() -> None:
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
        assert not client.write_u8(REG_LED_MODE, MODE_OFF).is_error, "tcp LED_MODE=OFF"
        assert not client.write_u8(REG_LED_STATE, 0).is_error, "tcp LED_STATE=0"
        assert not client.write_u8(REG_FLASH_LED_STATE, 0).is_error, "tcp FLASH_LED_STATE=0"

        assert not client.write_u8(REG_LED_STATE, 1).is_error, "tcp LED_STATE=1"
        assert client.read_reg(REG_LED_STATE).payload_u8() == 1, "tcp LED_STATE after ON"

        assert not client.write_u8(REG_LED_STATE, 0).is_error, "tcp LED_STATE=0"
        assert client.read_reg(REG_LED_STATE).payload_u8() == 0, "tcp LED_STATE after OFF"

        for mode, expected_state, label in [
            (MODE_OFF, 0, "MODE_OFF"),
            (MODE_ON, 1, "MODE_ON"),
            (MODE_AUTO, 1, "MODE_AUTO"),
            (MODE_BLINK, 1, "MODE_BLINK"),
            (MODE_FAULT, 1, "MODE_FAULT"),
        ]:
            assert not client.write_u8(REG_LED_MODE, mode).is_error, f"tcp LED_MODE={label}"
            actual = client.read_reg(REG_LED_STATE).payload_u8()
            assert actual == expected_state, f"tcp LED_STATE after {label}: expected {expected_state}, got {actual}"

        assert client.write_u8(REG_LED_MODE, 5).is_error, "tcp LED_MODE invalid should error"

        assert not client.write_u8(REG_FLASH_LED_STATE, 1).is_error, "tcp FLASH_LED_STATE=1"
        assert client.read_reg(REG_FLASH_LED_STATE).payload_u8() == 1, "tcp FLASH_LED after ON"

        assert not client.write_u8(REG_FLASH_LED_STATE, 0).is_error, "tcp FLASH_LED_STATE=0"
        assert client.read_reg(REG_FLASH_LED_STATE).payload_u8() == 0, "tcp FLASH_LED after OFF"