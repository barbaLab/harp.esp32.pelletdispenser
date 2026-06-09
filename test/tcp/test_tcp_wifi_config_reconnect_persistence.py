#!/usr/bin/env python3
"""Test Wi-Fi/TCP config, reconnect on server close, and NVS persistence after reboot."""

import time

import pytest

from . import tcp_test_config as cfg
from .harp_tcp_test_utils import (
    REG_WHO_AM_I,
    accept_harp_connection,
    configure_network_over_usb,
    reboot_device_over_usb,
)


@pytest.mark.hardware
def test_wifi_config_reconnect_persistence() -> None:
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

    conn1, peer1 = accept_harp_connection(
        listen_ip=cfg.LISTEN_IP,
        listen_port=cfg.LISTEN_PORT,
        accept_timeout=cfg.ACCEPT_TIMEOUT_S,
        setup_cb=_setup_usb,
    )
    with conn1 as client:
        who = client.read_reg(REG_WHO_AM_I)
        assert not who.is_error, "WHO_AM_I read failed on first session"
        first_who = who.payload_u16()
        print(f"Phase 1 OK: peer={peer1}, WHO_AM_I=0x{first_who:04X}")

    conn2, peer2 = accept_harp_connection(
        listen_ip=cfg.LISTEN_IP,
        listen_port=cfg.LISTEN_PORT,
        accept_timeout=cfg.ACCEPT_TIMEOUT_S,
        setup_cb=None,
    )
    with conn2 as client:
        who2 = client.read_reg(REG_WHO_AM_I)
        assert not who2.is_error, "WHO_AM_I read failed after reconnect"
        second_who = who2.payload_u16()
        assert second_who == first_who, f"WHO_AM_I mismatch after reconnect: {first_who:#x} vs {second_who:#x}"
        print(f"Phase 2 OK: peer={peer2}, WHO_AM_I=0x{second_who:04X}")

    reboot_device_over_usb(cfg.USB_PORT)
    time.sleep(2.0)
    conn3, peer3 = accept_harp_connection(
        listen_ip=cfg.LISTEN_IP,
        listen_port=cfg.LISTEN_PORT,
        accept_timeout=cfg.REBOOT_TO_RECONNECT_TIMEOUT_S,
        setup_cb=None,
    )
    with conn3 as client:
        who3 = client.read_reg(REG_WHO_AM_I)
        assert not who3.is_error, "WHO_AM_I read failed after reboot reconnect"
        third_who = who3.payload_u16()
        assert third_who == first_who, f"WHO_AM_I mismatch after reboot: {first_who:#x} vs {third_who:#x}"
        print(f"Phase 3 OK: peer={peer3}, WHO_AM_I=0x{third_who:04X}")