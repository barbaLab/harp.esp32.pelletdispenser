#!/usr/bin/env python3
"""Regression test for TIMESTAMP_MICRO read-only behavior."""

import pytest

from . import tcp_test_config as cfg
from .harp_tcp_test_utils import (
    REG_TIMESTAMP_MICRO,
    REG_TIMESTAMP_SECOND,
    accept_harp_connection,
    configure_network_over_usb,
)


@pytest.mark.hardware
def test_timestamp_micro_regression() -> None:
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

    set_seconds = 3_000_000_000
    set_micro_raw = 10_000

    with connection as client:
        assert not client.write_u32(REG_TIMESTAMP_SECOND, set_seconds).is_error, "Failed to write TIMESTAMP_SECOND"
        assert client.write_u16(REG_TIMESTAMP_MICRO, set_micro_raw).is_error, "TIMESTAMP_MICRO write should return WRITE_ERROR (read-only)"

        read_sec = client.read_reg(REG_TIMESTAMP_SECOND)
        assert not read_sec.is_error, "Failed to read TIMESTAMP_SECOND after rejected write"
        after_seconds = read_sec.payload_u32()

        read_micro = client.read_reg(REG_TIMESTAMP_MICRO)
        assert not read_micro.is_error, "Failed to read TIMESTAMP_MICRO"
        after_micro_raw = read_micro.payload_u16()

    assert after_seconds >= 1_000_000_000, f"TIMESTAMP_SECOND collapsed unexpectedly after rejected write: {after_seconds}"
    assert 0 <= after_micro_raw <= 31_249, f"TIMESTAMP_MICRO out of valid raw range: {after_micro_raw}"
    print(f"after_seconds={after_seconds}, after_micro_raw={after_micro_raw}")