#!/usr/bin/env python3
"""Regression test: partial TCP frame must not block a full USB command."""

import time

import pytest

from . import tcp_test_config as cfg
from .harp_tcp_test_utils import (
    REG_WHO_AM_I,
    accept_harp_connection,
    build_read,
    configure_network_over_usb,
    recv_reply,
)


@pytest.mark.hardware
def test_transport_isolation() -> None:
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
        full_read = build_read(REG_WHO_AM_I)
        partial = full_read[:3]
        remainder = full_read[3:]
        client.sock.sendall(partial)

        from harp.serial.device import Device

        t0 = time.perf_counter()
        dev = Device(cfg.USB_PORT, "ibl.bin")
        try:
            usb_reply = dev.read_u16(REG_WHO_AM_I)
            usb_who = int(usb_reply.payload)
        finally:
            try:
                dev.disconnect()
            except Exception:
                pass
        usb_latency_s = time.perf_counter() - t0

        assert usb_who > 0, f"Unexpected WHO_AM_I over USB: {usb_who}"
        assert usb_latency_s <= 2.5, f"USB latency too high while TCP partial frame pending: {usb_latency_s:.3f}s"

        client.sock.sendall(remainder)
        tcp_reply = recv_reply(client.sock, timeout=2.0)
        assert not tcp_reply.is_error, "TCP WHO_AM_I reply errored after completing partial frame"
        tcp_who = tcp_reply.payload_u16()
        assert tcp_who == usb_who, f"WHO_AM_I mismatch USB vs TCP: usb={usb_who} tcp={tcp_who}"
        print(f"who_am_i={usb_who}, usb_latency_s={usb_latency_s:.4f}")