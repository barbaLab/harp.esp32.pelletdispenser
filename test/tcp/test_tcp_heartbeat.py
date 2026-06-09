#!/usr/bin/env python3
"""TCP heartbeat test."""

import pytest

from . import tcp_test_config as cfg
from .harp_tcp_test_utils import (
    HEARTBEAT_EN_BIT,
    MSG_EVENT,
    OP_MODE_ACTIVE,
    OP_MODE_STANDBY,
    REG_HEARTBEAT,
    REG_OPERATION_CTRL,
    accept_harp_connection,
    configure_network_over_usb,
    recv_reply,
)


@pytest.mark.hardware
def test_heartbeat() -> None:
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
        ctrl = OP_MODE_ACTIVE | (1 << HEARTBEAT_EN_BIT)
        reply = client.write_u8(REG_OPERATION_CTRL, ctrl)
        assert not reply.is_error, "Failed to set OPERATION_CTRL for heartbeat"

        client.drain(0.1)

        timestamps_us: list[float] = []
        for _ in range(cfg.HEARTBEAT_COUNT):
            msg = recv_reply(client.sock, timeout=cfg.HEARTBEAT_TIMEOUT_S)
            assert msg.msg_type == MSG_EVENT, f"Expected EVENT, got 0x{msg.msg_type:02X}"
            assert msg.address == REG_HEARTBEAT, f"Expected heartbeat at reg {REG_HEARTBEAT}, got {msg.address}"
            assert msg.ts_us is not None, "Expected timestamp in heartbeat"
            heartbeat = msg.payload_u16()
            assert heartbeat & 0x01, f"Expected IS_ACTIVE bit in heartbeat payload, got 0x{heartbeat:04X}"
            timestamps_us.append(msg.ts_us)

        intervals = [
            (timestamps_us[i + 1] - timestamps_us[i]) / 1e6
            for i in range(len(timestamps_us) - 1)
        ]
        for iv in intervals:
            assert 0.8 <= iv <= 1.5, f"Heartbeat interval out of range: {iv:.3f}s"

        client.write_u8(REG_OPERATION_CTRL, OP_MODE_STANDBY)
        client.drain(0.1)