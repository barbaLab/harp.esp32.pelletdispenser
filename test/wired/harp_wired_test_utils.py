#!/usr/bin/env python3
"""Shared helpers for host-side Harp wired (USB CDC) integration tests.

This is the wired counterpart of test/tcp/harp_tcp_test_utils.py.
It wraps the upstream harp.serial.device.Device so all test files
share a single, config-driven connection factory and common utilities.
"""

from __future__ import annotations

import time
from contextlib import contextmanager
from typing import Generator

from harp.serial.device import Device
from harp.protocol import CommonRegisters as Regs
from harp.protocol import OperationMode

from . import wired_test_config as cfg


# ---------------------------------------------------------------------------
# Register constants (mirror tcp utils for parity)
# ---------------------------------------------------------------------------

REG_WHO_AM_I          = 0
REG_TIMESTAMP_SECOND  = 8
REG_TIMESTAMP_MICRO   = 9
REG_OPERATION_CTRL    = 10
REG_HEARTBEAT         = 18
REG_VERSION           = 19

REG_NET_SSID          = 32
REG_NET_PASSWORD      = 33
REG_NET_SERVER_IP     = 34
REG_NET_SERVER_PORT   = 35
REG_NET_CONFIG        = 36

NET_SSID_LEN         = 32
NET_PASSWORD_LEN     = 64
NET_SERVER_IP_LEN    = 16

NET_CFG_ENABLE_WIFI  = 1 << 0
NET_CFG_ENABLE_TCP   = 1 << 1
NET_CFG_APPLY        = 1 << 6
NET_CFG_CLEAR        = 1 << 7

OP_MODE_STANDBY      = 0
OP_MODE_ACTIVE       = 1
HEARTBEAT_EN_BIT     = 2
ALIVE_EN_BIT         = 7


# ---------------------------------------------------------------------------
# Connection helpers
# ---------------------------------------------------------------------------

def open_device(usb_port: str | None = None) -> Device:
    """Open a USB CDC connection to the ESP32 pellet dispenser.

    Uses ``cfg.USB_PORT`` by default; pass *usb_port* to override.
    """
    port = usb_port or cfg.USB_PORT
    return Device(port, "ibl.bin")


@contextmanager
def device_session(usb_port: str | None = None) -> Generator[Device, None, None]:
    """Context manager that opens a Device and always disconnects on exit.

    Usage::

        with device_session() as dev:
            reply = dev.read_u8(Regs.OPERATION_CTRL)
    """
    device = open_device(usb_port)
    try:
        yield device
    finally:
        try:
            device.disconnect()
        except Exception:
            pass


# ---------------------------------------------------------------------------
# Device helpers (equivalents to configure_network_over_usb / reboot in tcp)
# ---------------------------------------------------------------------------

def _pack_c_string_fixed(value: str, length: int, field_name: str) -> list[int]:
    encoded = value.encode("ascii")
    if len(encoded) >= length:
        raise ValueError(
            f"{field_name} too long ({len(encoded)} bytes). "
            f"Max {length - 1} bytes for null-terminated payload."
        )
    buf = bytearray(length)
    buf[: len(encoded)] = encoded
    return list(buf)


def configure_network_over_usb(
    ssid: str,
    password: str,
    server_ip: str,
    server_port: int,
    usb_port: str | None = None,
    post_usb_wait: float = 2.0,
) -> None:
    """Write Wi-Fi / TCP network config over USB CDC and trigger APPLY.

    Equivalent to ``harp_tcp_test_utils.configure_network_over_usb`` but
    derives the USB port from ``wired_test_config`` when not supplied.
    """
    from harp.serial.device import HarpMessage, MessageType, PayloadType

    if not (0 <= server_port <= 65535):
        raise ValueError(f"server_port must be in [0, 65535], got {server_port}")

    ssid_bytes = _pack_c_string_fixed(ssid, NET_SSID_LEN, "ssid")
    pwd_bytes  = _pack_c_string_fixed(password, NET_PASSWORD_LEN, "password")
    ip_bytes   = _pack_c_string_fixed(server_ip, NET_SERVER_IP_LEN, "server_ip")

    apply_value = NET_CFG_ENABLE_WIFI | NET_CFG_ENABLE_TCP | NET_CFG_APPLY

    print("Configuring Wi-Fi/TCP over USB...")
    print(f"  port={usb_port or cfg.USB_PORT}  ssid={ssid}  server={server_ip}:{server_port}")

    with device_session(usb_port) as device:
        device.write_u8(REG_NET_SSID, ssid_bytes)
        device.write_u8(REG_NET_PASSWORD, pwd_bytes)
        device.write_u8(REG_NET_SERVER_IP, ip_bytes)
        device.write_u16(REG_NET_SERVER_PORT, server_port)
        # APPLY can disrupt CDC — send without waiting for a reply.
        apply_msg = HarpMessage(MessageType.WRITE, PayloadType.U8, REG_NET_CONFIG, apply_value)
        device.send(apply_msg, expect_reply=False)

    if post_usb_wait > 0:
        print(f"Waiting {post_usb_wait:.1f}s after apply...")
        time.sleep(post_usb_wait)


def reboot_device_over_usb(usb_port: str | None = None) -> None:
    """Reboot the ESP32 by setting the RST_DFU bit in RESET_DEV."""
    print("Rebooting device over USB (RST_DFU bit)...")
    with device_session(usb_port) as device:
        device.write_u8(Regs.RESET_DEV, 0b00100000)


def set_operation_mode(mode: OperationMode, usb_port: str | None = None) -> None:
    """Set the device operation mode (STANDBY / ACTIVE) over USB."""
    with device_session(usb_port) as device:
        device.set_mode(mode)


def enable_heartbeat(
    duration_s: float = 30.0,
    poll_interval_s: float = 0.05,
    usb_port: str | None = None,
) -> None:
    """Enable heartbeat for *duration_s* seconds, printing events, then disable."""
    with device_session(usb_port) as device:
        device.set_mode(OperationMode.ACTIVE)

        print("Enabling heartbeat.")
        ctrl = device.read_u8(Regs.OPERATION_CTRL).payload
        device.write_u8(Regs.OPERATION_CTRL, ctrl | (1 << HEARTBEAT_EN_BIT))

        end = time.monotonic() + duration_s
        while time.monotonic() < end:
            for event in device.get_events():
                print(event)
            time.sleep(poll_interval_s)

        print("Disabling heartbeat.")
        ctrl = device.read_u8(Regs.OPERATION_CTRL).payload
        device.write_u8(Regs.OPERATION_CTRL, ctrl & ~(1 << HEARTBEAT_EN_BIT))


def get_device_info(usb_port: str | None = None) -> None:
    """Print device info registers to stdout (equivalent to device.info())."""
    with device_session(usb_port) as device:
        device.info()


def get_timestamp(usb_port: str | None = None) -> float:
    """Read and return the current Harp timestamp in seconds."""
    with device_session(usb_port) as device:
        sec  = device.read_u32(Regs.TIMESTAMP_SECOND).payload
        usec = device.read_u16(Regs.TIMESTAMP_MICRO).payload
        return sec + usec * 32e-6


def update_local_time(
    set_time_seconds: int = int(3e9),
    usb_port: str | None = None,
) -> None:
    """Write *set_time_seconds* to the device Harp clock."""
    with device_session(usb_port) as device:
        old = device.read_u32(Regs.TIMESTAMP_SECOND).payload
        print(f"Current seconds: {old}")

        print(f"Setting Harp seconds to {set_time_seconds}")
        device.write_u32(Regs.TIMESTAMP_SECOND, set_time_seconds)
        time.sleep(1)

        new = device.read_u32(Regs.TIMESTAMP_SECOND).payload
        print(f"Updated seconds: {new}")
