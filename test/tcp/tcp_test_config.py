#!/usr/bin/env python3
"""Host-side config for TCP integration tests loaded from a local JSON file."""

from __future__ import annotations

import json
import os
from pathlib import Path


def _default_usb_port() -> str:
    return "/dev/ttyACM0" if os.name == "posix" else "COM9"


_CONFIG_PATH = Path(__file__).with_name("tcp_test_params_secrets.json")

_DEFAULTS = {
    "usb_port": _default_usb_port(),
    "listen_ip": "0.0.0.0",
    "listen_port": 9999,
    "server_ip": "192.168.0.181",
    "server_port": 9999,
    "wifi_ssid": "CHANGE_ME",
    "wifi_password": "CHANGE_ME",
    "post_usb_wait_s": 2.0,
    "accept_timeout_s": 25.0,
    "rtt_requests": 10000,
    "heartbeat_count": 5,
    "heartbeat_timeout_s": 4.0,
    "reboot_reconnect_timeout_s": 35.0,
}


def _load_config() -> dict:
    if not _CONFIG_PATH.exists():
        return dict(_DEFAULTS)

    with _CONFIG_PATH.open("r", encoding="utf-8") as f:
        loaded = json.load(f)

    merged = dict(_DEFAULTS)
    merged.update(loaded)
    return merged


_cfg = _load_config()

USB_PORT = _cfg["usb_port"]
LISTEN_IP = _cfg["listen_ip"]
LISTEN_PORT = int(_cfg["listen_port"])

SERVER_IP = _cfg["server_ip"]
SERVER_PORT = int(_cfg["server_port"])

WIFI_SSID = _cfg["wifi_ssid"]
WIFI_PASSWORD = _cfg["wifi_password"]

POST_USB_WAIT_S = float(_cfg["post_usb_wait_s"])
ACCEPT_TIMEOUT_S = float(_cfg["accept_timeout_s"])

RTT_REQUESTS = int(_cfg["rtt_requests"])
HEARTBEAT_COUNT = int(_cfg["heartbeat_count"])
HEARTBEAT_TIMEOUT_S = float(_cfg["heartbeat_timeout_s"])

REBOOT_TO_RECONNECT_TIMEOUT_S = float(_cfg["reboot_reconnect_timeout_s"])


def assert_configured() -> None:
    missing = []

    if str(WIFI_SSID).startswith("CHANGE_ME") or not str(WIFI_SSID).strip():
        missing.append("wifi_ssid")
    if str(WIFI_PASSWORD).startswith("CHANGE_ME") or not str(WIFI_PASSWORD).strip():
        missing.append("wifi_password")

    if missing:
        raise RuntimeError(
            f"Missing required values in {_CONFIG_PATH.name}: {', '.join(missing)}"
        )