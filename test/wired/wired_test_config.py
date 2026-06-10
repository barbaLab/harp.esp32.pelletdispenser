#!/usr/bin/env python3
"""Host-side config for wired integration tests loaded from a local JSON file."""

from __future__ import annotations

import json
import os
from pathlib import Path


def _default_usb_port() -> str:
    return "/dev/ttyACM0" if os.name == "posix" else "COM10"


_CONFIG_PATH = Path(__file__).with_name("wired_test_secrets.json")

_DEFAULTS = {
    "usb_port": _default_usb_port(),
    "reply_speed_round_trips": 10000,
    "dispense_idle_timeout_s": 6.0,
    "detector_settle_time_s": 0.4,
    "led_settle_time_s": 0.1,
    "reply_speed_median_limit_ms": 50.0,
    "rtt_requests": 10000,
    "heartbeat_count": 5,
    "heartbeat_timeout_s": 4.0,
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
REPLY_SPEED_ROUND_TRIPS = int(_cfg["reply_speed_round_trips"])
DISPENSE_IDLE_TIMEOUT_S = float(_cfg["dispense_idle_timeout_s"])
DETECTOR_SETTLE_TIME_S = float(_cfg["detector_settle_time_s"])
LED_SETTLE_TIME_S = float(_cfg["led_settle_time_s"])
REPLY_SPEED_MEDIAN_LIMIT_MS = float(_cfg["reply_speed_median_limit_ms"])
HEARTBEAT_COUNT = int(_cfg["heartbeat_count"])
REPLY_SPEED_REQUESTS = int(_cfg["rtt_requests"])
HEARTBEAT_TIMEOUT_S = float(_cfg["heartbeat_timeout_s"])