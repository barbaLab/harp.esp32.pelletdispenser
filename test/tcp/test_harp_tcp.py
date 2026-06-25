#!/usr/bin/env python3
"""Runs all scripted TCP tests (split modules)."""

import pytest

from .test_tcp_wifi_config_reconnect_persistence import test_wifi_config_reconnect_persistence
from .test_tcp_heartbeat import test_heartbeat
from .test_tcp_rtt import test_rtt
from .test_tcp_led_controls import test_tcp_led_controls
from .test_tcp_timestamp_micro_regression import test_timestamp_micro_regression
from .test_transport_partial_tcp_does_not_block_usb import test_transport_isolation


@pytest.mark.hardware
def test_all_tcp() -> None:
    test_wifi_config_reconnect_persistence()
    test_heartbeat()
    test_rtt()
    test_tcp_led_controls()
    test_timestamp_micro_regression()
    test_transport_isolation()