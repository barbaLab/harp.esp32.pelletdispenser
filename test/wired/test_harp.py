#!/usr/bin/env python3
"""Runs all scripted TCP tests (split modules)."""

import pytest

from .test_heartbeat import test_heartbeat_events_and_interval
from .test_rtt import test_reply_speed_wired
from .test_led_controls import test_flash_led_on_off, test_led_mode_sets_state, test_status_led_on_off
from .test_motor_detector import test_dispense_state_is_read_only, test_dispense_speed_round_trip, test_dispense_cycle_returns_to_idle


@pytest.mark.hardware
def test_all() -> None:
    test_heartbeat_events_and_interval()
    test_reply_speed_wired()
    test_flash_led_on_off()
    test_led_mode_sets_state()
    test_status_led_on_off()
    test_dispense_state_is_read_only()
    test_dispense_speed_round_trip()
    test_dispense_cycle_returns_to_idle()