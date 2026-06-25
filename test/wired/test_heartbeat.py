"""Pytest integration test for device heartbeat over USB CDC.

Wired counterpart of test/tcp/test_tcp_heartbeat.py.

The test:
1. Sets OPERATION_CTRL to ACTIVE + HEARTBEAT_EN_BIT.
2. Polls device.get_events() until *HEARTBEAT_COUNT* heartbeat events arrive.
3. Asserts each event is on REG_HEARTBEAT, carries a timestamp, has the
   IS_ACTIVE bit set, and that consecutive intervals are ~1 s (0.8 – 1.5 s).
4. Restores OPERATION_CTRL to STANDBY before exiting.

Run::

    pytest test/wired/test_heartbeat.py --hardware
    pytest test/wired/test_heartbeat.py --hardware -s   # shows live events
"""
from __future__ import annotations

import time

import pytest

from harp.serial.device import Device
from harp.protocol import CommonRegisters as Regs

from . import wired_test_config as cfg
from .harp_wired_test_utils import (
    HEARTBEAT_EN_BIT,
    OP_MODE_ACTIVE,
    OP_MODE_STANDBY,
    REG_HEARTBEAT,
    REG_OPERATION_CTRL,
)

pytestmark = pytest.mark.hardware

# Acceptable heartbeat period window (firmware target is 1 s)
HEARTBEAT_INTERVAL_MIN_S: float = 0.8
HEARTBEAT_INTERVAL_MAX_S: float = 1.5


# ---------------------------------------------------------------------------
# Fixture — restore mode after test regardless of outcome
# ---------------------------------------------------------------------------

@pytest.fixture(autouse=True)
def restore_standby(wired_device: Device):
    yield
    try:
        wired_device.write_u8(REG_OPERATION_CTRL, OP_MODE_STANDBY)
    except Exception:
        pass


# ---------------------------------------------------------------------------
# Test
# ---------------------------------------------------------------------------

def test_heartbeat_events_and_interval(wired_device: Device) -> None:
    """Heartbeat events must arrive ~1 s apart with correct fields."""
    # Enable ACTIVE mode + heartbeat bit
    ctrl = OP_MODE_ACTIVE | (1 << HEARTBEAT_EN_BIT)
    reply = wired_device.write_u8(REG_OPERATION_CTRL, ctrl)
    assert not reply.is_error, "failed to set OPERATION_CTRL for heartbeat"

    # Drain any stale events before we start collecting
    _ = wired_device.get_events()
    time.sleep(0.05)

    timestamps: list[float] = []
    deadline = time.monotonic() + cfg.HEARTBEAT_COUNT * cfg.HEARTBEAT_TIMEOUT_S

    while len(timestamps) < cfg.HEARTBEAT_COUNT:
        assert time.monotonic() < deadline, (
            f"timed out waiting for heartbeat events "
            f"(got {len(timestamps)}/{cfg.HEARTBEAT_COUNT})"
        )

        for event in wired_device.get_events():
            # address check
            assert event.address == REG_HEARTBEAT, (
                f"unexpected event on register {event.address}, "
                f"expected REG_HEARTBEAT ({REG_HEARTBEAT})"
            )

            # timestamp check
            assert event.timestamp is not None, (
                "heartbeat event carries no timestamp"
            )

            # IS_ACTIVE bit in heartbeat payload (bit 0)
            heartbeat_val = int(event.payload)
            assert heartbeat_val & 0x01, (
                f"IS_ACTIVE bit not set in heartbeat payload: 0x{heartbeat_val:04X}"
            )

            timestamps.append(float(event.timestamp))
            print(f"  heartbeat #{len(timestamps)}: ts={event.timestamp:.6f}s  "
                  f"payload=0x{heartbeat_val:04X}")

            if len(timestamps) >= cfg.HEARTBEAT_COUNT:
                break

        time.sleep(0.05)

    # Check inter-event intervals
    intervals = [
        timestamps[i + 1] - timestamps[i]
        for i in range(len(timestamps) - 1)
    ]
    print(f"  intervals (s): {[f'{iv:.3f}' for iv in intervals]}")

    for iv in intervals:
        assert HEARTBEAT_INTERVAL_MIN_S <= iv <= HEARTBEAT_INTERVAL_MAX_S, (
            f"heartbeat interval {iv:.3f}s outside expected window "
            f"[{HEARTBEAT_INTERVAL_MIN_S}, {HEARTBEAT_INTERVAL_MAX_S}]"
        )