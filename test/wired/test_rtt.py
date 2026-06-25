"""Pytest latency / reply-speed test for the wired (USB CDC) transport.

Measures round-trip times for N write commands and asserts that p99
latency stays below an acceptable threshold.  Also saves a histogram PNG
as a pytest artifact next to the test output directory.

Run::

    pytest test/wired/test_reply_speed.py --hardware
    pytest test/wired/test_reply_speed.py --hardware -s   # shows progress
"""
from __future__ import annotations

import os
import sys
import time
from time import perf_counter

import numpy as np
import pytest

from harp.protocol import CommonRegisters as Regs
from harp.serial.device import Device

from . import wired_test_config as cfg

pytestmark = pytest.mark.hardware

# Thresholds
P99_LATENCY_LIMIT_S: float = 0.020   # 20 ms — adjust to your hardware baseline
MAX_LATENCY_LIMIT_S: float = 0.200   # 200 ms hard ceiling


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _collect_rtts(device: Device, n: int) -> tuple[np.ndarray, np.ndarray]:
    """Return (rtt_s, device_ts_s) arrays of length *n*."""
    recv_t = np.zeros(n, dtype=float)
    rtt_t  = np.zeros(n, dtype=float)
    device_ts = np.full(n, np.nan, dtype=float)

    op_ctrl = device.read_u8(Regs.OPERATION_CTRL).payload
    progress_step = max(1, n // 20)

    for i in range(n):
        t0 = perf_counter()
        reply = device.write_u8(Regs.OPERATION_CTRL, op_ctrl)
        recv_t[i] = perf_counter()
        rtt_t[i]  = recv_t[i] - t0
        if reply is not None and reply.timestamp is not None:
            device_ts[i] = reply.timestamp
        if (i + 1) % progress_step == 0 or i + 1 == n:
            sys.stdout.write(f"\r  {i+1}/{n} ({100*(i+1)//n}%)")
            sys.stdout.flush()
    print()
    return rtt_t, device_ts


def _print_percentiles(name: str, values: np.ndarray) -> None:
    for label, pct in [("median", 50), ("p90", 90), ("p95", 95),
                        ("p99", 99), ("p99.9", 99.9), ("max", 100)]:
        print(f"  {label:8s}: {np.percentile(values, pct)*1000:.3f} ms")


def _save_histogram(rtt_t: np.ndarray, out_dir: str) -> str:
    from matplotlib import pyplot as plt
    fig, ax = plt.subplots(figsize=(8, 4))
    ax.hist(rtt_t * 1000, bins="auto", edgecolor="black", alpha=0.85)
    ax.set_title(f"Reply latency — wired USB CDC (N={len(rtt_t)})")
    ax.set_xlabel("Round-trip latency (ms)")
    ax.set_ylabel("Count")
    ax.grid(axis="y", linestyle="--", alpha=0.4)
    fig.tight_layout()
    path = os.path.join(out_dir, "reply_speed_hist_wired.png")
    fig.savefig(path, dpi=140)
    plt.close(fig)
    return path


# ---------------------------------------------------------------------------
# Test
# ---------------------------------------------------------------------------

def test_reply_speed_wired(wired_device: Device, tmp_path) -> None:
    """p99 RTT must stay below P99_LATENCY_LIMIT_S over N round-trips."""
    n = cfg.REPLY_SPEED_REQUESTS
    print(f"\n  Collecting {n} round-trips over USB CDC…")
    rtt_t, device_ts = _collect_rtts(wired_device, n)

    p99 = float(np.percentile(rtt_t, 99))
    p_max = float(np.max(rtt_t))

    print(f"\n  RTT statistics (wired):")
    _print_percentiles("RTT [ms]", rtt_t)

    # Save histogram as test artifact
    hist_path = _save_histogram(rtt_t, str(tmp_path))
    print(f"  histogram saved → {hist_path}")

    assert p99 <= P99_LATENCY_LIMIT_S, (
        f"p99 latency {p99*1000:.2f} ms exceeds limit {P99_LATENCY_LIMIT_S*1000:.0f} ms"
    )
    assert p_max <= MAX_LATENCY_LIMIT_S, (
        f"max latency {p_max*1000:.2f} ms exceeds hard ceiling "
        f"{MAX_LATENCY_LIMIT_S*1000:.0f} ms"
    )
