#!/usr/bin/env python3
"""
pellet_detector_soak.py — Interactive ground-truth soaking script for the
BehavBox pellet dispenser + detector.

Each cycle:
  1. Triggers a dispense (R_MOVE_TO = 1) and waits for the FSM to return READY.
  2. Triggers the detector (R_DETECT_CMD = 1) and waits for the result.
  3. Prompts the operator for the ground-truth pellet count while (or after)
     the detector result arrives.
  4. Logs both the detector result and the ground-truth label to a CSV file.
  5. Triggers a reset (R_MOVE_TO = 0) and starts the next cycle.

Usage
-----
    python pellet_detector_soak.py [--port /dev/ttyACM0] [--cycles 50]
                                   [--log results.csv] [--settle 0.4]

Press Ctrl+C at any time to stop the soak and save partial results.
"""

from __future__ import annotations

import argparse
import csv
import os
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Optional

# ---------------------------------------------------------------------------
# Harp imports
# ---------------------------------------------------------------------------
try:
    from harp.serial.device import Device
    from harp.protocol import CommonRegisters as Regs, OperationMode
except ImportError as exc:
    sys.exit(
        f"[ERROR] Could not import harp library: {exc}\n"
        "Install with: pip install harp-python   (or the correct package name)"
    )

# ---------------------------------------------------------------------------
# Register map  (APP_REG_START_ADDRESS = 37)
# ---------------------------------------------------------------------------
APP_REG_START = 37

# DispenserAppRegs
REG_CURRENT_STATE = APP_REG_START + 0   # U8  RO  0=error 1=ready 2=busy
REG_MOVE_TO       = APP_REG_START + 1   # U8  RW  0=reset 1=dispense
REG_SPEED         = APP_REG_START + 2   # U16 RW  deg/s
REG_DISPENSE_DEG  = APP_REG_START + 3   # U8  RW  0-180
REG_RESET_DEG     = APP_REG_START + 4   # U8  RW  0-180

# DetectorAppRegs
REG_DETECT_CMD    = APP_REG_START + 5   # U8  WO  write 1 to trigger
REG_PELLET_STATE  = APP_REG_START + 6   # U8  RO  last PelletState
REG_CONFIDENCE    = APP_REG_START + 7   # F32 RO  confidence [0, 1]
REG_BG_CAPTURE    = APP_REG_START + 8   # U8  WO  write 1 to capture background
REG_AUTO_DETECT   = APP_REG_START + 9   # U8  RW  0=manual 1=auto

# Dispenser FSM states
DISPENSER_ERROR  = 0
DISPENSER_READY  = 1
DISPENSER_BUSY   = 2

# ---------------------------------------------------------------------------
# PelletState enum  (mirrors firmware enum class PelletState : uint8_t)
# ---------------------------------------------------------------------------
class PelletState:
    Invalid         = 0
    MultiplePellets = 1
    NoPellet        = 2
    SinglePellet    = 3
    Unknown         = 0xFF

    _LABELS = {
        0:    "Invalid",
        1:    "MultiplePellets",
        2:    "NoPellet",
        3:    "SinglePellet",
        0xFF: "Unknown",
    }

    @classmethod
    def label(cls, value: int) -> str:
        return cls._LABELS.get(value, f"<{value}>")

    @classmethod
    def from_ground_truth_count(cls, count: int) -> int:
        """Map an operator-supplied pellet count to the PelletState enum value."""
        if count == 0:
            return cls.NoPellet
        if count == 1:
            return cls.SinglePellet
        if count >= 2:
            return cls.MultiplePellets
        return cls.Unknown   # negative / invalid input guard


# ---------------------------------------------------------------------------
# Low-level helpers
# ---------------------------------------------------------------------------

def _wait_for_state(
    device: Device,
    reg: int,
    expected: int,
    timeout_s: float,
    poll_s: float = 0.05,
) -> bool:
    """Poll *reg* until it equals *expected* or *timeout_s* elapses."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            if int(device.read_u8(reg).payload) == expected:
                return True
        except Exception:
            pass
        time.sleep(poll_s)
    return False


def _trigger_detection(device: Device, settle_s: float) -> tuple[int, float]:
    """Fire REG_DETECT_CMD, wait *settle_s*, return (pellet_state, confidence)."""
    device.write_u8(REG_DETECT_CMD, 1)
    time.sleep(settle_s)
    pellet_state = int(device.read_u8(REG_PELLET_STATE).payload)
    confidence   = float(device.read_float(REG_CONFIDENCE).payload)
    return pellet_state, confidence


def _ask_ground_truth() -> int:
    """
    Prompt the operator for a pellet count.  Blocks until a valid non-negative
    integer is entered.  Returns -1 if the user signals EOF (Ctrl-D).
    """
    while True:
        try:
            raw = input("  >> How many pellets do you see? (integer): ").strip()
        except EOFError:
            return -1
        try:
            count = int(raw)
            if count >= 0:
                return count
            print("  [!] Please enter a non-negative integer.")
        except ValueError:
            print("  [!] Not a valid integer — try again.")


# ---------------------------------------------------------------------------
# Device setup helpers
# ---------------------------------------------------------------------------

def open_device(port: str) -> Device:
    print(f"[+] Opening device on {port} ...")
    dev = Device(port, "ibl.bin")
    print("[+] Device opened.")
    return dev


def setup_device(
    device: Device,
    timeout_s: float = 6.0,
    speed: int | None = None,
) -> None:
    """Set manual-detect mode, optionally set servo speed, confirm dispenser READY."""
    print("[+] Setting manual detection mode (R_AUTO_DETECT = 0) ...")
    device.write_u8(REG_AUTO_DETECT, 0)

    if speed is not None:
        reply = device.write_u16(REG_SPEED, speed)
        if reply.is_error:
            raise RuntimeError(f"Failed to write R_SPEED = {speed}")
        actual = int(device.read_u16(REG_SPEED).payload)
        if actual != speed:
            raise RuntimeError(f"R_SPEED readback mismatch: wrote {speed}, got {actual}")
        print(f"[+] R_SPEED set to {actual} deg/s.")
    else:
        current = int(device.read_u16(REG_SPEED).payload)
        print(f"[+] R_SPEED unchanged (firmware value: {current} deg/s).")

    print("[+] Waiting for dispenser READY ...")
    if not _wait_for_state(device, REG_CURRENT_STATE, DISPENSER_READY, timeout_s):
        raise RuntimeError(
            f"Dispenser did not reach READY within {timeout_s}s. "
            "Check power and firmware."
        )
    print("[+] Dispenser is READY.")


# ---------------------------------------------------------------------------
# CSV logger
# ---------------------------------------------------------------------------

FIELDNAMES = [
    "cycle",
    "timestamp_utc",
    "detected_state_value",
    "detected_state_label",
    "confidence",
    "gt_count",
    "gt_state_value",
    "gt_state_label",
    "match",
]


class SoakLogger:
    def __init__(self, path: Path) -> None:
        self.path = path
        self._file = path.open("w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._file, fieldnames=FIELDNAMES)
        self._writer.writeheader()
        self._file.flush()
        print(f"[+] Logging results to: {path.resolve()}")

    def write(self, row: dict) -> None:
        self._writer.writerow(row)
        self._file.flush()

    def close(self) -> None:
        self._file.close()


# ---------------------------------------------------------------------------
# Main soak loop
# ---------------------------------------------------------------------------

def run_soak(
    device: Device,
    logger: SoakLogger,
    cycles: int,
    dispense_timeout_s: float,
    detector_settle_s: float,
    reset_timeout_s: float,
) -> None:
    """
    Core soak loop.

    For each cycle:
      - Dispense -> wait READY
      - Trigger detector -> collect result
      - Prompt operator for ground-truth (immediately after result is shown)
      - Log everything
      - Reset -> wait READY -> next cycle
    """
    completed = 0
    correct   = 0

    # Initial reset to guarantee a known start position
    print("\n[+] Initial reset to known position ...")
    device.write_u8(REG_MOVE_TO, 0)
    _wait_for_state(device, REG_CURRENT_STATE, DISPENSER_READY, reset_timeout_s)
    time.sleep(0.5)

    target = cycles if cycles > 0 else float("inf")
    cycle_idx = 0

    while cycle_idx < target:
        cycle_idx += 1
        cycle_label = str(cycles) if cycles > 0 else "inf"
        print(f"\n{'='*60}")
        print(f"  CYCLE {cycle_idx}/{cycle_label}")
        print(f"{'='*60}")

        # 1. Dispense
        print("[1] Triggering dispense (R_MOVE_TO = 1) ...")
        reply = device.write_u8(REG_MOVE_TO, 1)
        if reply.is_error:
            print("[!] WARNING: write R_MOVE_TO=1 returned an error reply.")

        print(f"    Waiting for dispenser READY (timeout {dispense_timeout_s}s) ...")
        if not _wait_for_state(
            device, REG_CURRENT_STATE, DISPENSER_READY, dispense_timeout_s
        ):
            print("[!] TIMEOUT: Dispenser did not reach READY. Skipping cycle.")
            continue

        # 2. Trigger detector and wait for result
        print(f"[2] Triggering detector (settle {detector_settle_s}s) ...")
        det_state, confidence = _trigger_detection(device, detector_settle_s)
        det_label = PelletState.label(det_state)
        ts = datetime.now(timezone.utc).isoformat()

        print(f"    Detector result : {det_label} ({det_state})  "
              f"confidence={confidence:.3f}")

        # 3. Ground-truth prompt (shown immediately after detector result)
        print("[3] Please count the pellets in the tray.")
        gt_count = _ask_ground_truth()

        if gt_count < 0:
            print("\n[!] EOF detected — stopping soak.")
            break

        gt_state = PelletState.from_ground_truth_count(gt_count)
        gt_label = PelletState.label(gt_state)
        match = (det_state == gt_state)

        status_icon = "MATCH" if match else "MISMATCH"
        print(f"    Ground truth    : {gt_label} ({gt_state})  "
              f"[count={gt_count}]  [{status_icon}]")

        # 4. Log
        logger.write({
            "cycle":                cycle_idx,
            "timestamp_utc":        ts,
            "detected_state_value": det_state,
            "detected_state_label": det_label,
            "confidence":           f"{confidence:.6f}",
            "gt_count":             gt_count,
            "gt_state_value":       gt_state,
            "gt_state_label":       gt_label,
            "match":                match,
        })

        completed += 1
        if match:
            correct += 1

        acc = correct / completed * 100
        print(f"    Running accuracy: {correct}/{completed} = {acc:.1f}%")

        # 5. Reset
        print("[5] Resetting dispenser (R_MOVE_TO = 0) ...")
        reply = device.write_u8(REG_MOVE_TO, 0)
        if reply.is_error:
            print("[!] WARNING: write R_MOVE_TO=0 returned an error reply.")
        if not _wait_for_state(
            device, REG_CURRENT_STATE, DISPENSER_READY, reset_timeout_s
        ):
            print("[!] WARNING: Dispenser did not reach READY after reset.")

    # Summary
    print(f"\n{'='*60}")
    print(f"  SOAK COMPLETE")
    print(f"  Completed cycles : {completed}")
    if completed:
        acc = correct / completed * 100
        print(f"  Correct matches  : {correct}/{completed} = {acc:.1f}%")
    print(f"{'='*60}\n")


# ---------------------------------------------------------------------------
# CLI entry point
# ---------------------------------------------------------------------------

def _default_port() -> str:
    return "/dev/ttyACM0" if os.name == "posix" else "COM10"


def _parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Interactive pellet dispenser + detector soaking script.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument(
        "--port", "-p",
        default=os.environ.get("HARP_USB_PORT", _default_port()),
        help="USB CDC serial port of the BehavBox device.",
    )
    p.add_argument(
        "--cycles", "-n",
        type=int,
        default=0,
        metavar="N",
        help="Number of dispense cycles to run. 0 = run indefinitely (Ctrl+C to stop).",
    )
    p.add_argument(
        "--log", "-l",
        default="pellet_soak_results.csv",
        metavar="FILE",
        help="Output CSV file path.",
    )
    p.add_argument(
        "--settle",
        type=float,
        default=0.4,
        metavar="SECONDS",
        help="Seconds to wait after triggering detection before reading results.",
    )
    p.add_argument(
        "--dispense-timeout",
        type=float,
        default=6.0,
        metavar="SECONDS",
        help="Timeout waiting for dispenser FSM to return READY after dispense.",
    )
    p.add_argument(
        "--reset-timeout",
        type=float,
        default=6.0,
        metavar="SECONDS",
        help="Timeout waiting for dispenser FSM to return READY after reset.",
    )
    p.add_argument(
        "--speed",
        type=int,
        default=None,
        metavar="DEG_PER_S",
        help="Servo speed in deg/s written to R_SPEED (reg 39) at startup. "
             "If omitted the firmware default is kept.",
    )
    p.add_argument(
        "--capture-background",
        action="store_true",
        help="Capture a fresh background frame before starting the soak.",
    )
    return p.parse_args()


def main() -> None:
    args = _parse_args()
    log_path = Path(args.log)

    device: Optional[Device] = None
    logger: Optional[SoakLogger] = None

    try:
        device = open_device(args.port)
        setup_device(device, speed=args.speed)

        if args.capture_background:
            print("[+] Capturing background frame (R_BG_CAPTURE_CMD = 1) ...")
            device.write_u8(REG_BG_CAPTURE, 1)
            time.sleep(0.5)
            print("[+] Background captured.")

        logger = SoakLogger(log_path)

        run_soak(
            device=device,
            logger=logger,
            cycles=args.cycles,
            dispense_timeout_s=args.dispense_timeout,
            detector_settle_s=args.settle,
            reset_timeout_s=args.reset_timeout,
        )

    except KeyboardInterrupt:
        print("\n[!] Interrupted by user.")
    except Exception as exc:
        print(f"\n[ERROR] {exc}", file=sys.stderr)
        sys.exit(1)
    finally:
        if logger:
            logger.close()
        if device:
            try:
                print("[+] Disconnecting device ...")
                device.disconnect()
                print("[+] Done.")
            except Exception:
                pass


if __name__ == "__main__":
    main()
