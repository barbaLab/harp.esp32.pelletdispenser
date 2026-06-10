"""test/wired/conftest.py — session-scoped USB device fixture.

A single Device is opened once per pytest session and shared by every
wired hardware test, reducing serial-open/close overhead.
"""
from __future__ import annotations

import pytest

from . import wired_test_config as cfg
from .harp_wired_test_utils import open_device

from harp.serial.device import Device

def pytest_addoption(parser: pytest.Parser) -> None:
    """Register wired-transport CLI options."""
    parser.addoption(
        "--usb-port",
        action="store",
        default=None,
        metavar="PORT",
        help=(
            "Override the USB CDC serial port for wired hardware tests. "
            "Defaults to HARP_USB_PORT env var or wired_test_config.USB_PORT "
            f"(currently: {cfg.USB_PORT})."
        ),
    )

@pytest.fixture(scope="session")
def usb_port(request: pytest.FixtureRequest) -> str:
    """Return the USB port: --usb-port CLI flag > HARP_USB_PORT env > config default."""
    override = request.config.getoption("--usb-port", default=None)
    return override if override else cfg.USB_PORT


@pytest.fixture(scope="session")
def wired_device(usb_port: str) -> Device:  # type: ignore[misc]
    """Open the USB CDC device once for the whole test session.

    Yields the Device; disconnects after all tests complete.
    Connection errors propagate immediately and abort the session.
    """
    device = open_device(usb_port)
    yield device
    try:
        device.disconnect()
    except Exception:
        pass
