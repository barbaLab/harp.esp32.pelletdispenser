"""
Root pytest configuration.

Hardware tests require a physically connected ESP32 device (USB + network).
They are skipped by default; pass --hardware to enable them.

  pytest test/tcp/ --hardware
  pytest test/wired/ --hardware
  pytest test/           # skips all hardware tests
"""
import pytest


def pytest_addoption(parser: pytest.Parser) -> None:
    parser.addoption(
        "--hardware",
        action="store_true",
        default=False,
        help="Run tests that require real hardware (ESP32 connected over USB/TCP).",
    )


def pytest_configure(config: pytest.Config) -> None:
    config.addinivalue_line(
        "markers",
        "hardware: marks tests that require a physically connected ESP32 device.",
    )


def pytest_collection_modifyitems(
    config: pytest.Config, items: list[pytest.Item]
) -> None:
    if config.getoption("--hardware"):
        return
    skip_hw = pytest.mark.skip(reason="requires --hardware flag (real ESP32 device)")
    for item in items:
        if item.get_closest_marker("hardware"):
            item.add_marker(skip_hw)