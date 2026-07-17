"""Shared fixtures for wired hardware tests."""

import pytest


@pytest.fixture(scope="session")
def esp_target():
    """Return the ESP target board (e.g. 'esp32' or 'esp32s3')."""
    return "esp32"


@pytest.fixture(scope="session")
def serial_port():
    """Return the serial port path for UART communication."""
    return "/dev/ttyUSB0"
