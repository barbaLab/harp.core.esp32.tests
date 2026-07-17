"""Shared fixtures for TCP network hardware tests."""

import pytest


@pytest.fixture(scope="session")
def esp_target():
    """Return the ESP target board (e.g. 'esp32' or 'esp32s3')."""
    return "esp32"


@pytest.fixture(scope="session")
def tcp_host():
    """Return the IP address of the test host."""
    return "192.168.4.1"


@pytest.fixture(scope="session")
def tcp_port():
    """Return the default TCP port for tests."""
    return 3333
