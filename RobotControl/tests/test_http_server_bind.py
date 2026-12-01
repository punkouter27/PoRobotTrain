"""The behaviour service must not share its port with a second copy (UI audit 2026-11-30: on Windows SO_REUSEADDR let a
stale service keep answering next to a fresh one, so /stream/telemetry hit the old code and returned 404)."""

import sys
from http.server import BaseHTTPRequestHandler

import pytest

from robotcontrol.behaviours.http_server import ServiceHTTPServer


def test_second_server_on_the_same_port_fails():
    first = ServiceHTTPServer(("127.0.0.1", 0), BaseHTTPRequestHandler)
    try:
        port = first.server_address[1]
        with pytest.raises(OSError):
            ServiceHTTPServer(("127.0.0.1", port), BaseHTTPRequestHandler).server_close()
    finally:
        first.server_close()


@pytest.mark.skipif(sys.platform != "win32", reason="SO_REUSEADDR only shares a listening port on Windows")
def test_windows_binds_exclusively():
    assert ServiceHTTPServer.allow_reuse_address is False
