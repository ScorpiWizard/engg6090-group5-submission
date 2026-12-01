#!/usr/bin/env python3
"""LAN allow list of the dashboard (the TA kit's panel-lan drop-in). Stdlib only.

run: cd pi/panel && python3 -m unittest test_panel_lan -v
"""
import ipaddress
import os
import sys
import unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import g5panel  # noqa: E402

LAN_ALLOW = ("127.0.0.0/8,::1/128,100.64.0.0/10,fd7a:115c:a1e0::/48,"
             "10.0.0.0/8,172.16.0.0/12,192.168.0.0/16,fe80::/10")


def client_ok(allow, addr):
    return allow is None or any(ipaddress.ip_address(addr) in n for n in allow)


class PanelLan(unittest.TestCase):
    def setUp(self):
        self.allow = g5panel.parse_allow(LAN_ALLOW)

    def test_private_clients_allowed(self):
        for a in ("10.0.0.5", "172.20.1.9", "192.168.1.20", "127.0.0.1", "100.64.0.7"):
            self.assertTrue(client_ok(self.allow, a), a)

    def test_public_client_refused(self):
        self.assertFalse(client_ok(self.allow, "203.0.113.5"))

    def test_host_private_ip_with_port(self):
        self.assertTrue(g5panel.host_allowed("192.168.1.20:8090", self.allow))
        self.assertFalse(g5panel.host_allowed("203.0.113.5:8090", self.allow))

    def test_host_mdns_name_with_env(self):
        with mock.patch.dict(os.environ, {"G5_PANEL_HOSTS": "g5-robot.local"}):
            self.assertTrue(g5panel.host_allowed("g5-robot.local", self.allow))
            self.assertTrue(g5panel.host_allowed("g5-robot.local:8090", self.allow))
        with mock.patch.dict(os.environ, {"G5_PANEL_HOSTS": ""}):
            self.assertFalse(g5panel.host_allowed("evil.example:8090", self.allow))


if __name__ == "__main__":
    unittest.main()
