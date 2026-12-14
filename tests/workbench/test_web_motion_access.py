import http.client
import ipaddress
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from workbench.api.routes import Response
from workbench.api.server import WorkbenchServer
from workbench.main import _motion_web_binding


class WebMotionAccessTests(unittest.TestCase):
    def test_auto_binds_hotspot_not_every_interface(self):
        addresses = '[{"addr_info":[{"local":"10.1.2.3","prefixlen":24}]}]'
        with patch('workbench.main.subprocess.run', return_value=SimpleNamespace(stdout=addresses)) as command:
            self.assertEqual(_motion_web_binding('0.0.0.0', 'wifi0'),
                             ('10.1.2.3', ipaddress.IPv4Network('10.1.2.0/24')))
            self.assertIn('wifi0', command.call_args.args[0])
            with self.assertRaises(ValueError):
                _motion_web_binding('192.168.123.99', 'wifi0')

    def test_no_hotspot_defaults_to_local_access(self):
        with patch('workbench.main.subprocess.run', side_effect=OSError):
            self.assertEqual(_motion_web_binding('0.0.0.0', 'wifi0'),
                             ('127.0.0.1', ipaddress.IPv4Network('127.0.0.1/32')))

    def test_same_subnet_needs_no_login_other_network_is_blocked(self):
        api = Mock()
        api.status.return_value = Response.ok()
        api.dispatch.return_value = Response.ok()
        server = WorkbenchServer(api, host='127.0.0.1', port=0,
                                 trusted_network=ipaddress.IPv4Network('192.0.2.0/24'))
        server.start()
        client = http.client.HTTPConnection('127.0.0.1', server._server.server_port, timeout=2)
        try:
            client.request('POST', '/api/action', '{"action":"nav_execute"}')
            response = client.getresponse()
            self.assertEqual(response.status, 403)
            response.read()
            api.dispatch.assert_not_called()
            server.trusted_network = ipaddress.IPv4Network('127.0.0.1/32')
            client.request('GET', '/api/status')
            response = client.getresponse()
            self.assertEqual(response.status, 200)
            response.read()
            client.request('POST', '/api/action', '{"action":"nav_execute"}',
                           {'Origin': 'http://other-site.invalid'})
            response = client.getresponse()
            self.assertEqual(response.status, 403)
            response.read()
            api.dispatch.assert_not_called()
            client.request('POST', '/api/action', '{"action":"nav_execute"}')
            response = client.getresponse()
            self.assertEqual(response.status, 200)
            response.read()
            api.dispatch.assert_called_once()
        finally:
            client.close()
            server.stop()
