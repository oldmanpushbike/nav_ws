"""Real HTTP concurrency, fake processes only. Does not connect to ROS."""
import http.client
import json
import threading
import time
import unittest
from unittest.mock import patch

from workbench.api.server import WorkbenchServer
from tests.workbench.test_api import build, FakeRos


class SessionHttpTests(unittest.TestCase):
    def test_two_clients_recover_same_session_and_observe_async_shutdown(self):
        ros = FakeRos(snapshot={'localization': {'accepted': True, 'fitness': .9},
                                'controller': {'mode': 'idle', 'vx': 0, 'wz': 0, 'fresh': True},
                                'command_bridge': {'enabled': False, 'fresh': True}})
        api, store, project, temporary = build(with_pcd=True, ros=ros)
        server = WorkbenchServer(api, host='127.0.0.1', port=0)
        entered, release = threading.Event(), threading.Event()
        original_stop = api.context.runtime.stop
        def slow_stop(*names):
            if 'nav' in names:
                entered.set()
                release.wait(3)
            return original_stop(*names)
        api.context.runtime.stop = slow_stop
        clients = []
        try:
            with patch('workbench.api.routes._port_health', return_value={}):
                server.start()
                port = server._server.server_port
                clients = [http.client.HTTPConnection('127.0.0.1', port, timeout=3) for _ in range(2)]
                def request(client, action=None):
                    if action:
                        client.request('POST', '/api/action', json.dumps(action), {'Content-Type': 'application/json'})
                    else:
                        client.request('GET', '/api/status')
                    response = client.getresponse()
                    payload = json.loads(response.read())
                    self.assertEqual(response.status, 200, payload)
                    return payload
                request(clients[0], {'action': 'localize', 'project': project.root.name,
                                     'manual_pose': {'x': 1, 'y': 2}})
                request(clients[0], {'action': 'start_nav', 'project': project.root.name})
                first, second = request(clients[0])['session'], request(clients[1])['session']
                self.assertEqual(first['server_id'], second['server_id'])
                self.assertEqual(second['project']['folder'], project.root.name)
                self.assertTrue(second['navigation']['process_running'])
                self.assertGreater(second['snapshot_sequence'], first['snapshot_sequence'])
                pending = request(clients[0], {'action': 'shutdown_navigation'})['operation']
                self.assertTrue(entered.wait(2))
                seen = request(clients[1])['session']['shutdown']
                self.assertEqual(seen['state'], 'stopping')
                self.assertEqual(seen['operation_id'], pending['operation_id'])
                release.set()
                deadline = time.monotonic() + 3
                while time.monotonic() < deadline:
                    session = request(clients[1])['session']
                    if session['shutdown']['state'] == 'completed':
                        break
                    time.sleep(.02)
                self.assertEqual(session['shutdown']['state'], 'completed')
                self.assertFalse(session['navigation']['started'])
                self.assertFalse(session['localization']['started'])
                self.assertEqual(session['resources_remaining'], [])
                self.assertTrue(server.running, '结束导航不得关闭 Web HTTP 服务')
        finally:
            release.set()
            if api.lifecycle._thread:
                api.lifecycle._thread.join(3)
            for client in clients:
                client.close()
            server.stop()
            temporary.cleanup()
