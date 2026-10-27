#!/usr/bin/env python3
"""Hardware-free workbench regression tests."""
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import workbench_server as wb


class WorkbenchTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.maps = Path(self.tmp.name)
        self.patch = patch.object(wb, 'MAPS', self.maps)
        self.patch.start()
        self.state = wb.Workbench()

    def tearDown(self):
        self.patch.stop()
        self.tmp.cleanup()

    def test_paths(self):
        (self.maps / 'sample.pcd').write_text('sample')
        self.assertEqual(self.state.relative_pcd('sample.pcd'), self.maps / 'sample.pcd')
        for path in ('../outside.pcd', 'missing.pcd', '.workbench'):
            with self.assertRaises(ValueError):
                self.state.relative_pcd(path)

    def test_pending_keep_and_discard(self):
        for action in ('keep', 'discard'):
            pending = self.maps / '.workbench/pending' / action / 'scans.pcd'
            pending.parent.mkdir(parents=True)
            pending.write_text('cloud')
            self.state.mode = 'pending'
            self.state.pending = str(pending.relative_to(self.maps))
            self.state.action(action, {})
            self.assertEqual(self.state.mode, 'idle')
            self.assertIsNone(self.state.pending)
            self.assertFalse(pending.exists())
        self.assertTrue((self.maps / 'fastlio_keep/scans.pcd').is_file())

    def test_demo_cannot_start(self):
        self.state.demo = True
        with self.assertRaises(ValueError):
            self.state.action('start', {})
        self.assertFalse(self.state.processes)

    def test_http(self):
        server = wb.ThreadingHTTPServer(('127.0.0.1', 0), wb.Handler)
        server.state = self.state
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        base = f'http://127.0.0.1:{server.server_port}'
        try:
            with urlopen(base + '/api/status') as response:
                self.assertEqual(json.load(response)['mode'], 'idle')
            with urlopen(base + '/') as response:
                self.assertIn('Go2-W'.encode(), response.read())
            with self.assertRaises(HTTPError) as error:
                urlopen(Request(base + '/api/status', headers={'Host': 'attacker.example'}))
            self.assertEqual(error.exception.code, 403)
            with self.assertRaises(HTTPError) as error:
                urlopen(Request(base + '/api/action', data=b'{}', headers={
                    'Content-Type': 'application/json', 'Origin': 'https://attacker.example'}))
            self.assertEqual(error.exception.code, 403)
            with self.assertRaises(HTTPError) as error:
                urlopen(base + '/../../../README.md')
            self.assertEqual(error.exception.code, 404)
        finally:
            server.shutdown()
            server.server_close()
            thread.join()


if __name__ == '__main__':
    unittest.main()
