"""ZH: 用真实本地 HTTP 检查只读路由和地图版本一致性。
EN: Exercise read-only routes and map revision consistency over actual local HTTP.
"""
import json
from pathlib import Path
import sys
import threading
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from http.server import ThreadingHTTPServer

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from core import MonitorState, png_grid
from server import handler_for


class HttpTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.state = MonitorState(mode='demo')
        cls.server = ThreadingHTTPServer(('127.0.0.1', 0), handler_for(cls.state))
        cls.url = f'http://127.0.0.1:{cls.server.server_port}'
        cls.thread = threading.Thread(target=cls.server.serve_forever, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()
        cls.thread.join()

    def test_static_and_json_routes(self):
        for path, kind in [('/', 'text/html'), ('/styles.css', 'text/css'), ('/app.mjs', 'text/javascript'), ('/geometry.mjs', 'text/javascript'), ('/api/state', 'application/json')]:
            with urlopen(self.url+path, timeout=3) as response:
                self.assertEqual(response.status, 200)
                self.assertIn(kind, response.headers['Content-Type'])
                self.assertTrue(response.read())
        with urlopen(self.url+'/api/state', timeout=3) as response:
            self.assertEqual(json.load(response)['mode'], 'demo')

    def test_no_mutations_or_arbitrary_files(self):
        for request, expected in [(Request(self.url+'/api/state', data=b'{}'), 405),
                                  (Request(self.url+'/../server.py'), 404),
                                  (Request(self.url+'/%2e%2e/server.py'), 404)]:
            with self.assertRaises(HTTPError) as result:
                urlopen(request, timeout=3)
            self.assertEqual(result.exception.code, expected)

    def test_map_revision_mismatch_does_not_return_wrong_geometry(self):
        self.state.update_map({'frame_id': 'map', 'width': 1, 'height': 1, 'resolution': 1,
                               'origin': {'x': 0, 'y': 0, 'yaw': 0}}, png_grid(1, 1, [100]))
        with self.assertRaises(HTTPError) as result:
            urlopen(self.url+'/api/map.png?revision=0', timeout=3)
        self.assertEqual(result.exception.code, 409)
        with urlopen(self.url+'/api/map.png?revision='+str(self.state.revision), timeout=3) as response:
            self.assertEqual(response.read()[:8], b'\x89PNG\r\n\x1a\n')


if __name__ == '__main__':
    unittest.main()
