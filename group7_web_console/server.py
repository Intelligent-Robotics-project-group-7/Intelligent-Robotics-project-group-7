#!/usr/bin/env python3
"""ZH: 局域网只读搜救监控；Windows 浏览器无需安装 ROS。
EN: Read-only LAN rescue monitor; Windows browsers require no ROS installation.
"""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import sys
from urllib.parse import urlsplit, parse_qs

from core import MonitorState

STATIC = Path(__file__).resolve().parent / 'static'


def handler_for(state):
    """ZH: 仅开放固定的只读路由。 EN: Expose fixed read-only routes only."""
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def send(self, code, body, kind, headers=None):
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('Content-Security-Policy', "default-src 'self'; img-src 'self' blob:; style-src 'self'; script-src 'self'; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'")
            for name, value in (headers or {}).items():
                self.send_header(name, value)
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass

        def do_GET(self):
            route = urlsplit(self.path)
            if route.path == '/api/state':
                self.send(200, json.dumps(state.snapshot(), ensure_ascii=False, allow_nan=False).encode(), 'application/json; charset=utf-8')
            elif route.path == '/api/map.png':
                with state.lock:
                    image, revision = state.image, state.revision
                requested = parse_qs(route.query).get('revision', [str(revision)])[0]
                if not image:
                    self.send(404, b'No map received', 'text/plain')
                elif requested != str(revision):
                    self.send(409, b'Map revision changed; request state again', 'text/plain')
                else:
                    self.send(200, image, 'image/png', {'X-Map-Revision': str(revision)})
            else:
                files = {'/': ('index.html', 'text/html; charset=utf-8'),
                         '/index.html': ('index.html', 'text/html; charset=utf-8'),
                         '/styles.css': ('styles.css', 'text/css; charset=utf-8'),
                         '/app.mjs': ('app.mjs', 'text/javascript; charset=utf-8'),
                         '/geometry.mjs': ('geometry.mjs', 'text/javascript; charset=utf-8')}
                selected = files.get(route.path)
                if selected:
                    self.send(200, (STATIC / selected[0]).read_bytes(), selected[1])
                else:
                    self.send(404, b'Not found', 'text/plain')

        def do_POST(self):
            self.send(405, b'Read-only monitor', 'text/plain', {'Allow': 'GET'})
            self.close_connection = True

        def log_message(self, format, *args):
            # ZH: 轮询不刷终端，错误仍输出。 EN: Suppress polling noise; retain HTTP errors.
            if args and str(args[1] if len(args) > 1 else '') not in ('200', '304'):
                super().log_message(format, *args)
    return Handler


def arguments(argv=None):
    """ZH: 话题和坐标系可配置，无需改原项目。 EN: Configure topics/frames without editing the original project."""
    p = argparse.ArgumentParser(description='Group 7 LAN web monitor / 局域网网页监控')
    p.add_argument('--host', default='0.0.0.0')
    p.add_argument('--port', type=int, default=8080)
    p.add_argument('--demo', action='store_true', help='Synthetic preview; no ROS / 合成演示，不连接 ROS')
    p.add_argument('--use-sim-time', action=argparse.BooleanOptionalAction, default=True)
    p.add_argument('--map-frame', default='map')
    p.add_argument('--base-frame', default='base_link')
    p.add_argument('--map-durability', choices=['transient_local', 'volatile'], default='transient_local')
    for key, default in (('map', '/map'), ('target', '/rescue_target'), ('alert', '/meg_navigation/alert'),
                         ('status', '/meg_navigation/status'), ('odom', '/odom'), ('path', '/plan')):
        p.add_argument('--' + key + '-topic', default=default)
    return p.parse_args(argv)


def main():
    args = arguments()
    topics = {key: getattr(args, key + '_topic') for key in ('map', 'target', 'alert', 'status', 'odom', 'path')}
    state = MonitorState(args.map_frame, args.base_frame, 'demo' if args.demo else 'ros', topics)
    try:
        server = ThreadingHTTPServer((args.host, args.port), handler_for(state))
    except OSError as exc:
        raise SystemExit(f'Cannot open port / 无法打开端口 {args.port}: {exc}')
    bridge = None
    try:
        if args.demo:
            from demo import DemoBridge
            bridge = DemoBridge(state)
        else:
            from ros_bridge import RosBridge
            bridge = RosBridge(state, args)
        print(f'Group 7 monitor / 网页监控: http://127.0.0.1:{args.port}', flush=True)
        print(f'LAN / 局域网: http://<Ubuntu-IP>:{args.port} | Ctrl+C to stop / 退出', flush=True)
        if args.demo:
            print('DEMO DATA ONLY / 当前全部为合成演示数据', flush=True)
        server.serve_forever(poll_interval=.25)
    except ModuleNotFoundError as exc:
        print(f'Missing dependency / 缺少依赖: {exc}\nSource group7_env.sh on Ubuntu, or use --demo on Windows.', file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        if bridge:
            bridge.stop()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
