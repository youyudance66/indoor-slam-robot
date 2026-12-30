"""Serve the click-navigation display and narrow operator interface on loopback."""
import argparse
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import secrets
from threading import Lock
import time
from urllib.parse import urlsplit

from control_mailbox import atomic
from retry_mailbox import read_json, read_offer, request_retry
from web_mailbox import MANUAL_LEASE_NS, MANUAL_REQUEST, REQUEST, fresh, manual_stop_path, validate

HERE = Path(__file__).resolve().parent


class Server(ThreadingHTTPServer):
    def __init__(self, directory, port, mode, *, manual=False):
        self.manual_enabled = manual
        self.directory, self.mode, self.token = directory, mode, secrets.token_urlsafe(24)
        self.lock = Lock()
        super().__init__(('127.0.0.1', port), Handler)
        self.host = f'127.0.0.1:{self.server_port}'


class Handler(BaseHTTPRequestHandler):
    def setup(self):
        super().setup()
        self.connection.settimeout(3)

    def log_message(self, *args):
        pass

    def respond(self, status, data, content='application/json; charset=utf-8'):
        body = json.dumps(data).encode() if not isinstance(data, bytes) else data
        self.send_response(status)
        self.send_header('Content-Type', content)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Content-Security-Policy', "default-src 'self'; script-src 'self'; style-src 'self'; object-src 'none'; frame-ancestors 'none'; base-uri 'none'")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (OSError, TimeoutError):
            pass

    def do_GET(self):
        s = self.server
        if self.headers.get('Host') != s.host:
            return self.respond(403, {})
        path = urlsplit(self.path).path
        files = {'/': ('index.html','text/html'), '/view.css': ('view.css','text/css'),
                 '/view.js': ('view.js','text/javascript')}
        if path in files:
            file, mime = files[path]
            return self.respond(200, (HERE/'web'/file).read_bytes(), mime+'; charset=utf-8')
        if path == '/api/state':
            status = read_json(s.directory/'web-nav.json') or {}
            state = read_json(s.directory/'web-frame.json') or {}
            online = not (s.directory/'finish').exists() and fresh(status.get('ns'), limit=1_000_000_000)
            view_online = fresh(state.get('ns'), limit=1_500_000_000)
            return self.respond(200, {'mode':s.mode,'token':s.token,'manual_enabled':s.manual_enabled,'online':online,'view_online':view_online,
                                      'nav':status,'view':state,'retry':read_offer(s.directory) if online and view_online else None})
        if path in ('/api/map', '/api/costmap', '/api/global-costmap', '/api/collision', '/api/fault'):
            file = s.directory/('web-'+path.split('/')[-1]+'.json')
            try:
                return self.respond(200, file.read_bytes())
            except OSError:
                return self.respond(404, {})
        self.respond(404, {})

    # 浏览器只请求本地服务；先核对主机、会话和请求字段，再通过文件交给 ROS，而不是直发电机。
    def do_POST(self):
        s = self.server
        if (self.path != '/api/command' or self.headers.get('Host') != s.host or
                self.headers.get('Origin') != 'http://'+s.host or
                not secrets.compare_digest(self.headers.get('X-View-Token','').encode(), s.token.encode())):
            return self.respond(403, {'error':'请求不属于当前导航网页'})
        try:
            size = int(self.headers.get('Content-Length','0'))
            if not 0 < size <= 512:
                raise ValueError()
            data = json.loads(self.rfile.read(size))
        except (OSError, ValueError, RecursionError):
            return self.respond(400, {'error':'无效请求'})
        if not validate(data):
            return self.respond(400, {'error':'无效的导航命令'})
        action = data['action']
        if action in ('manual', 'manual_stop') and not s.manual_enabled:
            return self.respond(409, {'error':'本次会话未启用键盘手动'})
        with s.lock:
            nav = read_json(s.directory/'web-nav.json') or {}
            frame = read_json(s.directory/'web-frame.json') or {}
            if action in ('manual', 'manual_stop'):
                return self.manual(data, nav, frame)
            base = (nav.get('bridge') or {}).get('base') or {}
            if action != 'cancel' and base.get('faults'):
                return self.respond(409, {'error':'\u5e95\u677f\u6545\u969c\u9501\u5b58\uff0c\u8bf7\u5148\u6392\u9664\u73b0\u573a\u963b\u6321'})
            if ((s.directory/'finish').exists() or not fresh(nav.get('ns'), limit=1_000_000_000) or
                    nav.get('serial') != data['serial'] or (action != 'cancel' and
                    (not nav.get('ready') or not fresh(frame.get('ns'), limit=1_500_000_000)))):
                return self.respond(409, {'error':'导航状态已变化，等页面更新后再操作'})
            try:
                if action == 'retry':
                    offer = read_offer(s.directory)
                    if (not offer or offer['goal'] != data['serial'] or offer['token'] != data['offer']
                            or not request_retry(s.directory, offer)):
                        return self.respond(409, {'error':'原目标暂不可继续'})
                else:
                    path = s.directory/REQUEST
                    if path.exists():
                        return self.respond(409, {'error':'上一条请求正在处理'})
                    atomic(path, {**data,'sent_ns':time.time_ns()})
            except OSError:
                return self.respond(503, {'error':'未能提交，请再试一次'})
        self.respond(202, {'accepted':True})


    # 一次按键以 press 标识，后续 HTTP 请求只续同一个动作，释放不能误停另一手动操作。
    def manual(self, data, nav, frame):
        # Called under the server lock. A release is a tombstone for its press,
        # so an in-flight heartbeat cannot rearm after a keyup or blur.
        path = self.server.directory/MANUAL_REQUEST
        last = read_json(path) or {}
        key = data['press']
        stop = manual_stop_path(self.server.directory, key)
        moving = (last.get('action') == 'manual' and fresh(last.get('sent_ns'), limit=MANUAL_LEASE_NS)
                  and not manual_stop_path(self.server.directory, last['press']).exists())
        if data['action'] == 'manual_stop':
            if (moving or nav.get('manual_press')) and key not in (last.get('press'), nav.get('manual_press')):
                return self.respond(409, {'error':'手动操作已变化'})
        elif ((self.server.directory/'finish').exists() or not fresh(nav.get('ns'), limit=500_000_000)
                or not fresh(frame.get('ns'), limit=1_500_000_000) or nav.get('serial') != data['serial']
                or nav.get('active') or nav.get('manual_last') == key
                or stop.exists()
                or (moving and last.get('press') != key)
                or not (nav.get('manual_press') == key or nav.get('manual_ready'))):
            return self.respond(409, {'error':'手动控制暂不可用，松键后再试'})
        # The release is immutable and separate from the lease being read in WSL.
        # On Windows a simultaneous read can temporarily prevent replacing the lease.
        target = stop if data['action'] == 'manual_stop' else path
        if target == stop and stop.exists():
            return self.respond(202, {'accepted':True})
        payload = {**data, 'sent_ns':time.time_ns()}
        for attempt in range(3):
            try:
                atomic(target, payload)
                break
            except PermissionError:
                if attempt == 2:
                    return self.respond(503, {'error':'未能提交手动控制'})
                time.sleep(.004)
            except OSError:
                return self.respond(503, {'error':'未能提交手动控制'})
        return self.respond(202, {'accepted':True})


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('directory', type=Path)
    p.add_argument('--port', type=int, default=0)
    p.add_argument('--mode', choices=('live','sim'), default='live')
    p.add_argument('--manual', action='store_true')
    a = p.parse_args()
    with Server(a.directory, a.port, a.mode, manual=a.manual) as server:
        url = 'http://'+server.host+'/'
        atomic(a.directory/'web-url.json', {'url':url})
        print(url, flush=True)
        server.serve_forever()


if __name__ == '__main__':
    main()
