#!/usr/bin/env python3
"""drone_rpi_listener: runs on the drone RPi and fires the launcher when the dog says so.

  python3 drone_rpi_listener.py --token-file ~/drone_token --cmd "python3 /home/pi/launch_drone.py"
  python3 drone_rpi_listener.py --token-file ~/drone_token --gpio 17 --pulse 0.5   # pulse a pin
  python3 drone_rpi_listener.py --token-file ~/drone_token --dry-run              # log only

Python 3 standard library only (gpiozero for --gpio). No ROS on the RPi.

  POST /launch   {"command": "launch", "id": "<launch id>"}, header X-Launch-Token: <token>
                 -> fires, 200 {"ok": true, ...}
                 401 without the right token (only our dog knows it: group 13 shares
                 unit 07's wired network). The same id never fires twice (a retried
                 request is answered 200 "already done"). At most --max-launches (3, the
                 booklet's limit per run) until POST /arm, and --min-gap s between launches.
  POST /arm      reset the count for the next run (needs the token too)
  GET  /health   {"launches": n, "max": 3, "last_at": ...}

Make the token once, copy the same file to the VC (~/drone_token) and the RPi, keep it out of
git:  python3 -c "import secrets; print(secrets.token_hex(16))" > ~/drone_token

The dog's drone_launch node posts to http://<this RPi>:8080/launch (robot.launch.py
drone:=true drone_url:=http://<rpi ip>:8080/launch). Test from the laptop with
  curl -X POST http://<rpi ip>:8080/launch -d '{"command":"launch"}'
"""

import argparse
import json
import os
import secrets
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


class Launcher:

    def __init__(self, cmd=None, gpio=None, pulse=0.5, dry_run=False, token='',
                 max_launches=3, min_gap=3.0):
        self.cmd, self.gpio, self.pulse, self.dry_run = cmd, gpio, pulse, dry_run
        self.token, self.max_launches, self.min_gap = token, max_launches, min_gap
        self.launches = 0
        self.launched_at = None
        self.ids = set()
        self.lock = threading.Lock()
        self.pin = None
        if gpio is not None and not dry_run:
            from gpiozero import OutputDevice
            self.pin = OutputDevice(gpio, active_high=True, initial_value=False)

    def allowed(self, token):
        return not self.token or secrets.compare_digest(str(token or ''), self.token)

    def fire(self, launch_id=None):
        with self.lock:
            if launch_id and launch_id in self.ids:
                return 200, {'ok': True, 'already_done': True}
            if self.launches >= self.max_launches:
                return 409, {'ok': False, 'error': f'{self.max_launches} launches used: '
                             'POST /arm for the next run'}
            if self.launched_at and time.time() - self.launched_at < self.min_gap:
                return 409, {'ok': False, 'error': 'too soon after the last launch'}
            self.launches += 1
            self.launched_at = time.time()
            if launch_id:
                self.ids.add(launch_id)
        print(f'[{time.strftime("%H:%M:%S")}] LAUNCH {self.launches}/{self.max_launches} '
              f'(id {launch_id})', flush=True)
        if self.dry_run:
            return 200, {'ok': True, 'dry_run': True}
        if self.pin is not None:
            self.pin.on()
            time.sleep(self.pulse)
            self.pin.off()
        if self.cmd:
            r = subprocess.run(self.cmd, shell=True, capture_output=True, text=True, timeout=30)
            return (200 if r.returncode == 0 else 500), {
                'ok': r.returncode == 0, 'returncode': r.returncode,
                'stdout': r.stdout[-500:], 'stderr': r.stderr[-500:]}
        return 200, {'ok': True}

    def arm(self):
        with self.lock:
            self.launches = 0
            self.launched_at = None
        return 200, {'ok': True, 'launches': 0}


def make_handler(launcher):
    class Handler(BaseHTTPRequestHandler):
        def reply(self, code, body):
            data = json.dumps(body).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path == '/health':
                self.reply(200, {'launches': launcher.launches, 'max': launcher.max_launches,
                                 'last_at': launcher.launched_at})
            else:
                self.reply(404, {'error': 'not found'})

        def do_POST(self):
            n = int(self.headers.get('Content-Length') or 0)
            try:
                body = json.loads(self.rfile.read(n) or b'{}')
            except ValueError:
                body = {}
            if not launcher.allowed(self.headers.get('X-Launch-Token') or body.get('token')):
                print(f'refused a request without the token from {self.client_address[0]}',
                      flush=True)
                self.reply(401, {'ok': False, 'error': 'bad token'})
            elif self.path == '/launch' and body.get('command', 'launch') == 'launch':
                self.reply(*launcher.fire(body.get('id')))
            elif self.path == '/arm':
                self.reply(*launcher.arm())
            else:
                self.reply(404, {'error': 'not found'})

    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--host', default='0.0.0.0')
    ap.add_argument('--port', type=int, default=8080)
    ap.add_argument('--cmd', help='shell command that launches the drone')
    ap.add_argument('--gpio', type=int, help='BCM pin to pulse high')
    ap.add_argument('--pulse', type=float, default=0.5, help='s the pin stays high')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--token', default='', help='shared secret (prefer --token-file)')
    ap.add_argument('--token-file', help='file holding the shared secret')
    ap.add_argument('--max-launches', type=int, default=3)
    ap.add_argument('--min-gap', type=float, default=3.0, help='s between launches')
    a = ap.parse_args()
    if not (a.cmd or a.gpio is not None or a.dry_run):
        ap.error('give --cmd, --gpio or --dry-run')
    token = a.token
    if a.token_file:
        with open(os.path.expanduser(a.token_file)) as f:
            token = f.read().strip()
    if not token:
        print('WARNING: no token: anything on this network can launch', flush=True)
    launcher = Launcher(a.cmd, a.gpio, a.pulse, a.dry_run, token, a.max_launches, a.min_gap)
    srv = ThreadingHTTPServer((a.host, a.port), make_handler(launcher))
    print(f'drone listener on {a.host}:{a.port}, {a.max_launches} launches', flush=True)
    srv.serve_forever()


if __name__ == '__main__':
    main()
