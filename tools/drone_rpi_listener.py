#!/usr/bin/env python3
"""drone_rpi_listener: runs on the drone RPi and fires the launcher when the dog says so.

  python3 drone_rpi_listener.py --port 8080 --cmd "python3 /home/pi/launch_drone.py"
  python3 drone_rpi_listener.py --port 8080 --gpio 17 --pulse 0.5     # pulse a pin high
  python3 drone_rpi_listener.py --dry-run                              # log only

Python 3 standard library only (gpiozero for --gpio). No ROS on the RPi.

  POST /launch   {"command": "launch"}  -> runs the launch once, 200 {"ok": true, ...}
                 a second launch is refused (409) until POST /arm, so a repeated or late
                 message can't fire twice
  POST /arm      re-arm after a launch (or a test)
  GET  /health   {"armed": true/false, "launched_at": ...}

The dog's drone_launch node posts to http://<this RPi>:8080/launch (robot.launch.py
drone:=true drone_url:=http://<rpi ip>:8080/launch). Test from the laptop with
  curl -X POST http://<rpi ip>:8080/launch -d '{"command":"launch"}'
"""

import argparse
import json
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


class Launcher:

    def __init__(self, cmd=None, gpio=None, pulse=0.5, dry_run=False):
        self.cmd, self.gpio, self.pulse, self.dry_run = cmd, gpio, pulse, dry_run
        self.armed = True
        self.launched_at = None
        self.lock = threading.Lock()
        self.pin = None
        if gpio is not None and not dry_run:
            from gpiozero import OutputDevice
            self.pin = OutputDevice(gpio, active_high=True, initial_value=False)

    def fire(self):
        with self.lock:
            if not self.armed:
                return 409, {'ok': False, 'error': 'already launched: POST /arm to re-arm',
                             'launched_at': self.launched_at}
            self.armed = False
            self.launched_at = time.time()
        print(f'[{time.strftime("%H:%M:%S")}] LAUNCH', flush=True)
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
            self.armed = True
        return 200, {'ok': True, 'armed': True}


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
                self.reply(200, {'armed': launcher.armed, 'launched_at': launcher.launched_at})
            else:
                self.reply(404, {'error': 'not found'})

        def do_POST(self):
            n = int(self.headers.get('Content-Length') or 0)
            try:
                body = json.loads(self.rfile.read(n) or b'{}')
            except ValueError:
                body = {}
            if self.path == '/launch' and body.get('command', 'launch') == 'launch':
                self.reply(*launcher.fire())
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
    a = ap.parse_args()
    if not (a.cmd or a.gpio is not None or a.dry_run):
        ap.error('give --cmd, --gpio or --dry-run')
    launcher = Launcher(a.cmd, a.gpio, a.pulse, a.dry_run)
    srv = ThreadingHTTPServer((a.host, a.port), make_handler(launcher))
    print(f'drone listener on {a.host}:{a.port}, armed', flush=True)
    srv.serve_forever()


if __name__ == '__main__':
    main()
