#!/usr/bin/env python3
"""Standalone Auto-Hotspot watchdog + fallback HTTP Wi-Fi portal (port 8088)
and dynamic port-80 router for Raspberry Pi 4."""

import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

REPO_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
OMNI_PKG_DIR = os.path.join(REPO_DIR, 'ros2_ws', 'src', 'omni_robot')
if OMNI_PKG_DIR not in sys.path:
    sys.path.insert(0, OMNI_PKG_DIR)

from omni_robot import wifi_manager  # noqa: E402

WIFI_HTML_PATH = os.path.join(OMNI_PKG_DIR, 'web', 'wifi.html')
PORTAL_PORT = int(os.environ.get('PIROBOT_WIFI_PORTAL_PORT', '8088'))
DASHBOARD_PORT = int(os.environ.get('PIROBOT_DASHBOARD_PORT', '8000'))
BOOT_GRACE_SEC = float(os.environ.get('PIROBOT_WIFI_BOOT_GRACE', '25'))
DISCONNECT_GRACE_SEC = float(os.environ.get('PIROBOT_WIFI_DISCONNECT_GRACE', '15'))

_STOP_EVENT = threading.Event()


def _is_port_open(port: int, host: str = '127.0.0.1') -> bool:
    try:
        with socket.create_connection((host, port), timeout=0.6):
            return True
    except OSError:
        return False


def _sync_port80_redirect(target_port: int, last_target: int) -> int:
    if target_port == last_target:
        return last_target
    other_port = PORTAL_PORT if target_port == DASHBOARD_PORT else DASHBOARD_PORT
    for chain in ('PREROUTING', 'OUTPUT'):
        subprocess.run(
            ['iptables', '-t', 'nat', '-D', chain, '-m', 'addrtype', '--dst-type', 'LOCAL',
             '-p', 'tcp', '--dport', '80', '-j', 'REDIRECT', '--to-port', str(other_port)],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False,
        )
        chk = subprocess.run(
            ['iptables', '-t', 'nat', '-C', chain, '-m', 'addrtype', '--dst-type', 'LOCAL',
             '-p', 'tcp', '--dport', '80', '-j', 'REDIRECT', '--to-port', str(target_port)],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False,
        )
        if chk.returncode != 0:
            subprocess.run(
                ['iptables', '-t', 'nat', '-A', chain, '-m', 'addrtype', '--dst-type', 'LOCAL',
                 '-p', 'tcp', '--dport', '80', '-j', 'REDIRECT', '--to-port', str(target_port)],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False,
            )
    return target_port


class AvahiAliasManager:
    """Publishes wifi.local via avahi-publish for the currently active IPv4."""

    def __init__(self):
        self.proc = None
        self.last_ip = ''
        self.avahi_bin = shutil.which('avahi-publish') or shutil.which('avahi-publish-address')

    def sync(self, ip: str):
        if not self.avahi_bin:
            return
        ip = (ip or '').strip()
        if ip == self.last_ip and self.proc is not None and self.proc.poll() is None:
            return
        self.stop()
        if not ip:
            return
        cmd = [self.avahi_bin, '-a', '-R', 'wifi.local', ip] if self.avahi_bin.endswith('avahi-publish') \
            else [self.avahi_bin, '-R', 'wifi.local', ip]
        try:
            self.proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.last_ip = ip
        except OSError:
            self.proc = None
            self.last_ip = ''

    def stop(self):
        if self.proc is not None:
            try:
                self.proc.terminate()
                self.proc.wait(timeout=2)
            except Exception:
                try:
                    self.proc.kill()
                except Exception:
                    pass
        self.proc = None
        self.last_ip = ''


class WifiPortalHandler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        pass

    def _send_json(self, obj, code=200):
        body = json.dumps(obj).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _read_json(self):
        try:
            length = int(self.headers.get('Content-Length', '0'))
        except ValueError:
            return {}
        if length <= 0 or length > 65536:
            return {}
        raw = self.rfile.read(length)
        try:
            return json.loads(raw.decode('utf-8'))
        except Exception:
            return {}

    def _send_html_file(self, path: str, fallback: bytes):
        try:
            with open(path, 'rb') as f:
                body = f.read()
        except OSError:
            body = fallback
        self.send_response(200)
        self.send_header('Content-Type', 'text/html; charset=utf-8')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        parsed = urlparse(self.path)
        if parsed.path in ('/', '/wifi', '/index.html'):
            self._send_html_file(WIFI_HTML_PATH, b'<h1>wifi.html not found</h1>')
        elif parsed.path == '/dashboard':
            msg = (
                '<!DOCTYPE html><html lang="vi"><meta charset="utf-8">'
                '<body style="font-family:sans-serif;background:#070b14;color:#e2e8f0;padding:24px;">'
                '<h2>Robot Dashboard (ROS 2) chưa chạy</h2>'
                '<p>Web Dashboard chính ở cổng 8000 hiện chưa khởi động. '
                'Bạn vẫn có thể cấu hình Wi-Fi tại đây.</p>'
                '<p><a href="/wifi" style="color:#38bdf8;">← Quay lại trang cấu hình Wi-Fi</a></p>'
                '</body></html>'
            ).encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(msg)))
            self.end_headers()
            self.wfile.write(msg)
        elif parsed.path == '/api/wifi/status':
            self._send_json(wifi_manager.get_status())
        elif parsed.path == '/api/wifi/scan':
            self._send_json(wifi_manager.scan_networks(rescan=True))
        else:
            # Captive portal friendly fallback -> redirect to wifi.html
            self.send_response(302)
            self.send_header('Location', '/wifi')
            self.end_headers()

    def do_POST(self):
        parsed = urlparse(self.path)
        body = self._read_json()
        if parsed.path == '/api/wifi/connect':
            res = wifi_manager.connect_wifi_async(body.get('ssid', ''), body.get('password', ''))
            self._send_json(res)
        elif parsed.path == '/api/wifi/hotspot':
            self._send_json(wifi_manager.start_hotspot())
        elif parsed.path == '/api/wifi/forget':
            self._send_json(wifi_manager.forget_network(body.get('ssid', '')))
        else:
            self._send_json({'error': 'not found'}, code=404)


def _watchdog_loop(alias_mgr: AvahiAliasManager):
    start_ts = time.monotonic()
    disconnected_since = None
    last_port80_target = -1

    while not _STOP_EVENT.is_set():
        # 1. Route port 80 to ROS dashboard (:8000) when running, else fallback Wi-Fi portal (:8088)
        target = DASHBOARD_PORT if _is_port_open(DASHBOARD_PORT) else PORTAL_PORT
        last_port80_target = _sync_port80_redirect(target, last_port80_target)

        # 2. Check Wi-Fi state & auto-hotspot fallback
        st = wifi_manager.get_status()
        alias_mgr.sync(st.get('ip', ''))

        mode = st.get('mode')
        now = time.monotonic()
        if wifi_manager.is_busy() or mode in ('connected', 'hotspot', 'connecting'):
            disconnected_since = None
        else:
            # mode == 'disconnected'
            if (now - start_ts) >= BOOT_GRACE_SEC:
                if disconnected_since is None:
                    disconnected_since = now
                elif (now - disconnected_since) >= DISCONNECT_GRACE_SEC:
                    print(f'[pirobot-wifi] Mat Wi-Fi, tu dong bat Hotspot {wifi_manager.AP_SSID}...', flush=True)
                    res = wifi_manager.start_hotspot()
                    print(f'[pirobot-wifi] Ket qua Hotspot: {res.get("ok")} {res.get("error", "")}', flush=True)
                    disconnected_since = None

        _STOP_EVENT.wait(5.0)


def main():
    alias_mgr = AvahiAliasManager()
    httpd = ThreadingHTTPServer(('0.0.0.0', PORTAL_PORT), WifiPortalHandler)

    def _handle_sig(_signum, _frame):
        _STOP_EVENT.set()
        alias_mgr.stop()
        threading.Thread(target=httpd.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, _handle_sig)
    signal.signal(signal.SIGINT, _handle_sig)

    wd = threading.Thread(target=_watchdog_loop, args=(alias_mgr,), daemon=True)
    wd.start()

    print(f'[pirobot-wifi] Fallback portal listening on 0.0.0.0:{PORTAL_PORT}', flush=True)
    try:
        httpd.serve_forever()
    finally:
        _STOP_EVENT.set()
        alias_mgr.stop()
        httpd.server_close()


if __name__ == '__main__':
    main()
