import json
import os
import re
import subprocess
import threading
import time

AP_CON_NAME = os.environ.get('PIROBOT_AP_CON', 'PiRobot-Hotspot')
AP_SSID = os.environ.get('PIROBOT_AP_SSID', 'PiRobot-Setup')
AP_PASS = os.environ.get('PIROBOT_AP_PASS', '12345678')
AP_IP = os.environ.get('PIROBOT_AP_IP', '10.42.0.1')

_OP_LOCK = threading.Lock()
_STATE_LOCK = threading.Lock()
_CACHED_IFACE = ''
_CACHED_NETWORKS = []
_CONNECTING_SSID = ''
_LAST_ERROR = ''
_BUSY_UNTIL = 0.0


def _run_cmd(cmd, timeout=15):
    env = os.environ.copy()
    env['LC_ALL'] = 'C'
    env['LANG'] = 'C'
    try:
        res = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            timeout=timeout,
            env=env,
        )
        return res.returncode, (res.stdout or '').strip(), (res.stderr or '').strip()
    except subprocess.TimeoutExpired:
        return 124, '', 'Hết thời gian thực thi lệnh'
    except FileNotFoundError as exc:
        return 127, '', str(exc)
    except Exception as exc:
        return 1, '', str(exc)


def _split_nmcli_terse(line: str):
    # nmcli -t escapes literal ':' as '\:'
    parts = re.split(r'(?<!\\):', line)
    return [p.replace('\\:', ':') for p in parts]


def get_wifi_iface() -> str:
    global _CACHED_IFACE
    env_iface = os.environ.get('PIROBOT_WIFI_IFACE', '').strip()
    if env_iface:
        return env_iface

    rc, out, _ = _run_cmd(['nmcli', '-t', '-f', 'DEVICE,TYPE', 'dev', 'status'], timeout=5)
    if rc == 0 and out:
        for line in out.splitlines():
            cols = _split_nmcli_terse(line)
            if len(cols) >= 2 and cols[1] == 'wifi' and cols[0]:
                _CACHED_IFACE = cols[0]
                return _CACHED_IFACE

    if _CACHED_IFACE:
        return _CACHED_IFACE
    return 'wlan0'


def get_saved_wifi_ssids() -> list:
    rc, out, _ = _run_cmd(['nmcli', '-t', '-f', 'NAME,TYPE', 'con', 'show'], timeout=5)
    if rc != 0 or not out:
        return []
    saved = []
    for line in out.splitlines():
        cols = _split_nmcli_terse(line)
        if len(cols) >= 2 and cols[1] == '802-11-wireless' and cols[0] and cols[0] != AP_CON_NAME:
            saved.append(cols[0])
    return saved


def is_busy() -> bool:
    with _STATE_LOCK:
        return bool(_CONNECTING_SSID) or time.monotonic() < _BUSY_UNTIL


def get_status() -> dict:
    iface = get_wifi_iface()
    rc, out, err = _run_cmd(
        ['nmcli', '-t', '-f', 'GENERAL.STATE,GENERAL.CONNECTION,IP4.ADDRESS', 'dev', 'show', iface],
        timeout=5,
    )

    state_str = ''
    conn_name = ''
    ip_addr = ''
    if rc == 0 and out:
        for line in out.splitlines():
            if line.startswith('GENERAL.STATE:'):
                state_str = line.split(':', 1)[1].strip()
            elif line.startswith('GENERAL.CONNECTION:'):
                conn_name = line.split(':', 1)[1].strip()
                if conn_name == '--':
                    conn_name = ''
            elif line.startswith('IP4.ADDRESS') and not ip_addr:
                val = line.split(':', 1)[1].strip()
                ip_addr = val.split('/', 1)[0].strip()

    is_connected = state_str.startswith('100')
    hotspot_active = is_connected and (conn_name == AP_CON_NAME)

    with _STATE_LOCK:
        connecting = _CONNECTING_SSID
        last_err = _LAST_ERROR

    if connecting:
        mode = 'connecting'
    elif hotspot_active:
        mode = 'hotspot'
    elif is_connected and conn_name:
        mode = 'connected'
    else:
        mode = 'disconnected'

    return {
        'ok': rc == 0,
        'iface': iface,
        'mode': mode,
        'ssid': AP_SSID if hotspot_active else conn_name,
        'connection': conn_name,
        'ip': ip_addr or (AP_IP if hotspot_active else ''),
        'hotspot_active': hotspot_active,
        'hotspot_ssid': AP_SSID,
        'hotspot_pass': AP_PASS,
        'portal_url': 'http://wifi.local',
        'connecting_ssid': connecting,
        'last_error': last_err if rc == 0 else (last_err or err),
        'saved_ssids': get_saved_wifi_ssids(),
    }


def _parse_scan_output(out: str) -> list:
    by_ssid = {}
    for line in out.splitlines():
        if not line.strip():
            continue
        cols = _split_nmcli_terse(line)
        if len(cols) < 4:
            continue
        in_use = cols[0].strip() == '*'
        ssid = cols[1].strip()
        try:
            signal = int(cols[2].strip() or '0')
        except ValueError:
            signal = 0
        security = cols[3].strip()
        if not ssid or ssid == AP_SSID:
            continue
        prev = by_ssid.get(ssid)
        if prev is None or in_use or signal > prev['signal']:
            by_ssid[ssid] = {
                'ssid': ssid,
                'signal': signal,
                'security': security or 'Open',
                'secured': bool(security and security != '--'),
                'in_use': in_use,
            }
    items = list(by_ssid.values())
    items.sort(key=lambda x: (x['in_use'], x['signal']), reverse=True)
    return items


def scan_networks(rescan: bool = True) -> dict:
    global _CACHED_NETWORKS
    iface = get_wifi_iface()
    cmd = ['nmcli', '-t', '-f', 'IN-USE,SSID,SIGNAL,SECURITY', 'dev', 'wifi', 'list', 'ifname', iface]
    if rescan:
        cmd.extend(['--rescan', 'yes'])
    else:
        cmd.extend(['--rescan', 'no'])

    rc, out, err = _run_cmd(cmd, timeout=14)
    items = _parse_scan_output(out) if rc == 0 and out else []

    from_cache = False
    if items:
        with _STATE_LOCK:
            _CACHED_NETWORKS = items
    else:
        # Fallback to non-rescan or cached list (useful when Pi 4 wlan0 is in AP mode)
        if rescan:
            rc2, out2, _ = _run_cmd(
                ['nmcli', '-t', '-f', 'IN-USE,SSID,SIGNAL,SECURITY', 'dev', 'wifi', 'list', 'ifname', iface, '--rescan', 'no'],
                timeout=6,
            )
            if rc2 == 0 and out2:
                items = _parse_scan_output(out2)
        if items:
            with _STATE_LOCK:
                _CACHED_NETWORKS = items
        else:
            with _STATE_LOCK:
                items = list(_CACHED_NETWORKS)
            from_cache = bool(items)

    return {
        'ok': True,
        'networks': items,
        'from_cache': from_cache,
        'error': '' if (rc == 0 or items) else err,
    }


def _ensure_hotspot_profile(iface: str):
    rc, _, _ = _run_cmd(['nmcli', 'con', 'show', AP_CON_NAME], timeout=5)
    if rc != 0:
        rc_add, _, err_add = _run_cmd([
            'nmcli', 'con', 'add',
            'type', 'wifi',
            'ifname', iface,
            'con-name', AP_CON_NAME,
            'autoconnect', 'no',
            'ssid', AP_SSID,
        ], timeout=8)
        if rc_add != 0:
            return False, err_add

    mod_cmd = [
        'nmcli', 'con', 'modify', AP_CON_NAME,
        'connection.interface-name', iface,
        'connection.autoconnect', 'no',
        '802-11-wireless.mode', 'ap',
        '802-11-wireless.band', 'bg',
        '802-11-wireless.ssid', AP_SSID,
        'ipv4.method', 'shared',
        'ipv4.addresses', f'{AP_IP}/24',
        'ipv6.method', 'ignore',
    ]
    if AP_PASS and len(AP_PASS) >= 8:
        mod_cmd.extend(['wifi-sec.key-mgmt', 'wpa-psk', 'wifi-sec.psk', AP_PASS])

    rc_mod, _, err_mod = _run_cmd(mod_cmd, timeout=8)
    return rc_mod == 0, err_mod


def start_hotspot() -> dict:
    with _OP_LOCK:
        iface = get_wifi_iface()
        st = get_status()
        if st.get('hotspot_active'):
            return {'ok': True, 'message': f'Hotspot {AP_SSID} đang hoạt động', 'status': st}

        # Pre-scan before switching wlan0 to AP mode so nearby SSIDs are cached
        scan_networks(rescan=True)

        ok_prof, err_prof = _ensure_hotspot_profile(iface)
        if not ok_prof:
            return {'ok': False, 'error': f'Lỗi tạo profile Hotspot: {err_prof}'}

        rc_up, _, err_up = _run_cmd(['nmcli', '--wait', '15', 'con', 'up', AP_CON_NAME], timeout=18)
        if rc_up != 0:
            return {'ok': False, 'error': f'Không bật được Hotspot: {err_up}'}

        return {
            'ok': True,
            'message': f'Đã bật Wi-Fi phát trực tiếp: {AP_SSID}',
            'status': get_status(),
        }


def stop_hotspot() -> dict:
    with _OP_LOCK:
        rc, _, err = _run_cmd(['nmcli', 'con', 'down', AP_CON_NAME], timeout=10)
        return {'ok': rc == 0, 'error': err if rc != 0 else ''}


def forget_network(ssid: str) -> dict:
    ssid = (ssid or '').strip()
    if not ssid or ssid == AP_CON_NAME:
        return {'ok': False, 'error': 'Tên mạng không hợp lệ'}
    rc, _, err = _run_cmd(['nmcli', 'con', 'delete', ssid], timeout=8)
    return {'ok': rc == 0, 'error': err if rc != 0 else ''}


def _connect_worker(ssid: str, password: str):
    global _CONNECTING_SSID, _LAST_ERROR, _BUSY_UNTIL
    try:
        with _OP_LOCK:
            iface = get_wifi_iface()
            _run_cmd(['nmcli', 'con', 'down', AP_CON_NAME], timeout=10)
            time.sleep(1.0)
            _run_cmd(['nmcli', 'dev', 'wifi', 'rescan', 'ifname', iface], timeout=8)
            time.sleep(1.2)

            if password:
                # Delete stale profile of the same SSID so updated password always takes effect
                _run_cmd(['nmcli', 'con', 'delete', ssid], timeout=5)
                cmd = ['nmcli', '--wait', '22', 'dev', 'wifi', 'connect', ssid, 'password', password, 'ifname', iface]
            else:
                cmd = ['nmcli', '--wait', '22', 'dev', 'wifi', 'connect', ssid, 'ifname', iface]

            rc, _, err = _run_cmd(cmd, timeout=26)
            connected = False
            if rc == 0:
                for _ in range(8):
                    st = get_status()
                    if st.get('mode') == 'connected' and st.get('ip'):
                        connected = True
                        break
                    time.sleep(0.7)

            if connected:
                with _STATE_LOCK:
                    _LAST_ERROR = ''
                    _CONNECTING_SSID = ''
                    _BUSY_UNTIL = time.monotonic() + 3.0
                return

            # Connection failed -> fall back to Hotspot so user never gets locked out
            with _STATE_LOCK:
                _LAST_ERROR = f'Không kết nối được "{ssid}": {err or "sai mật khẩu hoặc không nhận được IP"}. Đã bật lại Hotspot.'
                _CONNECTING_SSID = ''
                _BUSY_UNTIL = time.monotonic() + 10.0

            ok_prof, _ = _ensure_hotspot_profile(iface)
            if ok_prof:
                _run_cmd(['nmcli', '--wait', '15', 'con', 'up', AP_CON_NAME], timeout=18)
    finally:
        with _STATE_LOCK:
            _CONNECTING_SSID = ''


def connect_wifi_async(ssid: str, password: str = '') -> dict:
    global _CONNECTING_SSID, _LAST_ERROR, _BUSY_UNTIL
    ssid = (ssid or '').strip()
    if not ssid:
        return {'ok': False, 'error': 'Vui lòng nhập hoặc chọn tên Wi-Fi (SSID)'}

    with _STATE_LOCK:
        if _CONNECTING_SSID:
            return {'ok': False, 'error': f'Đang thử kết nối tới "{_CONNECTING_SSID}", vui lòng đợi...'}
        _CONNECTING_SSID = ssid
        _LAST_ERROR = ''
        _BUSY_UNTIL = time.monotonic() + 45.0

    def _delayed_start():
        # Brief pause so HTTP response reaches the browser before Hotspot drops
        time.sleep(0.8)
        _connect_worker(ssid, password)

    threading.Thread(target=_delayed_start, daemon=True).start()
    return {
        'ok': True,
        'message': f'Đang kết nối tới Wi-Fi "{ssid}". Nếu thất bại sau ~25 giây, Pi sẽ tự phát lại "{AP_SSID}".',
        'hotspot_ssid': AP_SSID,
    }
