#!/usr/bin/env python3
"""Captive portal for Wi‑Fi + robot name setup.

Hotspot rule (only):
  Start AP only when there is no usable saved Wi‑Fi profile whose SSID is
  visible nearby (and the robot is not already online on Wi‑Fi).
  Otherwise try to bring up a saved connection and exit.

Form fields: Wi‑Fi + password + robot name + time zone.
Writes /etc/navpro/robot.yaml

Time zone is applied via `timedatectl set-timezone` immediately on submit
(root already — this whole portal runs as root), independent of whether
Wi‑Fi joins successfully — it needs no network. The field is pre-filled
from the submitting browser's own IANA zone (`Intl.DateTimeFormat`), so the
common case takes zero extra taps; the dropdown underneath it is a real
manual override. NTP itself (systemd-timesyncd) is enabled at the OS-image
level, not by this script — once Wi‑Fi is up, the clock syncs on its own;
what was missing was only ever the UTC *offset*, not the sync mechanism.
"""

from __future__ import annotations

import html
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time
import zoneinfo
from http.server import BaseHTTPRequestHandler, HTTPServer
from typing import Any, Optional
from urllib.parse import parse_qs

from navpromini_setup.robot_config import (
    DEFAULT_AP_PASSWORD,
    RobotConfig,
    ap_ssid_from_mac,
    primary_mac,
    read_cpu_serial,
    save_robot_config,
)

AP_IFACE = os.environ.get('NAVPRO_WIFI_IFACE', 'wlan0')
AP_PASSWORD = os.environ.get('NAVPRO_AP_PASSWORD', DEFAULT_AP_PASSWORD)
AP_ADDR = '10.42.0.1'
CONN_AP = 'navpro-setup-ap'
CONN_SITE = 'navpro-site-wifi'

SHELL_CSS = """
@import url('https://fonts.googleapis.com/css2?family=DM+Sans:ital,opsz,wght@0,9..40,400;0,9..40,500;0,9..40,600;0,9..40,700;1,9..40,400&family=Syne:wght@600;700;800&display=swap');
:root {
  --bg0: #071018; --bg1: #0c1a24; --card: rgba(14, 28, 38, 0.88);
  --line: rgba(120, 180, 200, 0.18); --text: #e8f2f6; --muted: #8aa3b0;
  --accent: #1ec98a; --accent2: #2ec4b6; --err: #ff6b6b; --cyan: #3ecfff;
  --radius: 16px;
}
* { box-sizing: border-box; }
html, body { margin: 0; min-height: 100%; }
body {
  font-family: 'DM Sans', system-ui, sans-serif; color: var(--text);
  background:
    radial-gradient(1200px 600px at 10% -10%, rgba(46, 196, 182, 0.18), transparent 55%),
    radial-gradient(900px 500px at 100% 0%, rgba(30, 201, 138, 0.12), transparent 50%),
    linear-gradient(165deg, var(--bg0), var(--bg1) 45%, #08141c);
  background-attachment: fixed;
}
.wrap { max-width: 440px; margin: 0 auto; padding: 1.75rem 1.25rem 2.5rem; }
.brand { display: flex; align-items: center; gap: 0.75rem; margin-bottom: 1.5rem; }
.mark {
  width: 42px; height: 42px; border-radius: 12px;
  background: linear-gradient(135deg, var(--accent2), var(--accent));
  display: grid; place-items: center;
  font-family: Syne, sans-serif; font-weight: 800; font-size: 0.95rem; color: #042018;
  box-shadow: 0 8px 24px rgba(30, 201, 138, 0.25);
}
.brand h1 { font-family: Syne, sans-serif; font-weight: 700; font-size: 1.35rem; margin: 0; }
.brand p { margin: 0.15rem 0 0; color: var(--muted); font-size: 0.85rem; }
.card {
  background: var(--card); border: 1px solid var(--line); border-radius: var(--radius);
  padding: 1.35rem 1.25rem 1.5rem; backdrop-filter: blur(12px);
  box-shadow: 0 20px 50px rgba(0,0,0,0.35);
}
.meta {
  display: grid; gap: 0.45rem; margin-bottom: 1.15rem; padding: 0.75rem 0.85rem;
  border-radius: 12px; background: rgba(0,0,0,0.22); border: 1px solid var(--line);
  font-size: 0.8rem; color: var(--muted);
}
.meta strong { color: var(--text); font-weight: 600; }
.meta code { font-family: ui-monospace, SFMono-Regular, Menlo, monospace; font-size: 0.78rem; color: var(--accent2); }
label {
  display: block; margin-top: 0.95rem; font-size: 0.78rem; font-weight: 600;
  letter-spacing: 0.04em; text-transform: uppercase; color: var(--muted);
}
input, select {
  width: 100%; margin-top: 0.35rem; padding: 0.7rem 0.85rem; border-radius: 10px;
  border: 1px solid var(--line); background: rgba(4, 14, 20, 0.75);
  color: var(--text); font: inherit; font-size: 0.95rem; outline: none;
}
input:focus, select:focus {
  border-color: rgba(46, 196, 182, 0.55);
  box-shadow: 0 0 0 3px rgba(46, 196, 182, 0.15);
}
select option { background: #0c1a24; }
.row-actions { display: flex; gap: 0.5rem; flex-wrap: wrap; margin-top: 0.55rem; }
a.ghost, button.ghost {
  display: inline-flex; align-items: center; gap: 0.35rem;
  padding: 0.4rem 0.7rem; border-radius: 8px; border: 1px solid var(--line);
  background: transparent; color: var(--accent2); font: inherit; font-size: 0.82rem;
  text-decoration: none; cursor: pointer;
}
button.primary {
  width: 100%; margin-top: 1.35rem; padding: 0.85rem 1rem; border: 0; border-radius: 12px;
  background: linear-gradient(135deg, var(--accent2), var(--accent));
  color: #042018; font: inherit; font-weight: 700; font-size: 1rem; cursor: pointer;
  box-shadow: 0 10px 28px rgba(30, 201, 138, 0.28);
}
button.primary:disabled { opacity: 0.55; cursor: wait; }
.hint { margin: 0.85rem 0 0; color: var(--muted); font-size: 0.82rem; line-height: 1.45; }
#custom_ssid_wrap { display: none; }
.flash { margin-top: 0.9rem; padding: 0.7rem 0.85rem; border-radius: 10px; font-size: 0.88rem; }
.flash.ok { background: rgba(30,201,138,0.12); color: #8dffc4; border: 1px solid rgba(30,201,138,0.3); }
.flash.err { background: rgba(255,107,107,0.12); color: #ffb4b4; border: 1px solid rgba(255,107,107,0.3); }
.status-hero { text-align: center; padding: 0.5rem 0 0.25rem; }
.status-hero h2 { font-family: Syne, sans-serif; font-weight: 700; font-size: 1.45rem; margin: 0.75rem 0 0.35rem; }
.status-hero p { margin: 0; color: var(--muted); font-size: 0.92rem; line-height: 1.45; }
.orb { width: 72px; height: 72px; margin: 0 auto; border-radius: 50%; display: grid; place-items: center; position: relative; }
.orb::before { content: ''; position: absolute; inset: -6px; border-radius: 50%; border: 2px solid transparent; }
.orb.spin::before { border-top-color: var(--cyan); border-right-color: rgba(62,207,255,0.25); animation: spin 0.9s linear infinite; }
.orb.ok { background: rgba(30,201,138,0.15); color: var(--accent); }
.orb.err { background: rgba(255,107,107,0.15); color: var(--err); }
.orb.busy { background: rgba(62,207,255,0.12); color: var(--cyan); }
.orb svg { width: 34px; height: 34px; }
@keyframes spin { to { transform: rotate(360deg); } }
.steps { list-style: none; margin: 1.25rem 0 0; padding: 0; }
.steps li { display: flex; gap: 0.75rem; align-items: flex-start; padding: 0.7rem 0; border-top: 1px solid var(--line); font-size: 0.9rem; }
.steps li:first-child { border-top: 0; }
.dot {
  width: 22px; height: 22px; border-radius: 50%; flex-shrink: 0; margin-top: 1px;
  display: grid; place-items: center; font-size: 0.7rem; font-weight: 700;
  background: rgba(255,255,255,0.06); color: var(--muted); border: 1px solid var(--line);
}
.dot.done { background: rgba(30,201,138,0.2); color: var(--accent); border-color: rgba(30,201,138,0.4); }
.dot.active { background: rgba(62,207,255,0.2); color: var(--cyan); border-color: rgba(62,207,255,0.45); }
.dot.fail { background: rgba(255,107,107,0.2); color: var(--err); border-color: rgba(255,107,107,0.4); }
.step-body strong { display: block; font-weight: 600; }
.step-body span { color: var(--muted); font-size: 0.82rem; }
.detail {
  margin-top: 0.85rem; padding: 0.7rem 0.85rem; border-radius: 10px;
  background: rgba(0,0,0,0.2); font-size: 0.84rem; color: var(--muted); word-break: break-word;
}
.detail strong { color: var(--text); }
"""

FORM_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width, initial-scale=1"/>
<title>NavPro · Robot setup</title>
<style>{css}</style>
<script>
function onSsidChange(sel) {{
  var wrap = document.getElementById('custom_ssid_wrap');
  var custom = document.getElementById('wifi_ssid_custom');
  if (sel.value === '__other__') {{
    wrap.style.display = 'block'; custom.required = true;
  }} else {{
    wrap.style.display = 'none'; custom.required = false; custom.value = '';
  }}
}}
function beforeSubmit(form) {{
  var sel = document.getElementById('wifi_ssid_select');
  var hidden = document.getElementById('wifi_ssid');
  if (sel.value === '__other__') {{
    hidden.value = document.getElementById('wifi_ssid_custom').value.trim();
  }} else {{
    hidden.value = sel.value;
  }}
  if (!hidden.value) {{ alert('Select or enter a Wi‑Fi network'); return false; }}
  var btn = form.querySelector('button.primary');
  if (btn) {{ btn.disabled = true; btn.textContent = 'Submitting…'; }}
  return true;
}}
// Pre-select whatever timezone this browser/phone already believes it's
// in — Intl exposes the real IANA zone (e.g. "Asia/Kolkata"), not just an
// offset, so this is a correct default, not a guess. Still just a
// preselection: the dropdown stays a real manual choice underneath it.
window.addEventListener('DOMContentLoaded', function() {{
  try {{
    var tz = Intl.DateTimeFormat().resolvedOptions().timeZone;
    var sel = document.getElementById('wifi_timezone');
    if (tz && sel) {{
      for (var i = 0; i < sel.options.length; i++) {{
        if (sel.options[i].value === tz) {{ sel.selectedIndex = i; break; }}
      }}
    }}
  }} catch (e) {{}}
}});
</script>
</head>
<body>
  <div class="wrap">
    <div class="brand">
      <div class="mark">NP</div>
      <div><h1>NavPro</h1><p>Robot setup</p></div>
    </div>
    <div class="card">
      <div class="meta">
        <div>Hotspot <strong><code>{ap_ssid}</code></strong></div>
        <div>Password <strong><code>{ap_password}</code></strong></div>
        <div>MAC {mac} · Board {serial}</div>
      </div>
      <form method="POST" action="/save" onsubmit="return beforeSubmit(this)">
        <input type="hidden" name="wifi_ssid" id="wifi_ssid" value=""/>
        <label>Wi‑Fi</label>
        <select id="wifi_ssid_select" required onchange="onSsidChange(this)">
          <option value="">Select network…</option>
          {wifi_options}
          <option value="__other__">Other (type SSID)…</option>
        </select>
        <div id="custom_ssid_wrap">
          <label>Custom SSID</label>
          <input id="wifi_ssid_custom" name="wifi_ssid_custom" autocomplete="off" placeholder="Hidden / not listed"/>
        </div>
        <div class="row-actions">
          <a class="ghost" href="/rescan">Refresh networks</a>
          <span class="hint" style="margin:0;align-self:center">{wifi_hint}</span>
        </div>
        <label>Wi‑Fi password</label>
        <input name="wifi_password" type="password" required autocomplete="off" placeholder="Wi‑Fi password"/>
        <label>Robot name</label>
        <input name="robot_name" required placeholder="bot-1" autocomplete="off"/>
        <label>Time zone</label>
        <select id="wifi_timezone" name="timezone">
          {timezone_options}
        </select>
        <span class="hint" style="margin:0">Pre-filled from this device — change it if the
          robot lives somewhere else. Schedules and logged times run by this.</span>
        <button class="primary" type="submit">Save &amp; connect</button>
      </form>
      <p class="hint">Connect your phone to this hotspot, then enter site Wi‑Fi and a robot name.</p>
      {message}
    </div>
  </div>
</body>
</html>
"""

STATUS_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width, initial-scale=1"/>
<title>NavPro · Connecting…</title>
<style>{css}</style>
</head>
<body>
  <div class="wrap">
    <div class="brand">
      <div class="mark">NP</div>
      <div><h1>NavPro</h1><p>Connection status</p></div>
    </div>
    <div class="card">
      <div class="status-hero">
        <div id="orb" class="orb busy spin" aria-hidden="true">
          <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2">
            <path d="M12 3v3M12 18v3M3 12h3M18 12h3M5.6 5.6l2.1 2.1M16.3 16.3l2.1 2.1M5.6 18.4l2.1-2.1M16.3 7.7l2.1-2.1"/>
          </svg>
        </div>
        <h2 id="title">Connecting…</h2>
        <p id="subtitle">Leaving setup hotspot and joining your Wi‑Fi.</p>
      </div>
      <ul class="steps">
        <li>
          <div id="d1" class="dot">1</div>
          <div class="step-body"><strong>Leave setup hotspot</strong><span id="s1">Waiting…</span></div>
        </li>
        <li>
          <div id="d2" class="dot">2</div>
          <div class="step-body"><strong>Join Wi‑Fi</strong><span id="s2">Waiting…</span></div>
        </li>
        <li>
          <div id="d3" class="dot">3</div>
          <div class="step-body"><strong>Save robot name</strong><span id="s3">Waiting…</span></div>
        </li>
      </ul>
      <div id="detail" class="detail" style="display:none"></div>
      <div id="actions" style="display:none;margin-top:1rem">
        <a class="ghost" href="/" id="retry">Back to setup</a>
      </div>
    </div>
  </div>
<script>
(function() {{
  var orb = document.getElementById('orb');
  var title = document.getElementById('title');
  var subtitle = document.getElementById('subtitle');
  var detail = document.getElementById('detail');
  var actions = document.getElementById('actions');
  function setStep(n, cls, text) {{
    var d = document.getElementById('d' + n);
    var s = document.getElementById('s' + n);
    d.className = 'dot ' + (cls || '');
    if (cls === 'done') d.textContent = '✓';
    else if (cls === 'fail') d.textContent = '!';
    else d.textContent = String(n);
    s.textContent = text || '';
  }}
  function paint(st) {{
    var phase = st.phase || 'idle';
    var msg = st.message || '';
    if (phase === 'joining_wifi') {{
      orb.className = 'orb busy spin';
      title.textContent = 'Joining Wi‑Fi…';
      subtitle.textContent = 'Your phone may lose this hotspot.';
      setStep(1, 'done', 'Leaving setup AP');
      setStep(2, 'active', 'Connecting to ' + (st.wifi_ssid || 'Wi‑Fi') + '…');
      setStep(3, '', 'Waiting…');
    }} else if (phase === 'saving') {{
      orb.className = 'orb busy spin';
      title.textContent = 'Saving…';
      subtitle.textContent = 'Writing robot name and Wi‑Fi config.';
      setStep(1, 'done', 'Left setup hotspot');
      setStep(2, 'done', 'On ' + (st.wifi_ssid || 'Wi‑Fi'));
      setStep(3, 'active', 'Saving…');
    }} else if (phase === 'success') {{
      orb.className = 'orb ok';
      orb.innerHTML = '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.5"><path d="M5 13l4 4L19 7"/></svg>';
      title.textContent = 'Connected';
      subtitle.textContent = 'Robot “‘ + (st.robot_name || '') + '” is on Wi‑Fi.';
      setStep(1, 'done', 'Left setup hotspot');
      setStep(2, 'done', 'Connected to ' + (st.wifi_ssid || 'Wi‑Fi'));
      setStep(3, 'done', 'Saved');
      detail.style.display = 'block';
      detail.innerHTML = '<strong>Name</strong> ' + (st.robot_name || '') +
        '<br/><strong>Wi‑Fi</strong> ' + (st.wifi_ssid || '');
      actions.style.display = 'none';
    }} else if (phase === 'error') {{
      orb.className = 'orb err';
      orb.innerHTML = '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.5"><path d="M6 6l12 12M18 6L6 18"/></svg>';
      title.textContent = 'Setup failed';
      subtitle.textContent = 'Check the Wi‑Fi password and try again.';
      setStep(1, st.wifi_ok ? 'done' : 'fail', st.wifi_ok ? 'Left setup AP' : 'Could not leave / join');
      setStep(2, st.wifi_ok ? 'done' : 'fail', st.wifi_ok ? ('On ' + (st.wifi_ssid || 'Wi‑Fi')) : 'Wi‑Fi join failed');
      setStep(3, 'fail', 'Not saved');
      detail.style.display = 'block';
      detail.innerHTML = '<strong>Error</strong> ' + (msg || 'Unknown error');
      actions.style.display = 'block';
    }} else {{
      orb.className = 'orb busy spin';
      title.textContent = 'Starting…';
      subtitle.textContent = 'Submitted — starting Wi‑Fi join.';
      setStep(1, 'active', 'Preparing…');
    }}
  }}
  function tick() {{
    fetch('/api/status', {{ cache: 'no-store' }}).then(function(r) {{ return r.json(); }}).then(function(st) {{
      paint(st);
      if (st.phase !== 'success' && st.phase !== 'error') setTimeout(tick, 800);
    }}).catch(function() {{ setTimeout(tick, 1200); }});
  }}
  tick();
}})();
</script>
</body>
</html>
"""


def _run(cmd: list[str], check: bool = False, timeout: float = 60.0) -> subprocess.CompletedProcess[str]:
    try:
        return subprocess.run(cmd, check=check, text=True, capture_output=True, timeout=timeout)
    except FileNotFoundError as exc:
        if check:
            raise
        return subprocess.CompletedProcess(cmd, returncode=127, stdout='', stderr=str(exc))


def _nmcli(*args: str, check: bool = False) -> subprocess.CompletedProcess[str]:
    return _run(['nmcli', *args], check=check)


def _parse_nm_colon_line(line: str) -> list[str]:
    parts: list[str] = []
    buf = ''
    i = 0
    while i < len(line):
        if line[i] == '\\' and i + 1 < len(line):
            buf += line[i + 1]
            i += 2
            continue
        if line[i] == ':':
            parts.append(buf)
            buf = ''
            i += 1
            continue
        buf += line[i]
        i += 1
    parts.append(buf)
    return parts


def setup_ap_active() -> bool:
    """True only when the NavPro setup hotspot connection is actually up."""
    r = _nmcli('-t', '-f', 'NAME,DEVICE,STATE', 'connection', 'show', '--active')
    for line in (r.stdout or '').splitlines():
        parts = line.split(':')
        if len(parts) < 3:
            continue
        name, _device, state = parts[0], parts[1], parts[2]
        if name == CONN_AP and state.lower() in ('activated', 'activating'):
            return True
    return False


def wifi_already_online() -> bool:
    """True if Wi-Fi or Ethernet is connected to a non-setup network with a valid IP."""
    r = _nmcli('-t', '-f', 'DEVICE,TYPE,STATE,CONNECTION', 'device', 'status')
    for line in (r.stdout or '').splitlines():
        parts = line.split(':')
        if len(parts) < 4:
            continue
        device, dtype, state, conn = parts[0], parts[1], parts[2], parts[3]
        if dtype not in ('wifi', 'ethernet'):
            continue
        if state != 'connected' or not conn or conn == CONN_AP:
            continue
        if conn.startswith('NavPro-Setup-'):
            continue
        if dtype == 'ethernet' and device:
            dev_ip = _run(['ip', '-4', '-o', 'addr', 'show', 'dev', device])
            if dev_ip.returncode == 0 and dev_ip.stdout:
                for tok in dev_ip.stdout.split():
                    if '/' in tok:
                        addr = tok.split('/', 1)[0]
                        if addr and not addr.startswith('127.') and not addr.startswith('10.42.0.'):
                            return True
        ip = _run(['hostname', '-I'])
        if ip.returncode == 0 and ip.stdout.strip():
            addrs = [a for a in ip.stdout.strip().split()
                     if a and not a.startswith('127.') and not a.startswith('10.42.0.')]
            if addrs:
                return True
    return False


def mark_display_ready() -> None:
    """Leave OLED/LED setup mode when Wi‑Fi is already up (no hotspot)."""
    name = ''
    try:
        from navpromini_setup.robot_config import load_robot_config
        cfg = load_robot_config()
        if cfg is not None:
            name = cfg.name or ''
    except Exception:  # noqa: BLE001
        pass
    write_display_hint('ready', name)
    # Drop stale setup AP profile so it cannot confuse state later.
    _nmcli('connection', 'down', CONN_AP)
    _nmcli('connection', 'delete', CONN_AP)


def list_saved_wifi() -> list[tuple[str, str]]:
    """Return [(connection_name, ssid), ...] for saved Wi‑Fi profiles (excludes setup AP)."""
    r = _nmcli('-t', '-f', 'NAME,TYPE,UUID', 'connection', 'show')
    out: list[tuple[str, str]] = []
    for line in (r.stdout or '').splitlines():
        parts = line.split(':')
        if len(parts) < 2:
            continue
        name, ctype = parts[0], parts[1]
        if ctype != '802-11-wireless' or name == CONN_AP:
            continue
        ssid_r = _nmcli('-g', '802-11-wireless.ssid',
                        'connection', 'show', name)
        ssid = (ssid_r.stdout or '').strip()
        if not ssid or ssid.startswith('NavPro-Setup-'):
            continue
        # Skip AP-mode profiles
        mode_r = _nmcli('-g', '802-11-wireless.mode',
                        'connection', 'show', name)
        if (mode_r.stdout or '').strip() == 'ap':
            continue
        out.append((name, ssid))
    return out


def scan_wifi_networks(rescan: bool = True) -> list[tuple[str, int]]:
    """Return [(ssid, signal%), ...] sorted by signal, unique SSIDs."""
    args = ['-t', '-f', 'SSID,SIGNAL', 'device',
            'wifi', 'list', 'ifname', AP_IFACE]
    if rescan:
        args.extend(['--rescan', 'yes'])
    r = _nmcli(*args)
    if r.returncode != 0:
        r = _nmcli('-t', '-f', 'SSID,SIGNAL', 'device',
                   'wifi', 'list', 'ifname', AP_IFACE)
    seen: dict[str, int] = {}
    for line in (r.stdout or '').splitlines():
        parts = _parse_nm_colon_line(line)
        if len(parts) < 2:
            continue
        ssid = parts[0].strip()
        if not ssid or ssid.startswith('NavPro-Setup-'):
            continue
        try:
            signal = int(parts[1].strip() or '0')
        except ValueError:
            signal = 0
        if signal > seen.get(ssid, -1):
            seen[ssid] = signal
    return sorted(seen.items(), key=lambda kv: (-kv[1], kv[0].lower()))


def try_connect_saved_nearby() -> bool:
    """If a saved Wi‑Fi SSID is nearby, bring it up. Returns True on success.

    Includes a boot-time grace period: on RPi, NetworkManager may report
    "started" (satisfying network-online.target's basic check) while wlan0
    is still initialising. We poll for up to 15 s before concluding that
    no saved SSID is visible — this eliminates the 1-in-25 race where the
    first scan came back empty only because the radio wasn't ready yet.
    """
    if wifi_already_online():
        print('Wi‑Fi already online — no hotspot needed')
        return True

    _nmcli('device', 'set', AP_IFACE, 'managed', 'yes')
    _nmcli('radio', 'wifi', 'on')
    # Tear down setup AP if somehow active so scan works
    _nmcli('connection', 'down', CONN_AP)

    saved = list_saved_wifi()
    if not saved:
        print('No saved Wi‑Fi profiles')
        return False

    print(f'Saved Wi‑Fi profiles: {[s for _, s in saved]}')

    # --- Boot-time grace loop ---
    # If the radio just came up, the first scan may return an empty list.
    # Retry for up to 15 s (5 × 3 s) before giving up and starting the AP.
    nearby: set[str] = set()
    for attempt in range(5):
        nearby = {ssid for ssid, _ in scan_wifi_networks(rescan=True)}
        print(f'Nearby SSIDs (attempt {attempt + 1}): '
              f'{sorted(nearby)[:20]}{"…" if len(nearby) > 20 else ""}')
        # If we see at least one of our saved SSIDs, stop waiting
        if any(ssid in nearby for _, ssid in saved):
            break
        if attempt < 4:
            print('  No saved SSID visible yet — waiting 3 s for radio to settle…')
            time.sleep(3.0)

    prioritized_saved = [s for s in saved if s[1] in nearby] + [s for s in saved if s[1] not in nearby]
    for conn_name, ssid in prioritized_saved:
        print(f'Trying saved connection {conn_name!r} (SSID {ssid!r})')
        r = _nmcli('connection', 'up', conn_name)
        if r.returncode != 0:
            print(f'  up failed: {r.stderr or r.stdout}')
            continue
        for _ in range(20):
            time.sleep(1.0)
            if wifi_already_online():
                print(f'Connected via saved Wi‑Fi {ssid!r} — no hotspot')
                return True
        print(f'  connected but no IP yet for {ssid!r}')
    print('No saved SSID found nearby (or connect failed)')
    return False


_TIMEZONES = sorted(zoneinfo.available_timezones())


def timezone_options_html() -> str:
    """All IANA zones the OS knows about (stdlib zoneinfo — no subprocess,
    no dependency on tzdata being reachable over a network that isn't
    joined yet). JS on the page pre-selects the browser's own detected
    zone; this list is what makes that selection valid *and* gives anyone
    without working JS (or filling the form by hand, e.g. via curl) a
    manual choice instead of no choice at all."""
    return '\n'.join(
        f'<option value="{html.escape(tz, quote=True)}">{html.escape(tz)}</option>'
        for tz in _TIMEZONES
    )


def wifi_options_html(networks: list[tuple[str, int]]) -> str:
    if not networks:
        return ''
    opts: list[str] = []
    for ssid, signal in networks:
        label = f'{ssid}  ({signal}%)'
        opts.append(
            f'<option value="{html.escape(ssid, quote=True)}">'
            f'{html.escape(label)}</option>'
        )
    return '\n'.join(opts)


def write_display_hint(state: str, line2: str = '', line3: str = '') -> None:
    """Write hint for status_display_node (OLED/LED). Does not talk to ESP itself.

    The display node must be running — it watches this file + /navpro/display_state.
    """
    path = '/run/navpro/display_state'
    try:
        os.makedirs('/run/navpro', exist_ok=True)
        with open(path, 'w', encoding='utf-8') as f:
            f.write(f'{state}\n{line2}\n{line3}\n')
    except OSError:
        pass
    # Ensure the display service that applies OLED/LED is up.
    _run(['systemctl', 'start', 'navpro-display'], check=False)


def start_access_point() -> tuple[str, str, list[tuple[str, int]]]:
    """Start setup AP. Returns (ssid, mac, wifi_list)."""
    mac = primary_mac(AP_IFACE)
    ssid = ap_ssid_from_mac(mac)
    write_display_hint('setup', ssid, AP_PASSWORD)
    for name in (CONN_AP,):
        _nmcli('connection', 'delete', name)
    _nmcli('device', 'set', AP_IFACE, 'managed', 'yes')
    _nmcli('radio', 'wifi', 'on')

    print('Scanning Wi‑Fi networks before AP…')
    networks = scan_wifi_networks(rescan=True)
    print(f'Found {len(networks)} SSIDs')

    r = _nmcli(
        'connection', 'add',
        'type', 'wifi',
        'ifname', AP_IFACE,
        'con-name', CONN_AP,
        'autoconnect', 'no',
        'ssid', ssid,
        'mode', 'ap',
        'wifi-sec.key-mgmt', 'wpa-psk',
        'wifi-sec.psk', AP_PASSWORD,
        'ipv4.method', 'shared',
        'ipv4.addresses', f'{AP_ADDR}/24',
    )
    if r.returncode != 0:
        raise RuntimeError(f'nmcli add AP failed: {r.stderr or r.stdout}')
    r = _nmcli('connection', 'up', CONN_AP)
    if r.returncode != 0:
        raise RuntimeError(f'nmcli up AP failed: {r.stderr or r.stdout}')
    return ssid, mac, networks


def connect_site_wifi(ssid: str, password: str) -> None:
    # 1. Clean up any prior temporary or site connection profiles
    _nmcli('connection', 'delete', CONN_SITE)
    _nmcli('connection', 'delete', ssid)

    # 2. Pre-create the persistent connection profile with autoconnect enabled
    add_args = [
        'connection', 'add',
        'type', 'wifi',
        'ifname', AP_IFACE,
        'con-name', CONN_SITE,
        'ssid', ssid,
        'connection.autoconnect', 'yes',
        'connection.autoconnect-priority', '100',
    ]
    if password:
        add_args.extend([
            'wifi-sec.key-mgmt', 'wpa-psk',
            'wifi-sec.psk', password,
        ])
    else:
        add_args.extend([
            'wifi-sec.key-mgmt', 'none',
        ])
    add_res = _nmcli(*add_args)
    if add_res.returncode != 0:
        sys.stderr.write(f'[provision] nmcli connection add note: {add_res.stderr or add_res.stdout}\n')

    # 3. Bring down setup AP to release wlan interface for client mode
    _nmcli('connection', 'down', CONN_AP)
    time.sleep(1.5)

    # 4. Trigger active Wi-Fi rescan so NetworkManager populates channel BSSIDs
    _nmcli('device', 'wifi', 'rescan', 'ifname', AP_IFACE)
    time.sleep(1.0)

    # 5. Bring up site connection with retries
    connected = False
    last_err = ''
    for attempt in range(5):
        r = _nmcli('connection', 'up', CONN_SITE)
        if r.returncode == 0:
            connected = True
            break
        last_err = r.stderr or r.stdout
        time.sleep(2.0)
        _nmcli('device', 'wifi', 'rescan', 'ifname', AP_IFACE)
        time.sleep(1.0)

    # Fallback to direct 'device wifi connect' if profile activation failed
    if not connected:
        cmd = ['device', 'wifi', 'connect', ssid, 'ifname', AP_IFACE, 'name', CONN_SITE]
        if password:
            cmd.extend(['password', password])
        r2 = _nmcli(*cmd)
        if r2.returncode == 0:
            connected = True
        else:
            last_err = r2.stderr or r2.stdout

    if not connected:
        # Re-enable setup hotspot so user is never stranded
        _nmcli('connection', 'up', CONN_AP)
        raise RuntimeError(f'Wi‑Fi join failed: {last_err}')

    # Disable Wi-Fi power save for lowest latency and zero jitter
    _nmcli('connection', 'modify', CONN_SITE, '802-11-wireless.powersave', '2')
    _run(['iw', 'dev', AP_IFACE, 'set', 'power_save', 'off'], check=False)

    # 6. Verify valid IP assignment on wlan interface via DHCP
    for _ in range(25):
        time.sleep(1.0)
        ip = _get_wlan_ip(AP_IFACE)
        if ip and not ip.startswith('10.42.') and not ip.startswith('127.'):
            return


def _get_wlan_ip(iface: str) -> str:
    r = _run(['ip', '-4', '-o', 'addr', 'show', 'dev', iface], check=False)
    if r.returncode != 0:
        return ''
    for line in (r.stdout or '').splitlines():
        parts = line.split()
        if 'inet' in parts:
            idx = parts.index('inet')
            if idx + 1 < len(parts):
                return parts[idx + 1].split('/', 1)[0]
    return ''


def apply_country_code(cc: str) -> None:
    """Sets the Wi-Fi regulatory domain (country code, e.g. 'IN', 'US', 'GB').

    Essential for Linux Wi-Fi to enable the correct channels and power limits
    for the deployment region.
    """
    if not cc:
        return
    cc = cc.strip().upper()
    if len(cc) != 2 or not cc.isalpha():
        sys.stderr.write(f'[provision] invalid country code {cc!r} — skipping\n')
        return

    sys.stderr.write(f'[provision] applying Wi-Fi country code {cc!r}\n')
    # 1. Apply via iw directly (if available)
    if shutil.which('iw'):
        try:
            _run(['iw', 'reg', 'set', cc], check=False)
        except Exception as exc:
            sys.stderr.write(f'[provision] iw reg set failed: {exc}\n')

    # 2. Apply via raspi-config nonint if available (Raspberry Pi OS)
    if shutil.which('raspi-config'):
        try:
            _run(['raspi-config', 'nonint', 'do_wifi_country', cc], check=False)
        except Exception as exc:
            sys.stderr.write(f'[provision] raspi-config failed: {exc}\n')
    else:
        sys.stderr.write('[provision] raspi-config not found — skipping regulatory country setting\n')

    # 3. Update /etc/default/crda if present
    crda_path = Path('/etc/default/crda')
    if crda_path.exists():
        try:
            content = crda_path.read_text(encoding='utf-8')
            lines = []
            replaced = False
            for line in content.splitlines():
                if line.startswith('REGDOMAIN='):
                    lines.append(f'REGDOMAIN={cc}')
                    replaced = True
                else:
                    lines.append(line)
            if not replaced:
                lines.append(f'REGDOMAIN={cc}')
            crda_path.write_text('\n'.join(lines) + '\n', encoding='utf-8')
        except OSError as exc:
            sys.stderr.write(f'[provision] failed to update /etc/default/crda: {exc}\n')


def apply_timezone(tz: str) -> None:
    """Sets the system timezone via timedatectl — root already (this whole
    portal runs as root, see navpro-provision.service), so no privilege
    escalation needed here specifically. Purely local; unlike Wi‑Fi joining
    this never needs network access, so it's applied immediately rather
    than gated on the Wi‑Fi join succeeding — a robot that fails to join
    Wi‑Fi at least ends up with the right clock for whenever it does.

    Deliberately non-fatal: an unrecognised or unsupported zone logs and
    moves on rather than aborting setup — Wi‑Fi + a robot name are the
    load-bearing fields, timezone is a real but secondary one.
    """
    if not tz:
        return
    if tz not in _TIMEZONES:
        sys.stderr.write(f'[provision] unknown timezone {tz!r} — leaving as-is\n')
        return
    r = _run(['timedatectl', 'set-timezone', tz], check=False)
    if r.returncode != 0:
        sys.stderr.write(f'[provision] set-timezone {tz!r} failed: {r.stderr or r.stdout}\n')


def maybe_restart_robot_units(*, force_restart: bool = True) -> None:
    """Stop provisioning portal and (re)start robot services cleanly.

    Stopping ``navpro-provision`` synchronously from inside its own cgroup
    kills ``provision_portal`` and its child ``systemctl`` processes via
    SIGKILL before downstream services can restart, leaving ROS nodes bound
    to the torn-down setup hotspot IP (10.42.0.1). Launching the restart via
    a detached ``systemd-run`` transient unit executes outside this unit's
    cgroup so port 80 is released cleanly and every ROS/SDK/wrapper process
    re-initializes against the new Wi-Fi IP.
    """
    if force_restart:
        script = (
            'sleep 2; '
            'systemctl stop navpro-provision || true; '
            'systemctl restart navpro-robot navpro-display '
            'navpro-mission-planner navpro-sdk reeman-wrapper || true'
        )
    else:
        script = (
            'systemctl stop navpro-provision || true; '
            'systemctl start navpro-robot navpro-display '
            'navpro-mission-planner navpro-sdk reeman-wrapper || true'
        )
    res = _run(
        [
            'systemd-run',
            '--no-block',
            '--collect',
            f'--unit=navpro-post-provision-{os.getpid()}',
            '--description=NavPro post-provisioning service restart',
            '/bin/bash',
            '-c',
            script,
        ],
        check=False,
    )
    if res.returncode != 0:
        verb = 'restart' if force_restart else 'start'
        for unit in (
            'navpro-robot',
            'navpro-display',
            'navpro-mission-planner',
            'navpro-sdk',
        ):
            _run(['systemctl', verb, '--no-block', unit], check=False)
        _run(['systemctl', 'stop', '--no-block', 'navpro-provision'], check=False)
        _run(['systemctl', verb, '--no-block', 'reeman-wrapper'], check=False)


class PortalState:
    def __init__(
        self,
        serial: str,
        ap_ssid: str,
        mac: str,
        networks: list[tuple[str, int]] | None = None,
    ) -> None:
        self.serial = serial
        self.ap_ssid = ap_ssid
        self.mac = mac
        self.networks = list(networks or [])
        self.message = ''
        self.busy = False
        self.done = False
        self.phase = 'idle'
        self.wifi_ssid = ''
        self.robot_name = ''
        self.wifi_ok = False
        self.error = ''
        self.lock = threading.Lock()

    def status_dict(self) -> dict[str, Any]:
        with self.lock:
            return {
                'phase': self.phase,
                'message': self.error or self.message,
                'wifi_ssid': self.wifi_ssid,
                'robot_name': self.robot_name,
                'wifi_ok': self.wifi_ok,
                'busy': self.busy,
                'done': self.done,
                'networks': [
                    {'ssid': s, 'signal': sig} for s, sig in self.networks
                ],
            }

    def set_phase(self, phase: str, **kwargs: Any) -> None:
        with self.lock:
            self.phase = phase
            for k, v in kwargs.items():
                if hasattr(self, k):
                    setattr(self, k, v)


def make_handler(state: PortalState):  # noqa: ANN201
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *args) -> None:  # noqa: ANN002
            sys.stderr.write(
                f'[provision] {self.address_string()} {fmt % args}\n')

        def _send_html(self, code: int, body: str) -> None:
            data = body.encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def _send_json(self, code: int, payload: dict[str, Any]) -> None:
            data = json.dumps(payload).encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def _redirect(self, location: str) -> None:
            self.send_response(302)
            self.send_header('Location', location)
            self.end_headers()

        def _render_form(self, flash: str = '') -> None:
            hint = (
                f'{len(state.networks)} found'
                if state.networks
                else 'none cached — Refresh or Other'
            )
            msg = flash or state.message
            page = FORM_HTML.format(
                css=SHELL_CSS,
                ap_ssid=html.escape(state.ap_ssid),
                ap_password=html.escape(AP_PASSWORD),
                mac=html.escape(state.mac or '—'),
                serial=html.escape(state.serial or '—'),
                wifi_options=wifi_options_html(state.networks),
                wifi_hint=hint,
                timezone_options=timezone_options_html(),
                message=msg,
            )
            self._send_html(200, page)

        def _render_status(self) -> None:
            self._send_html(200, STATUS_HTML.format(css=SHELL_CSS))

        def _proxy_reeman(self) -> bool:
            path = self.path
            if not path.startswith('/reeman/'):
                return False
            import urllib.error
            import urllib.request
            url = f'http://127.0.0.1:8080{path}'
            headers = {
                k: v for k, v in self.headers.items()
                if k.lower() not in ('host', 'content-length')
            }
            data = None
            if self.command == 'POST':
                length = int(self.headers.get('Content-Length', '0') or 0)
                if length > 0:
                    data = self.rfile.read(length)
            req = urllib.request.Request(url, data=data, headers=headers, method=self.command)
            try:
                with urllib.request.urlopen(req, timeout=5.0) as resp:
                    resp_data = resp.read()
                    self.send_response(resp.status)
                    for k, v in resp.getheaders():
                        if k.lower() not in ('transfer-encoding', 'content-length'):
                            self.send_header(k, v)
                    self.send_header('Content-Length', str(len(resp_data)))
                    self.end_headers()
                    self.wfile.write(resp_data)
                    return True
            except urllib.error.HTTPError as exc:
                resp_data = exc.read()
                self.send_response(exc.code)
                for k, v in exc.headers.items():
                    if k.lower() not in ('transfer-encoding', 'content-length'):
                        self.send_header(k, v)
                self.send_header('Content-Length', str(len(resp_data)))
                self.end_headers()
                self.wfile.write(resp_data)
                return True
            except Exception as exc:
                self._send_json(502, {'error': f'Reeman wrapper unavailable: {exc}'})
                return True

        def do_GET(self) -> None:  # noqa: N802
            if self._proxy_reeman():
                return
            path = self.path.split('?', 1)[0]
            if path in (
                '/generate_204', '/hotspot-detect.html', '/ncsi.txt',
                '/connecttest.txt', '/success.txt', '/canonical.html',
            ):
                self._redirect('/')
                return
            if path == '/api/status':
                self._send_json(200, state.status_dict())
                return
            if path in ('/api/networks', '/api/wifi_list'):
                self._send_json(200, {
                    'networks': [
                        {'ssid': s, 'signal': sig} for s, sig in state.networks
                    ]
                })
                return
            if path == '/status':
                self._render_status()
                return
            if path == '/rescan':
                try:
                    found = scan_wifi_networks(rescan=True)
                    if found:
                        state.networks = found
                        flash = f'<div class="flash ok">Refreshed — {len(found)} networks.</div>'
                    else:
                        flash = (
                            '<div class="flash err">Rescan empty (normal while AP is on). '
                            'Use the boot list or Other.</div>'
                        )
                except Exception as exc:  # noqa: BLE001
                    flash = f'<div class="flash err">Rescan failed: {html.escape(str(exc))}</div>'
                self._render_form(flash)
                return
            if state.phase not in ('idle', 'error') and path == '/':
                self._redirect('/status')
                return
            self._render_form()

        def do_POST(self) -> None:  # noqa: N802
            if self._proxy_reeman():
                return
            path = self.path.split('?', 1)[0]
            if path not in ('/save', '/'):
                self._send_html(404, '<h1>Not found</h1>')
                return
            length = int(self.headers.get('Content-Length', '0') or 0)
            raw = self.rfile.read(length).decode('utf-8', errors='replace')
            form = {k: (v[0] if v else '')
                    for k, v in parse_qs(raw, keep_blank_values=True).items()}

            if state.busy:
                self._redirect('/status')
                return

            wifi_ssid = form.get('wifi_ssid', '').strip(
            ) or form.get('wifi_ssid_custom', '').strip()
            wifi_password = form.get('wifi_password', '')
            robot_name = form.get('robot_name', '').strip()
            timezone = form.get('timezone', '').strip()
            country_code = form.get('country_code', '').strip().upper()
            if not wifi_ssid or not robot_name:
                self._render_form(
                    '<div class="flash err">Wi‑Fi network name and robot name are required.</div>'
                )
                return

            state.busy = True
            state.set_phase(
                'submitted',
                wifi_ssid=wifi_ssid,
                robot_name=robot_name,
                error='',
                wifi_ok=False,
                done=False,
            )
            self._redirect('/status')

            def worker() -> None:
                try:
                    try:
                        if country_code:
                            apply_country_code(country_code)
                    except Exception as exc:
                        sys.stderr.write(f'[provision] apply_country_code ignored: {exc}\n')
                    try:
                        apply_timezone(timezone)
                    except Exception as exc:
                        sys.stderr.write(f'[provision] apply_timezone ignored: {exc}\n')
                    state.set_phase('joining_wifi')
                    write_display_hint('joining', robot_name)
                    connect_site_wifi(wifi_ssid, wifi_password)
                    state.set_phase('saving', wifi_ok=True)
                    cfg = RobotConfig(
                        name=robot_name,
                        serial=state.serial,
                        wifi_ssid=wifi_ssid,
                        timezone=timezone,
                        country_code=country_code,
                    )
                    save_robot_config(cfg)
                    write_display_hint('ready', cfg.name)
                    state.set_phase(
                        'success',
                        robot_name=cfg.name,
                        done=True,
                        error='',
                    )
                    maybe_restart_robot_units(force_restart=True)
                except Exception as exc:  # noqa: BLE001
                    write_display_hint('error', robot_name)
                    state.set_phase('error', error=str(exc), done=False)
                finally:
                    state.busy = False

            threading.Thread(target=worker, daemon=True).start()

    return Handler


def ensure_eth_direct_profile() -> None:
    """Ensure eth0 falls back to 10.42.1.1/24 (shared DHCP) when no router DHCP answers."""
    try:
        conf_dir = Path('/etc/NetworkManager/dnsmasq-shared.d')
        conf_file = conf_dir / 'navpro-eth-direct.conf'
        desired = 'dhcp-option=interface:eth0,3\ndhcp-option=interface:eth0,6\n'
        if conf_dir.is_dir() and (not conf_file.is_file() or conf_file.read_text(encoding='utf-8') != desired):
            conf_file.write_text(desired, encoding='utf-8')
    except OSError:
        pass

    try:
        r = _nmcli('-t', '-f', 'NAME', 'connection', 'show')
        names = {line.strip() for line in (r.stdout or '').splitlines() if line.strip()}
        if 'Wired connection 1' in names:
            _nmcli(
                'connection', 'modify', 'Wired connection 1',
                'connection.autoconnect-priority', '10',
                'ipv4.dhcp-timeout', '5',
                'ipv4.may-fail', 'no',
                'connection.autoconnect-retries', '1',
            )
        if 'navpro-eth-direct' not in names:
            _nmcli(
                'connection', 'add', 'type', 'ethernet',
                'ifname', 'eth0',
                'con-name', 'navpro-eth-direct',
                'ipv4.method', 'shared',
                'ipv4.addresses', '10.42.1.1/24',
                'ipv6.method', 'disabled',
                'connection.autoconnect', 'yes',
                'connection.autoconnect-priority', '5',
                'connection.autoconnect-retries', '0',
            )
    except Exception:  # noqa: BLE001
        pass


def main(argv: Optional[list[str]] = None) -> int:
    _ = argv
    serial = read_cpu_serial()
    print(f'NavPro Wi‑Fi setup starting (serial={serial})')
    ensure_eth_direct_profile()

    # Only rule: skip hotspot if saved Wi‑Fi is online or a saved SSID is nearby.
    already_online = wifi_already_online()
    try:
        if try_connect_saved_nearby():
            print('Skipping hotspot — network already available.')
            try:
                _nmcli('connection', 'down', CONN_AP)
            except Exception:  # noqa: BLE001
                pass
            mark_display_ready()
            # If Wi-Fi only came online just now, restart ROS/SDK services so
            # DDS binds to the new IP; otherwise just ensure units are up.
            maybe_restart_robot_units(force_restart=not already_online)
            return 0
    except Exception as exc:  # noqa: BLE001
        print(
            f'Saved-Wi‑Fi check failed ({exc}); continuing to hotspot', file=sys.stderr)

    try:
        ap_ssid, mac, networks = start_access_point()
    except Exception as exc:  # noqa: BLE001
        print(f'Failed to start AP: {exc}', file=sys.stderr)
        # Do not leave OLED stuck in setup if AP never came up.
        if wifi_already_online():
            mark_display_ready()
        else:
            write_display_hint('error', 'WiFi setup failed')
        return 1
    print(
        f'AP up: {ap_ssid}  password={AP_PASSWORD}  mac={mac}  '
        f'portal=http://{AP_ADDR}/  ssids={len(networks)}'
    )

    state = PortalState(serial=serial, ap_ssid=ap_ssid,
                        mac=mac, networks=networks)
    handler = make_handler(state)
    port = int(os.environ.get('NAVPRO_PROVISION_PORT', '80'))
    server = HTTPServer(('0.0.0.0', port), handler)
    stop_watch = threading.Event()

    def _watch_online() -> None:
        while not stop_watch.wait(2.0):
            if state.busy:
                continue
            if wifi_already_online():
                print('Network online (wired/Wi-Fi) — leaving setup hotspot.')
                try:
                    _nmcli('connection', 'down', CONN_AP)
                except Exception:  # noqa: BLE001
                    pass
                mark_display_ready()
                maybe_restart_robot_units(force_restart=False)
                server.shutdown()
                return

    threading.Thread(target=_watch_online, daemon=True).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print('provision portal stopped')
    finally:
        stop_watch.set()
        server.server_close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
