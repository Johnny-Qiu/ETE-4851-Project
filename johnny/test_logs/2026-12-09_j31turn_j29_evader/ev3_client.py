"""Drive the dashboard Event 3 card from the Pi: Start, hold the lease, relay GO/STOP from ~/logs/ev3_cmd."""
import json, os, re, sys, time, urllib.request
from pathlib import Path
LOG = Path.home() / 'logs'; CMD = LOG / 'ev3_cmd'
tok = re.search(r'#token=(\S+)', (LOG / 'dashboard.log').read_text()).group(1)
H = {'Host': '127.0.0.1:8006', 'Origin': 'http://127.0.0.1:8006', 'X-Sensor-Token': tok, 'Content-Type': 'application/json'}
def req(path, body=None):
    r = urllib.request.Request('http://127.0.0.1:8006' + path, data=json.dumps(body).encode() if body else None, headers=H)
    try:
        with urllib.request.urlopen(r, timeout=5) as f: return json.loads(f.read())
    except urllib.error.HTTPError as e: return json.loads(e.read() or b'{}')
def say(*a): print(time.strftime('%H:%M:%S'), *a, flush=True)
settings = json.loads(sys.argv[1])
try: CMD.unlink()
except OSError: pass
r = req('/event', {'action': 'start', 'event': 'event3', 'settings': settings})
say('START ->', r.get('error') or r.get('message'))
if r.get('error'): sys.exit(1)
prev, started = [], False
while True:
    s = req('/state'); ev = s.get('event') or {}
    cur = ev.get('lines', [])
    k = min(len(prev), len(cur))
    while k and prev[len(prev) - k:] != cur[:k]: k -= 1
    for line in cur[k:]: say('|', line)
    prev = cur
    if ev.get('phase') != 'idle': started = True
    elif started:
        say('PHASE idle:', ev.get('message')); break
    if CMD.exists():
        c = CMD.read_text().strip(); CMD.unlink()
        r = req('/event', {'action': c} if c == 'go' else {'action': 'stop', 'reason': 'Stop (Claude)'})
        say(c.upper(), '->', r.get('error') or r.get('message'))
    time.sleep(0.5)
