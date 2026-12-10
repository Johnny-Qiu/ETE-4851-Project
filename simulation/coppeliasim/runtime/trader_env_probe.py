"""Harness proof that TRADER_* settings reach the Trader inside E4N (2026-12-10, James Thursday row).

trader.py reads TRADER_EXIT_BY / TRADER_BLOCKED_CLOSE / ... from os.environ when TradingPost is built in the
event_runner process (events.launch.py), and logs neither. This reads the environment of the live event_runner
process from /proc, so result.json records what the Trader actually saw. Harness only; no Trader change.
"""
import os
from pathlib import Path


def trader_env(proc_root='/proc', executable='event_runner', prefix='TRADER_'):
    """{'pids': [...], 'env': {pid: {TRADER_*: value}}, 'harness': {TRADER_*: value}} for processes running `executable`."""
    found = {}
    for d in Path(proc_root).iterdir():
        if not d.name.isdigit():
            continue
        try:
            argv = (d / 'cmdline').read_bytes().split(b'\0')
            if not any(Path(a.decode(errors='replace')).name == executable for a in argv if a):
                continue
            env = dict(item.decode(errors='replace').split('=', 1) for item in (d / 'environ').read_bytes().split(b'\0') if b'=' in item)
        except OSError:
            continue
        found[int(d.name)] = {k: v for k, v in env.items() if k.startswith(prefix)}
    return dict(pids=sorted(found), env={str(p): found[p] for p in sorted(found)},
                harness={k: v for k, v in os.environ.items() if k.startswith(prefix)})
