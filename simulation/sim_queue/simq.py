"""simq: one shared queue for CoppeliaSim / WSL ROS runs on the desktop, so jobs never overlap.

Everyone (Codex, the Claude sessions, Johnny) submits a job; one runner process runs them one at a time, fairly
(the owner served least recently goes next; --priority jumps the line), with a timeout and a clean kill.

    python simq.py submit --owner codex --name c2_hunter_s1 --wsl "bash simulation/coppeliasim/runtime/x.sh"
    python simq.py submit --owner claude --name smoke --no-sim --wsl "source /opt/agv-lyrical/environment.bash && ..."
    python simq.py submit --owner codex --name race --win "C:/.../python.exe simulation/coppeliasim/runtime/race_native.py ..."
    python simq.py status            # runner alive?, running job, pending in pick order, last results
    python simq.py wait <id>         # block until done; prints result + log tail; exit code = the job's
    python simq.py log <id> [-n 80]
    python simq.py cancel <id>
    python simq.py run               # the runner (start it once; see README.md)

Job commands run from the repo root (WSL: /mnt/c/Users/johnn/Projects/ETE-4851-Project), with SIMQ_JOB=<id> in the
environment. Source your own ROS setup inside --wsl commands. A WSL job is killed by that variable (every process that
inherited it, nothing else); a Windows job by its process tree.

Before a --sim job (the default) the runner makes sure CoppeliaSim answers on port 23010 and is stopped, and that
native_pacer.py runs; it starts them if not. It waits (does not start a job) while ROS processes it did not start are
running in WSL, or while the simulator runs outside a job: someone is using it by hand.
Stdlib only for submit/status/wait; the runner needs coppeliasim_zmqremoteapi_client (Codex's agv-python has it).

Two lanes (2026-12-08, the desktop has 16 GB shared by CoppeliaSim, WSL, Codex and three Claude sessions):
  heavy (default): CoppeliaSim and WSL ROS jobs, one at a time, as before.
  light (--light): jobs that use neither the simulator nor ROS (match2d benches, big pytest runs, log crunching).
         Up to LIGHT_MAX run at once, next to the heavy job.
Memory gates: a heavy job starts only with >= HEAVY_MIN_FREE_MB free, a light job only with >= LIGHT_MIN_FREE_MB
free. While a heavy job waits for memory, no new light job starts, so the simulator line is never starved.
The runner reloads itself (new code) when this file changes and no job is running.
"""
import argparse
import json
import os
import re
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

WIN = os.name == 'nt'
REPO = Path(__file__).resolve().parents[2]
QDIR = Path(os.environ.get('SIMQ_DIR') or ('C:/Users/johnn/Projects/_scratch/sim_queue' if WIN
                                           else '/mnt/c/Users/johnn/Projects/_scratch/sim_queue'))
DISTRO = 'AGV-Lyrical'
PORT = 23010
SIM_EXE = r'C:\Program Files\CoppeliaRobotics\CoppeliaSimEdu\coppeliaSim.exe'
SIM_ARGS = ['-h', f'-GzmqRemoteApi.rpcPort={PORT}', '-GwsRemoteApi.port=23060']
AGV_PY = r'C:\Users\johnn\.codex\tools\agv-python\python.exe'
PACER = REPO / 'simulation/coppeliasim/runtime/native_pacer.py'
DIRS = ('pending', 'running', 'done', 'logs', 'jobs')
LIGHT_MAX = int(os.environ.get('SIMQ_LIGHT_MAX', 2))
HEAVY_MIN_FREE_MB = int(os.environ.get('SIMQ_HEAVY_MIN_FREE_MB', 2500))
LIGHT_MIN_FREE_MB = int(os.environ.get('SIMQ_LIGHT_MIN_FREE_MB', 2500))


def free_mb():
    """Available physical memory in MB (Windows: GlobalMemoryStatusEx; Linux: MemAvailable)."""
    if not WIN:
        return int(Path('/proc/meminfo').read_text().split('MemAvailable:')[1].split()[0]) // 1024
    import ctypes

    class MEM(ctypes.Structure):
        _fields_ = [('dwLength', ctypes.c_ulong), ('dwMemoryLoad', ctypes.c_ulong)] + \
                   [(n, ctypes.c_ulonglong) for n in ('total', 'avail', 'tpage', 'apage', 'tvirt', 'avirt', 'aext')]
    m = MEM()
    m.dwLength = ctypes.sizeof(MEM)
    ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(m))
    return m.avail // 2 ** 20


def lane(j):
    return j.get('lane', 'heavy')


def now():
    return time.strftime('%Y-%m-%d %H:%M:%S')


def wsl_path(p):
    p = str(p).replace('\\', '/')
    m = re.match(r'^([A-Za-z]):/(.*)$', p)
    return f'/mnt/{m.group(1).lower()}/{m.group(2)}' if m else p


def load(p):
    return json.loads(Path(p).read_text(encoding='utf-8'))


def save(p, data):
    tmp = Path(str(p) + '.tmp')
    tmp.write_text(json.dumps(data, indent=1), encoding='utf-8')
    # Windows denies the rename while another process (a `simq status` reader, antivirus) has the target open
    # (2026-12-08 17:59: WinError 5 on runner.json killed the runner mid-batch). Retry for ~5 s, then give up on this
    # write only: a missed heartbeat is harmless, a dead runner is not.
    for attempt in range(50):
        try:
            os.replace(tmp, p)
            return
        except PermissionError:
            time.sleep(0.1)
    print(f'{now()} save: {p} still locked after 5 s, write skipped', file=sys.stderr)


def setup():
    for d in DIRS:
        (QDIR / d).mkdir(parents=True, exist_ok=True)


def jobs(state):
    return sorted((load(p) for p in (QDIR / state).glob('*.json')), key=lambda j: j['submitted_s'])


def find(job_id):
    for state in ('running', 'pending', 'done'):
        p = QDIR / state / f'{job_id}.json'
        if p.exists():
            return state, load(p)
    return None, None


# ---------------------------------------------------------------- client side

def cmd_submit(a):
    setup()
    if bool(a.wsl) == bool(a.win):
        sys.exit('give exactly one of --wsl CMD or --win CMD')
    name = re.sub(r'[^A-Za-z0-9_.-]+', '_', a.name)[:60]
    owner = re.sub(r'[^A-Za-z0-9_.-]+', '_', a.owner)[:30]
    base = f"{time.strftime('%m%d-%H%M%S')}-{owner}-{name}"
    job_id, n = base, 1
    while any((QDIR / s / f'{job_id}.json').exists() for s in ('pending', 'running', 'done')):
        n += 1
        job_id = f'{base}-{n}'
    job = dict(id=job_id, owner=owner, name=name, kind='wsl' if a.wsl else 'win', cmd=a.wsl or a.win,
               timeout_s=a.timeout, needs_sim=not (a.no_sim or a.light), priority=a.priority, note=a.note,
               lane='light' if a.light else 'heavy',
               submitted=now(), submitted_s=time.time())
    save(QDIR / 'pending' / f'{job_id}.json', job)
    print(job_id)


def runner_info():
    p = QDIR / 'runner.json'
    if not p.exists():
        return None, 'runner never started'
    r = load(p)
    age = time.time() - r['beat_s']
    return r, (f"runner pid {r['pid']} alive, {r['state']}" if age < 90 else f'runner DEAD? last beat {age:.0f} s ago')


def cmd_status(a):
    setup()
    _, msg = runner_info()
    print(f'{msg}  (free RAM {free_mb()} MB; heavy starts >= {HEAVY_MIN_FREE_MB}, light >= {LIGHT_MIN_FREE_MB}, '
          f'light max {LIGHT_MAX})')
    for j in jobs('running'):
        print(f"RUNNING  {lane(j):5}  {j['id']}  {time.time() - j['started_s']:.0f} s / {j['timeout_s']} s")
    pend = order(jobs('pending'), jobs('done'))
    print(f'PENDING  {len(pend)}')
    for j in pend:
        print(f"  {lane(j):5}  {j['id']}  {'sim' if j['needs_sim'] else 'no-sim'} {j['kind']} prio {j['priority']}")
    done = sorted(jobs('done'), key=lambda j: j.get('ended_s', 0))[-a.n:]
    print(f'LAST {len(done)} DONE')
    for j in done:
        print(f"  {j['id']}  {j['result']} rc={j.get('rc')}  {j.get('ended', '')}  {j.get('wall_s', 0):.0f} s")


def cmd_wait(a):
    t0 = time.time()
    while True:
        state, j = find(a.id)
        if state is None:
            sys.exit(f'no job {a.id}')
        if state == 'done':
            print(json.dumps({k: j[k] for k in ('id', 'result', 'rc', 'wall_s', 'ended') if k in j}))
            log = QDIR / 'logs' / f'{a.id}.log'
            if log.exists():
                print(''.join(log.read_text(encoding='utf-8', errors='replace').splitlines(True)[-a.n:]))
            sys.exit(j.get('rc') if isinstance(j.get('rc'), int) and j['result'] == 'finished' else 1)
        if a.timeout and time.time() - t0 > a.timeout:
            sys.exit(f'still {state} after {a.timeout} s')
        time.sleep(5)


def cmd_log(a):
    log = QDIR / 'logs' / f'{a.id}.log'
    print(''.join(log.read_text(encoding='utf-8', errors='replace').splitlines(True)[-a.n:]) if log.exists() else 'no log yet')


def cmd_cancel(a):
    state, j = find(a.id)
    if state == 'pending':
        j.update(result='cancelled', ended=now(), ended_s=time.time(), wall_s=0)
        save(QDIR / 'done' / f'{a.id}.json', j)
        (QDIR / 'pending' / f'{a.id}.json').unlink()
        print('cancelled')
    elif state == 'running':
        (QDIR / 'jobs' / a.id).mkdir(parents=True, exist_ok=True)
        (QDIR / 'jobs' / a.id / 'CANCEL').write_text(now())
        print('cancel requested; the runner kills it within a few seconds')
    else:
        print(f'job is {state}')


def order(pending, done):
    """Higher priority first; then the owner served least recently; then the oldest job."""
    served = {}
    for j in done:
        served[j['owner']] = max(served.get(j['owner'], 0), j.get('started_s', 0))
    return sorted(pending, key=lambda j: (-j['priority'], served.get(j['owner'], 0), j['submitted_s']))


# ---------------------------------------------------------------- runner side

def wsl_run(script, timeout=120):
    """Run a bash script (text) in the distro; returns stdout."""
    tmp = QDIR / 'jobs' / f'_tmp_{os.getpid()}.sh'
    tmp.write_bytes(script.replace('\r\n', '\n').encode())
    try:
        r = subprocess.run(['wsl.exe', '-d', DISTRO, '--', 'bash', wsl_path(tmp)], capture_output=True, timeout=timeout)
        return r.stdout.decode(errors='replace')
    finally:
        tmp.unlink(missing_ok=True)


EXTERNAL_SH = r'''
for p in /proc/[0-9]*; do
  [ -r $p/cmdline ] || continue
  cmd=$(tr '\0' ' ' < $p/cmdline 2>/dev/null)
  # judge by the program + script only (argv 0-2): python -c helpers carry repo paths in their code string
  head=$(tr '\0' '\n' < $p/cmdline 2>/dev/null | head -3 | tr '\n' ' ')
  case "$head" in ""|*" -c "*|*_ros2_daemon*|*ros2-daemon*) continue;; esac
  case "$head" in *ros2*|*/opt/ros/*|*/opt/agv-lyrical*|*robot_navigation*|*robot_perception*|*event_match*|*acceptance.py*|*race_match*|*race_native*|*benchmark.py*|*event3_friday*)
    tr '\0' '\n' < $p/environ 2>/dev/null | grep -q '^SIMQ_JOB=' || echo "${p#/proc/} $cmd";;
  esac
done
'''


def external_wsl():
    try:
        return [l for l in wsl_run(EXTERNAL_SH).splitlines() if l.strip()]
    except Exception as e:  # WSL not answering: treat as busy, retry later
        return [f'wsl check failed: {e}']


def kill_wsl_job(job_id):
    wsl_run(f'''
pids() {{ for p in /proc/[0-9]*; do tr '\\0' '\\n' < $p/environ 2>/dev/null | grep -qx 'SIMQ_JOB={job_id}' && echo ${{p#/proc/}}; done; }}
P=$(pids); [ -n "$P" ] && kill -TERM $P 2>/dev/null; sleep 5
P=$(pids); [ -n "$P" ] && kill -KILL $P 2>/dev/null; true
''')


def win_procs(pattern):
    r = subprocess.run(['powershell', '-NoProfile', '-Command',
                        f"Get-CimInstance Win32_Process | Where-Object {{ $_.CommandLine -like '*{pattern}*' }} | "
                        "Select-Object -ExpandProperty ProcessId"], capture_output=True, text=True)
    return [int(x) for x in r.stdout.split() if x.isdigit()]


def port_open():
    try:
        with socket.create_connection(('127.0.0.1', PORT), timeout=3):
            return True
    except OSError:
        return False


def sim_client():
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient
    c = RemoteAPIClient(host='127.0.0.1', port=PORT)
    c.timeout = 15
    return c.require('sim')


def ensure_sim(log):
    """CoppeliaSim up on PORT and stopped, native pacer running. Returns '' or an error."""
    if not port_open():
        log(f'starting CoppeliaSim on {PORT}')
        subprocess.Popen([SIM_EXE, *SIM_ARGS], creationflags=0x00000008 | 0x00000200,  # detached, new group
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        for _ in range(90):
            time.sleep(2)
            if port_open():
                break
        else:
            return 'CoppeliaSim did not open its port in 180 s'
        time.sleep(5)
    try:
        s = sim_client()
        if s.getSimulationState() != s.simulation_stopped:
            log('simulation was running between jobs: stopping it')
            s.stopSimulation()
            for _ in range(60):
                time.sleep(.5)
                if s.getSimulationState() == s.simulation_stopped:
                    break
    except Exception as e:
        return f'simulator not answering: {e}'
    if not win_procs('native_pacer.py'):
        log('starting native_pacer.py')
        out = open(QDIR / 'pacer.log', 'a')
        subprocess.Popen([AGV_PY, str(PACER), '--port', str(PORT)], cwd=str(REPO), stdout=out, stderr=subprocess.STDOUT,
                         creationflags=0x00000008 | 0x00000200)
        time.sleep(3)
    return ''


def sim_running_outside():
    if not port_open():
        return False
    try:
        s = sim_client()
        return s.getSimulationState() != s.simulation_stopped
    except Exception:
        return False


def run_job(j, log):
    jdir = QDIR / 'jobs' / j['id']
    jdir.mkdir(parents=True, exist_ok=True)
    logf = open(QDIR / 'logs' / f"{j['id']}.log", 'ab')
    logf.write(f"# {now()} simq job {j['id']} ({j['kind']}, timeout {j['timeout_s']} s)\n# {j['cmd']}\n".encode())
    logf.flush()
    t0 = time.time()
    if j['kind'] == 'wsl':
        (jdir / 'cmd.sh').write_bytes((j['cmd'] + '\n').encode())
        (jdir / 'wrap.sh').write_bytes((f"export SIMQ_JOB={j['id']}\ncd {wsl_path(REPO)}\n"
                                        f"exec bash {wsl_path(jdir / 'cmd.sh')}\n").encode())
        proc = subprocess.Popen(['wsl.exe', '-d', DISTRO, '--', 'bash', wsl_path(jdir / 'wrap.sh')],
                                stdout=logf, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
    else:
        proc = subprocess.Popen(j['cmd'], shell=True, cwd=str(REPO), stdout=logf, stderr=subprocess.STDOUT,
                                stdin=subprocess.DEVNULL, env=dict(os.environ, SIMQ_JOB=j['id']),
                                creationflags=0x00000200)
    result = 'finished'
    while proc.poll() is None:
        time.sleep(2)
        if time.time() - t0 > j['timeout_s']:
            result = 'timeout'
        elif (jdir / 'CANCEL').exists():
            result = 'cancelled'
        else:
            continue
        log(f"{result}: killing {j['id']}")
        break
    if j['kind'] == 'wsl':
        kill_wsl_job(j['id'])          # also catches children that outlived the job's own shell
    if proc.poll() is None:
        subprocess.run(['taskkill', '/T', '/F', '/PID', str(proc.pid)], capture_output=True)
        try:
            proc.wait(20)
        except subprocess.TimeoutExpired:
            pass
    rc = proc.poll()
    logf.write(f"\n# {now()} simq: {result}, rc={rc}, {time.time() - t0:.0f} s\n".encode())
    logf.close()
    if j['needs_sim'] and port_open():
        try:
            s = sim_client()
            if s.getSimulationState() != s.simulation_stopped:
                s.stopSimulation()
        except Exception as e:
            log(f'could not stop the simulation after the job: {e}')
    return result, rc, time.time() - t0


def pid_alive(pid):
    if WIN:
        r = subprocess.run(['tasklist', '/FI', f'PID eq {pid}', '/NH'], capture_output=True, text=True)
        return str(pid) in r.stdout
    return Path(f'/proc/{pid}').exists()


_beat_state = {}


def beat(state):
    _beat_state.update(pid=os.getpid(), state=state, beat=now(), beat_s=time.time())
    try:
        save(QDIR / 'runner.json', _beat_state)
    except OSError as e:          # never let a heartbeat write kill the runner (and orphan the job it supervises)
        print(f'{now()} heartbeat write failed: {e}', file=sys.stderr)


def cmd_run(a):
    setup()
    r, _ = runner_info()
    if r and time.time() - r['beat_s'] < 90 and r['pid'] != os.getpid() and pid_alive(r['pid']):
        sys.exit(f"a runner is already alive (pid {r['pid']})")

    def log(msg):
        line = f'{now()} {msg}'
        print(line, flush=True)
        with open(QDIR / 'runner.log', 'a', encoding='utf-8') as f:
            f.write(line + '\n')

    for j in jobs('running'):     # left over by a crashed runner
        log(f"interrupted by a runner restart: {j['id']}")
        if j['kind'] == 'wsl':
            kill_wsl_job(j['id'])
        j.update(result='interrupted', ended=now(), ended_s=time.time(), wall_s=time.time() - j.get('started_s', time.time()))
        save(QDIR / 'done' / f"{j['id']}.json", j)
        (QDIR / 'running' / f"{j['id']}.json").unlink()
    log(f'runner started, queue {QDIR} (light max {LIGHT_MAX}, heavy >= {HEAVY_MIN_FREE_MB} MB free, '
        f'light >= {LIGHT_MIN_FREE_MB} MB free)')
    code_mtime = Path(__file__).stat().st_mtime
    heavy, light = None, {}               # running threads
    heavy_next_try, last_msg = 0., {}

    def note(key, msg):                   # log a waiting reason once, not every tick
        if last_msg.get(key) != msg:
            log(msg)
            last_msg[key] = msg

    def finish(j):
        try:
            result, rc, wall = run_job(j, log)
        except Exception as e:
            result, rc, wall = f'runner error: {e}', None, time.time() - j['started_s']
            if j['kind'] == 'wsl':
                kill_wsl_job(j['id'])     # the job's WSL processes must not outlive the runner's supervision
        j.update(result=result, rc=rc, wall_s=wall, ended=now(), ended_s=time.time())
        save(QDIR / 'done' / f"{j['id']}.json", j)
        (QDIR / 'running' / f"{j['id']}.json").unlink(missing_ok=True)
        log(f"done  {lane(j)} {j['id']}: {result} rc={rc} {wall:.0f} s")

    def start(j, more):
        src = QDIR / 'pending' / f"{j['id']}.json"
        if not src.exists():
            return None                   # cancelled meanwhile
        j.update(started=now(), started_s=time.time())
        save(QDIR / 'running' / f"{j['id']}.json", j)
        src.unlink()
        log(f"start {lane(j)} {j['id']} ({more} more pending, free RAM {free_mb()} MB)")
        t = threading.Thread(target=finish, args=(j,), daemon=False)
        t.start()
        return t

    while True:
        if heavy and not heavy.is_alive():
            heavy = None
        light = {k: t for k, t in light.items() if t.is_alive()}
        if heavy is None and not light and Path(__file__).stat().st_mtime != code_mtime:
            log('simq.py changed and no job is running: restarting the runner with the new code')
            _beat_state.update(beat_s=0, state='reloading')
            save(QDIR / 'runner.json', _beat_state)
            out, err = open(QDIR / 'runner.out', 'a'), open(QDIR / 'runner.err', 'a')
            subprocess.Popen([sys.executable, str(Path(__file__).resolve()), 'run'], cwd=str(REPO), stdout=out,
                             stderr=err, stdin=subprocess.DEVNULL,
                             creationflags=(0x00000008 | 0x00000200) if WIN else 0)
            return
        pend = order(jobs('pending'), jobs('done'))
        ph = [j for j in pend if lane(j) == 'heavy']
        pl = [j for j in pend if lane(j) == 'light']
        heavy_mem_wait = False
        if heavy is None and ph and time.time() >= heavy_next_try:
            j = ph[0]
            ext = external_wsl()
            if not ext and j['needs_sim'] and sim_running_outside():
                ext = ['the simulation is running outside the queue']
            free = free_mb()
            if ext:
                note('heavy', 'waiting: someone else is using WSL ROS / the sim: ' + ' | '.join(e[:100] for e in ext[:3]))
                heavy_next_try = time.time() + 20
            elif free < HEAVY_MIN_FREE_MB:
                heavy_mem_wait = True
                note('heavy', f"waiting for memory: {free} MB free < {HEAVY_MIN_FREE_MB} for {j['id']}")
                heavy_next_try = time.time() + 15
            else:
                err = ensure_sim(log) if j['needs_sim'] else ''
                if err:
                    log(f"sim not ready for {j['id']}: {err}; retrying in 60 s")
                    heavy_next_try = time.time() + 60
                else:
                    last_msg.pop('heavy', None)
                    heavy = start(j, len(pend) - 1)
        elif heavy is None and ph:
            heavy_mem_wait = last_msg.get('heavy', '').startswith('waiting for memory')
        while pl and len(light) < LIGHT_MAX and not heavy_mem_wait:
            free = free_mb()
            if free < LIGHT_MIN_FREE_MB:
                note('light', f"light lane waiting for memory: {free} MB free < {LIGHT_MIN_FREE_MB}")
                break
            last_msg.pop('light', None)
            j = pl.pop(0)
            t = start(j, len(pend) - 1)
            if t:
                light[j['id']] = t
        state = ('heavy ' + (jobs('running') and next((r['id'] for r in jobs('running') if lane(r) == 'heavy'), '-') or '-')
                 + f' | light {len(light)}/{LIGHT_MAX} | pending {len(ph)} heavy, {len(pl)} light | free {free_mb()} MB')
        beat(('running ' if heavy or light else 'idle ') + state)
        time.sleep(5)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='cmd', required=True)
    s = sub.add_parser('submit')
    s.add_argument('--owner', required=True, help='codex, claude-planner, claude-car, johnny, ...')
    s.add_argument('--name', required=True)
    s.add_argument('--wsl', help='bash command run in AGV-Lyrical from the repo root')
    s.add_argument('--win', help='Windows command (cmd.exe) run from the repo root')
    s.add_argument('--timeout', type=int, default=2700, help='seconds (default 45 min)')
    s.add_argument('--no-sim', action='store_true', help='does not need CoppeliaSim (still exclusive in WSL)')
    s.add_argument('--light', action='store_true',
                   help='light lane: no simulator, no ROS (match2d, pytest, log crunching); runs next to the heavy job')
    s.add_argument('--priority', type=int, default=0)
    s.add_argument('--note', default='')
    s.set_defaults(f=cmd_submit)
    s = sub.add_parser('status')
    s.add_argument('-n', type=int, default=10)
    s.set_defaults(f=cmd_status)
    s = sub.add_parser('wait')
    s.add_argument('id')
    s.add_argument('--timeout', type=int, default=0)
    s.add_argument('-n', type=int, default=30)
    s.set_defaults(f=cmd_wait)
    s = sub.add_parser('log')
    s.add_argument('id')
    s.add_argument('-n', type=int, default=80)
    s.set_defaults(f=cmd_log)
    s = sub.add_parser('cancel')
    s.add_argument('id')
    s.set_defaults(f=cmd_cancel)
    sub.add_parser('run').set_defaults(f=cmd_run)
    a = p.parse_args()
    a.f(a)


if __name__ == '__main__':
    main()
