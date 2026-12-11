#!/usr/bin/env python3
"""Event 3 on the real car: preflight ("is everything up?") and GO (arm + referee start + watch the game).

Stack (dashboard Event card "3. Evader / Hunter" starts all of it, or by hand in three terminals):
    ros2 launch robot_bringup car.launch.py surface:=grass                       # base (LiDAR safety ON) + EKF
    ros2 launch robot_bringup game_car.launch.py start_yaw:=<rad> beeper_dry_run:=false
    ros2 launch robot_navigation events_car.launch.py role:=hunter|evader block_layout:=ccw|cw [evader_profile:=typical]

    python3 game_go.py --check --wait 120    # preflight: waits until every item is OK, prints READY (never arms)
    python3 game_go.py --go                  # at the referee's start: arm, /game/start, print the game, Ctrl+C = stop

READY means: base node + EKF + map->base_link TF + LiDAR + tracker + game adapter fresh, navigate_to_pose server up,
global costmap published (line of sight + geofence map loaded), event_runner and beeper nodes present. MPPI mode
takes 20+ s longer to get there than controller:=simple: launch early, start the game only after READY.
--go stops (disarm, /game/reset) on Ctrl+C, when the game reports DONE, or after --max-s (default 200 s).
--go also writes ~/logs/game_go_<date_time>.jsonl (one line per 0.1 s: wall clock, time since GO, map pose, the
game / goal_follower / drive status, beeps; --log-dir '' = off). johnny/diagnostics/event_run_report.py reads it.
"""
import argparse
import json
import math
import os
import sys
import time


def tick_record(t, wall, data, pose, beeps):
    """One JSONL line of the --go run log: everything the event report needs, on one clock."""
    return dict(t=round(t, 3), wall=round(wall, 3), pose=[round(v, 3) for v in pose] if pose else None,
                game=data.get('game'), follower=data.get('follower'), drive=data.get('drive'), beeps=beeps or None)


class RunLog:
    """--go run log (JSON lines). Never raises into the game loop: a write error only turns the log off."""

    def __init__(self, log_dir):
        self.path, self.f = None, None
        if log_dir:
            try:
                d = os.path.expanduser(log_dir)
                os.makedirs(d, exist_ok=True)
                self.path = os.path.join(d, time.strftime('game_go_%Y%m%d_%H%M%S.jsonl'))
                self.f = open(self.path, 'w')
            except OSError as exc:
                print('run log off:', exc)
                self.path, self.f = None, None

    def write(self, rec):
        if self.f:
            try:
                self.f.write(json.dumps(rec, separators=(',', ':')) + '\n')
            except (OSError, TypeError, ValueError) as exc:
                print('run log off:', exc)
                self.close()

    def close(self):
        if self.f:
            self.f.close()
            self.f = None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--check', action='store_true', help='preflight only (never arms)')
    ap.add_argument('--go', action='store_true', help='arm and start the game')
    ap.add_argument('--wait', type=float, default=0., help='keep checking up to this many s until READY')
    ap.add_argument('--max-s', type=float, default=200.)
    ap.add_argument('--ask', action='store_true', help='--go: when everything is ready, ask y/n; y arms and starts at once')
    ap.add_argument('--log-dir', default='~/logs', help="--go run log folder ('' = no run log)")
    a = ap.parse_args()
    if a.check == a.go:
        ap.error('give exactly one of --check or --go')

    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from rclpy.time import Time
    from nav_msgs.msg import OccupancyGrid, Odometry
    from nav2_msgs.action import NavigateToPose
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from std_srvs.srv import SetBool, Trigger
    from tf2_ros import Buffer, TransformListener

    # Keep the ROS context alive on Ctrl+C (the dashboard's Stop): rclpy's own SIGINT handler shuts it down first,
    # so the disarm in `finally` raised 'context is invalid' and never ran (game_go, car 2026-12-09).
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = Node('game_go')
    tf = Buffer()
    TransformListener(tf, n)
    seen = {}            # topic -> list of receive times
    data = {}

    def mark(name, msg=None):
        seen.setdefault(name, []).append(time.monotonic())
        seen[name] = seen[name][-50:]
        if msg is not None:
            data[name] = msg

    sensor = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    n.create_subscription(String, 'drive/status', lambda m: mark('drive', json.loads(m.data)), 10)
    n.create_subscription(Odometry, 'odometry/filtered', lambda m: mark('ekf'), 10)
    n.create_subscription(LaserScan, 'scan', lambda m: mark('scan'), sensor)
    n.create_subscription(String, 'perception/tracks', lambda m: mark('tracks', m.data), 10)
    n.create_subscription(String, '/simulation/game_observations', lambda m: mark('adapter'), 10)
    n.create_subscription(OccupancyGrid, '/global_costmap/costmap', lambda m: mark('costmap'), latched)
    n.create_subscription(String, '/simulation/game_status', lambda m: mark('game', json.loads(m.data)), 10)
    n.create_subscription(String, 'goal_follower/status', lambda m: mark('follower', json.loads(m.data)), 10)
    beeps = []
    n.create_subscription(String, '/simulation/beep', lambda m: beeps.append((time.time(), m.data)), 10)
    nav = ActionClient(n, NavigateToPose, 'navigate_to_pose')
    enable = n.create_client(SetBool, 'drive/enable')
    start = n.create_client(Trigger, '/game/start')
    reset = n.create_client(Trigger, '/game/reset')

    def spin(s):
        end = time.monotonic() + s
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=0.02)

    def rate(name, window=2.0):
        now = time.monotonic()
        ts = [t for t in seen.get(name, []) if now - t < window]
        return len(ts) / window

    def fresh(name, max_age=1.0):
        ts = seen.get(name)
        return bool(ts) and time.monotonic() - ts[-1] < max_age

    def checks():
        out = []
        d = data.get('drive', {})
        out.append(('base node (drive/status)', fresh('drive'), f"{d.get('state', '-')} FW{d.get('fw', '?')} "
                                                                f"clear_ahead {d.get('clear_ahead')}"))
        out.append(('EKF /odometry/filtered', rate('ekf') >= 10, f'{rate("ekf"):.0f} Hz'))
        try:
            tr = tf.lookup_transform('map', 'base_link', Time())
            age = n.get_clock().now().nanoseconds * 1e-9 - (tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9)
            t = tr.transform.translation
            q = tr.transform.rotation
            yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            out.append(('TF map -> base_link', age < 0.3, f'({t.x:+.2f}, {t.y:+.2f}) m, {yaw:+.0f} deg, age {age:.2f} s'))
        except Exception as exc:
            out.append(('TF map -> base_link', False, str(exc)[:60]))
        out.append(('LiDAR /scan', rate('scan') >= 5, f'{rate("scan"):.0f} Hz'))
        ntracks = '-'
        if 'tracks' in data:
            try:
                obj = json.loads(data['tracks'])
                ntracks = len(obj.get('tracks', []) if isinstance(obj, dict) else obj)
            except (ValueError, TypeError):
                pass
        out.append(('tracker perception/tracks', fresh('tracks'), f'{ntracks} tracks'))
        out.append(('game adapter', rate('adapter') >= 15, f'{rate("adapter"):.0f} Hz'))
        out.append(('navigate_to_pose server', nav.server_is_ready(), ''))
        out.append(('global costmap (LOS, geofence)', 'costmap' in seen, 'received' if 'costmap' in seen else 'none yet'))
        names = set(n.get_node_names())
        out.append(('event_runner node', 'event_runner' in names, ''))
        out.append(('beeper node', 'beeper' in names, ''))
        try:
            load = os.getloadavg()[0] / (os.cpu_count() or 1)
            out.append(('CPU load per core (1 min)', load < 0.9, f'{load:.2f}'))
        except OSError:
            pass
        return out

    def show(rows):
        for name, ok, info in rows:
            print(f'  {"OK  " if ok else "FAIL"} {name:32s} {info}')

    def call(client, req, what):
        if not client.wait_for_service(timeout_sec=3):
            print(f'{what}: service not found')
            return None
        f = client.call_async(req)
        rclpy.spin_until_future_complete(n, f, timeout_sec=3)
        r = f.result()
        print(f'{what}:', (r.success, r.message) if r else 'no reply')
        return r

    armed = started = False
    t_launch = time.monotonic()
    try:
        if a.check:
            last = -math.inf
            while True:
                spin(0.5)
                rows = checks()
                # The 1-min CPU average never blocks READY (--go ignores it too): 12-11 the Trader sat 150 s on it.
                ok = all(r[1] or r[0].startswith('CPU') for r in rows)
                waited = time.monotonic() - t_launch
                if ok:
                    show(rows)
                    print(f'READY after {waited:.0f} s of checking. Start the game (GO) at the referee signal.')
                    return 0
                if waited >= a.wait:
                    show(rows)
                    print('NOT READY: fix the FAIL lines (see SHARED_NOTES / test sheet), then check again.')
                    return 1
                if waited - last >= 10:
                    last = waited
                    print(f'{waited:3.0f} s: waiting for ' + ', '.join(r[0] for r in rows if not r[1]))
        # --go
        # 5 s, not 1.5 s (2026-12-10): rate() counts over a 2 s window and a fresh node needs ~1 s to discover the
        # others, so after 1.5 s /scan read 0-4 Hz and nodes 'missing' while --check said READY (refused 6 of ~8 GOs
        # on the car on 12-10; 5 s armed first time in J45 runs A-C).
        spin(5.0)
        rows = checks()
        bad = [r for r in rows if not r[1] and not r[0].startswith('CPU')]
        if bad:
            show(rows)
            print('NOT READY - not arming.')
            return 1
        if a.ask:
            # 2026-12-11 (Johnny): like the race, ask only once the car can move the instant y is pressed. ROS keeps
            # spinning while we wait, and the checks run again on the fresh data before arming.
            import select
            if sys.stdin.isatty():
                # Throw away anything typed during the checks: a 'y' typed early must not start the car the moment
                # it becomes ready instead of at the referee signal.
                import termios
                termios.tcflush(sys.stdin, termios.TCIFLUSH)
            print('READY. Car on its start spot, field clear: start at the referee signal? [y/n] ', end='', flush=True)
            while True:
                spin(0.05)
                if select.select([sys.stdin], [], [], 0)[0]:
                    answer = sys.stdin.readline().strip().lower()
                    break
            if answer not in ('y', 'yes'):
                print('not started (nothing armed).')
                return 1
            rows = checks()
            bad = [r for r in rows if not r[1] and not r[0].startswith('CPU')]
            if bad:
                show(rows)
                print('NOT READY any more - not arming.')
                return 1
        r = call(enable, SetBool.Request(data=True), 'arm')
        if not r or not r.success:
            return 1
        armed = True
        r = call(start, Trigger.Request(), 'referee start')
        if not r or not r.success:
            return 1
        started = True
        t0 = time.monotonic()
        runlog = RunLog(a.log_dir if a.go else '')
        if runlog.path:
            print(f'GO at {time.time():.3f} (wall); run log {runlog.path}', flush=True)
        last_state, last_shots, last_print = None, 0, -math.inf
        while time.monotonic() - t0 < a.max_s:
            spin(0.1)
            g = data.get('game', {})
            st, shots = g.get('state'), g.get('shots', 0)
            now = time.monotonic() - t0
            try:
                tr = tf.lookup_transform('map', 'base_link', Time())
                q = tr.transform.rotation
                pose = (tr.transform.translation.x, tr.transform.translation.y,
                        math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            except Exception:   # noqa: BLE001 (no TF yet: log the line without a pose)
                pose = None
            new_beeps = [dict(wall=round(w, 3), msg=b) for w, b in beeps]
            beeps.clear()
            runlog.write(tick_record(now, time.time(), data, pose, new_beeps))
            if st != last_state or shots != last_shots or now - last_print >= 5:
                f = data.get('follower', {})
                d = data.get('drive', {})
                print(f"{now:6.1f}s  {st}  goal {g.get('goal')}  shots {shots}  result {g.get('result') or '-'}  "
                      f"| follower {f.get('state', '-')} d {f.get('d', '-')}  | base {d.get('reason', '')} "
                      f"clear {d.get('clear_ahead')}", flush=True)
                last_state, last_shots, last_print = st, shots, now
            if st == 'DONE':
                print('GAME DONE:', g.get('result'))
                break
        else:
            print(f'Stopping after {a.max_s:.0f} s.')
    except KeyboardInterrupt:
        print('Interrupted.')
    finally:
        if 'runlog' in locals():
            runlog.close()
        if started:
            try:
                call(reset, Trigger.Request(), 'game reset')
            except Exception as exc:   # noqa: BLE001 (never let a failed reset skip the disarm)
                print(f'game reset failed: {exc}')
        if armed:
            call(enable, SetBool.Request(data=False), 'disarm')
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
