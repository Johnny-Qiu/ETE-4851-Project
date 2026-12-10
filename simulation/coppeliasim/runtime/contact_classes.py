"""C12 (2026-12-10): classify native contact steps by who hit whom, from the sensors.lua contact samples.

Every C10 native traffic heat ended at the first contact with 0 trades: in 3 of 4 the scripted rival (a fixed timetable
that never reacts) drove out of its post through our car while we stood still waiting at the same post; in the 4th
(both E4N options off) we rear-ended the rival on the shared first leg at 1.0 m/s. trader2d keeps such heats running
and counts them as `struck` steps. Kinds, per contact step (an episode = steps less than 0.5 s apart; its kind is decided at its first step from our
speed lookback_s BEFORE it, because a scripted trader shoving us makes our measured speed non-zero during the contact):
  struck       a ScriptedTrader* body touched us while we stood still (|v| < still_mps)
  own_traffic  a ScriptedTrader* body touched us while we moved
  static       only other world shapes (blocks, posts, walls)
  unknown      a collision step without contact aliases (telemetry off)
"""
import bisect


def classify_contacts(batches, samples, still_mps=.05, lookback_s=.2):
    times = [s['t'] for s in samples]
    steps = dict(struck=0, own_traffic=0, static=0, unknown=0)
    episodes = []
    prev = 0
    rows = []
    for batch in batches:
        rows.extend(batch.get('samples') or [])
        rows.append(dict(t=batch.get('time'), collision_steps=batch.get('collision_steps', 0), aliases=None))
    rows.sort(key=lambda r: (r['t'] if r.get('t') is not None else 0., r['aliases'] is None))
    for row in rows:
        n = row['collision_steps'] - prev
        if n <= 0:
            continue
        prev = row['collision_steps']
        aliases = row.get('aliases')
        if aliases is None:
            kind = 'unknown'
        else:
            aliases = list(aliases)
            if any(str(a).startswith('ScriptedTrader') for a in aliases):
                last = episodes[-1] if episodes else None
                if last and last['kind'] in ('struck', 'own_traffic') and row['t'] - last['end_t'] <= .5:
                    kind = last['kind']                     # the same shove: keep the episode's kind
                else:
                    v = 0.
                    if times:
                        q = row['t'] - lookback_s
                        j = bisect.bisect_left(times, q)
                        i = min(range(max(0, j - 1), min(len(times), j + 1)), key=lambda k: abs(times[k] - q))
                        v = samples[i].get('v', 0.)
                    kind = 'struck' if abs(v) < still_mps else 'own_traffic'
            else:
                kind = 'static' if aliases else 'unknown'
        steps[kind] += n
        if not episodes or episodes[-1]['kind'] != kind or row['t'] - episodes[-1]['end_t'] > .5:
            episodes.append(dict(kind=kind, start_t=row['t'], end_t=row['t'], steps=0, aliases=sorted(set(aliases or []))))
        episodes[-1]['end_t'] = row['t']; episodes[-1]['steps'] += n
        episodes[-1]['aliases'] = sorted(set(episodes[-1]['aliases']) | set(aliases or []))
    return dict(steps=steps, episodes=episodes, first=episodes[0] if episodes else None)
