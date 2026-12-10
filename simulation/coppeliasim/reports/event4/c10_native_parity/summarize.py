"""Summarize native Event 4 result/trace pairs without ROS or CoppeliaSim."""
import argparse
from collections import Counter
import json
from pathlib import Path
from statistics import median


def seconds_by_state(states, samples, predicate, max_interval=.1):
    totals = Counter()
    for state, start, end in states:
        for current, following in zip(samples, samples[1:]):
            if current['t'] >= end:
                break
            overlap = min(end, following['t'], current['t'] + max_interval) - max(start, current['t'])
            if overlap > 0 and predicate(current):
                totals[state] += overlap
    return {state: round(duration, 2) for state, duration in totals.items()}


def summarize(directory):
    result = json.loads((directory / 'result.json').read_text())
    trace = json.loads((directory / 'trace.json').read_text())
    referee = result.get('referee') or {}
    start = referee.get('referee_start_s')
    end = trace.get('match_end_t')
    states = []
    if start is not None and end is not None:
        for row in result.get('transitions', []):
            at = min(end, start + row['elapsed_s'])
            if states:
                state, began, _ = states[-1]
                states[-1] = state, began, at
            if row['state'] == 'DONE' or at == end:
                end = at
                break
            states.append((row['state'], at, end))

    by_state = Counter()
    creep = []
    for state, lo, hi in states:
        by_state[state] += hi - lo
        if state in ('DOCK', 'UNDOCK', 'DEPART_TURN'):
            values = {}
            for name in ('commands', 'samples', 'applied_commands'):
                speeds = [sample['v'] for sample in trace.get(name, []) if lo + 1 <= sample['t'] < hi - .3]
                if speeds:
                    values[name] = round(median(speeds), 4)
            creep.append(dict(state=state, seconds=round(hi - lo, 2), median_mps=values))
    samples = trace['samples']
    applied = trace.get('applied_commands', [])
    first_contact_batch = next((batch for batch in trace['contacts'] if batch['collision_steps']), None)
    outcome = result.get('outcome') or ''
    return dict(
        run=directory.name, directory=str(directory), revision=result['source_revision'],
        base=result.get('e4n_base', dict(throttle_floor=False, safety_reflex=False)),
        heat_s=round(end - start, 2) if start is not None and end is not None else None,
        trades=len(referee.get('referee_visited', [])), exit=outcome.startswith('exited;'),
        objective_complete=result.get('won', False),
        collision_steps=result.get('collision_steps'), first_contact_batch=first_contact_batch,
        out_of_bounds=referee.get('out_of_bounds'), acceptance=result.get('success'),
        timing_passed=result.get('timing_passed'), delivery_passed=result.get('delivery_passed'),
        real_time_factor=result.get('real_time_factor'),
        maximum_departure_reverse_m=max((row['reverse_distance_m'] for row in result.get('undock_checks', [])), default=None),
        state_s={state: round(duration, 2) for state, duration in by_state.items()},
        stationary_s=seconds_by_state(states, samples, lambda row: abs(row['v']) < .03 and abs(row['w']) < .05),
        reflex_limited_s=seconds_by_state(states, applied, lambda row: row['safety_limited']),
        reflex_stopped_s=seconds_by_state(states, applied, lambda row: row['safety_stop']),
        creep=creep, outcome=outcome, terminal_reached=result.get('terminal_reached'),
        error=result.get('error'),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run_dirs', nargs='+', type=Path)
    args = parser.parse_args()
    data = {}
    for root in args.run_dirs:
        heats = sorted(p.parent for p in root.glob('trader_*/result.json') if (p.parent / 'trace.json').exists())
        if not heats:
            parser.error(f'No Trader result/trace pairs under {root}')
        data[root.name] = [summarize(heat) for heat in heats]
    print(json.dumps(data, indent=2))


if __name__ == '__main__':
    main()
