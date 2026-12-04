"""Export one Trader inter-post leg from a full ROS match run into a small, ROS-free bundle.

The bundle (result.json + trace.json, gzip-compressed trace) keeps the full result and only the trace
samples/plans/commands from the previous credited trade to the target trade, plus a margin. It is meant
to be committed so the leg can be analysed and replayed on a machine without the simulator:

    python3 simulation/coppeliasim/runtime/export_trader_leg.py <run_dir> --post post_4 --output <bundle_dir>
    python3 simulation/coppeliasim/runtime/replay_trader_leg.py <bundle_dir> --post post_4

Verify the replay of the bundle equals the replay of the full run before committing it.
"""
import argparse
import gzip
import json
from pathlib import Path


def crop(run, target, margin_s=5.0):
    result = json.loads((run / 'result.json').read_text())
    trace = json.loads((run / 'trace.json').read_text())
    referee = result['referee']
    epoch = referee['referee_start_s']
    trades = [b for b in referee['beeps'] if b.get('completed') and b.get('valid')]
    index = next(i for i, trade in enumerate(trades) if trade['post'] == target)
    if index == 0:
        raise ValueError('An inter-post leg needs a previous credited trade')
    start = epoch + trades[index - 1]['elapsed_s'] - margin_s
    end = epoch + trades[index]['elapsed_s'] + margin_s
    cropped = {}
    for key, value in trace.items():
        if isinstance(value, list) and value and isinstance(value[0], dict) and 't' in value[0]:
            cropped[key] = [row for row in value if start <= row['t'] <= end]
        else:
            cropped[key] = value
    cropped['export'] = dict(source_run=str(run), target=target, window_t=[start, end], margin_s=margin_s,
                             note='Cropped for offline analysis; time-stamped lists outside the window removed')
    return result, cropped


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('run', type=Path)
    parser.add_argument('--post', default='post_4')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result, trace = crop(args.run, args.post)
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / 'result.json').write_text(json.dumps(result, indent=1) + '\n')
    with gzip.open(args.output / 'trace.json.gz', 'wt') as handle:
        json.dump(trace, handle, separators=(',', ':'))


if __name__ == '__main__':
    main()
