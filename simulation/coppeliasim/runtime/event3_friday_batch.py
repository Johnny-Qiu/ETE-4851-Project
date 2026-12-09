"""Run the Friday Event 3 conditions serially on one native simulator."""
import argparse
from collections import Counter
import json
from pathlib import Path
import subprocess
import sys

from event3_friday_evidence import attach_evidence
from event3_scenarios import friday_scenario

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
TUNING = ROOT / 'ros2_ws/src/robot_navigation/config/mppi_tuned.json'


def write_json(path, value):
    scratch = path.with_suffix('.new')
    scratch.write_text(json.dumps(value, indent=2) + '\n', encoding='utf-8')
    scratch.replace(path)


def run_case(args, base, scenario, controller, profile, height_cm, opponent_kind='typical'):
    # Typical keeps its pre-strong run names, so earlier result folders still resume.
    name = f"{controller}_{scenario['role']}_{profile}_seed{scenario['seed']:02d}_opp{height_cm}"
    name += '_strong' if opponent_kind == 'strong' else ''
    output = base / name
    result_path = output / 'result.json'
    trace_path = output / 'trace.json'
    if result_path.exists():
        result = json.loads(result_path.read_text(encoding='utf-8'))
        if (result['scenario'], result['controller'], result['evader_profile']) != (scenario, controller, profile):
            raise RuntimeError(f'{name} input changed. Use a different output directory for the new configuration.')
    else:
        output.mkdir(parents=True, exist_ok=True)
        scenario_path = output / 'scenario.json'
        write_json(scenario_path, scenario)
        with (output / 'match.log').open('w', encoding='utf-8') as log:
            process = subprocess.run([
                sys.executable, str(HERE / 'event_match.py'), '--friday', '--scenario', str(scenario_path),
                '--output', str(output), '--sim-host', args.sim_host, '--port', str(args.port),
                '--tuning-file', str(TUNING), '--perception-mode', 'tracker', '--controller', controller,
                '--evader-profile', profile, *[x for p in args.tracker_param for x in ('--tracker-param', p)],
            ], stdout=log, stderr=subprocess.STDOUT, check=False)
        if result_path.exists():
            result = json.loads(result_path.read_text(encoding='utf-8'))
        else:
            result = dict(success=False, won=False, terminal_reached=False, scenario=scenario, controller=controller,
                          evader_profile=profile, truth_localization=True, perception_mode='tracker',
                          error=f'event_match.py exited {process.returncode} before writing result.json. See {name}/match.log.')
    if 'audit' not in result or (result['audit'].get('failures') and not (output / 'failure.gif').is_file()):
        trace = json.loads(trace_path.read_text(encoding='utf-8')) if trace_path.exists() else {}
        attach_evidence(output, result, trace)
        write_json(result_path, result)
    audit = result['audit']
    return dict(run=name, controller=controller, evader_profile=profile, role=scenario['role'], seed=scenario['seed'],
                opponent_kind=opponent_kind, opponent_height_m=height_cm / 100, block_layout=scenario['block_layout'], start_pose=scenario['start_pose'],
                result=result.get('outcome'), core_outcome=result.get('core_outcome'), won=result.get('won', False),
                terminal_reached=result.get('terminal_reached', False), success=result['success'] and not audit['failures'],
                delivery_passed=result.get('delivery_passed'), perception_input=result.get('perception_input'),
                launch_to_ready_wall_s=result.get('launch_to_ready_wall_s'), source_revision=result.get('source_revision'),
                scene_sha256=result.get('scene_sha256'), error=result.get('error'), audit=audit,
                result_path=f'{name}/result.json', trace_path=f'{name}/trace.json' if trace_path.exists() else None,
                clip_path=f"{name}/{audit['failure_clip']}" if audit.get('failure_clip') else None)


def friday_cases(args):
    """(controller, role, Evader profile, opponent kind, seed, height); the strong opponent is a Hunter, so our
    Hunter always meets the typical scripted Evader."""
    return [(controller, role, profile, kind, seed, height)
            for controller in dict.fromkeys(args.controllers)
            for seed in range(args.first_seed, args.first_seed + args.n)
            for role in dict.fromkeys(args.roles)
            for profile in (dict.fromkeys(args.evader_profiles) if role == 'evader' else ('default',))
            for kind in (dict.fromkeys(args.opponents) if role == 'evader' else ('typical',))
            for height in dict.fromkeys(args.heights_cm)]


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sim-host', required=True)
    parser.add_argument('--port', type=int, default=23010)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--n', type=int, choices=range(1, 11), default=6, help='Inclusive seed count per condition')
    parser.add_argument('--controllers', choices=('mppi', 'simple'), nargs='+', default=('mppi', 'simple'))
    parser.add_argument('--roles', choices=('hunter', 'evader'), nargs='+', default=('hunter', 'evader'))
    parser.add_argument('--evader-profiles', choices=('default', 'typical', 'strong_short', 'strong_tall'), nargs='+',
                        default=('default', 'typical'),
                        help='Match day: strong_short against the 17 cm strong Hunter, strong_tall against the 30 cm one')
    parser.add_argument('--opponents', choices=('typical', 'strong'), nargs='+', default=('typical',),
                        help='Scripted opponent; strong = match2d strong Hunter (Evader role only)')
    parser.add_argument('--heights-cm', choices=(17, 30), type=int, nargs='+', default=(17, 30))
    parser.add_argument('--first-seed', type=int, default=1)
    parser.add_argument('--tracker-param', action='append', default=[], metavar='NAME:=VALUE',
                        help='passed to event_match.py / tracker_node, e.g. max_range:=12.0 (repeatable)')
    args = parser.parse_args(argv)
    if 'hunter' in args.roles and 'typical' not in args.opponents:
        parser.error('our Hunter only meets the typical scripted Evader: add --opponents typical or use --roles evader')
    return args


def main():
    args = parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    report_file = output / f'event3_friday_n{args.n:02d}.json'
    seeds = range(args.first_seed, args.first_seed + args.n)
    cases = friday_cases(args)
    rows = []
    for controller, role, profile, kind, seed, height in cases:
        scenario = friday_scenario(role, seed, height / 100, kind)
        row = run_case(args, output, scenario, controller, profile, height, kind)
        rows.append(row)
        write_json(report_file, dict(complete=len(rows) == len(cases), planned=len(cases), completed=len(rows),
                                     wins=sum(r['won'] for r in rows), passes=sum(r['success'] for r in rows),
                                     outcomes=dict(Counter(r['result'] or 'no_referee_result' for r in rows)),
                                     seeds=list(seeds), surface='grass', truth_localization=True,
                                     perception='Native front LiDAR on the real tracker; oracle tag geometry gated by scan',
                                     runs=rows))
        print(json.dumps(dict(run=row['run'], result=row['result'], success=row['success'],
                              failures=row['audit']['failures'], clip_path=row['clip_path'],
                              completed=len(rows), planned=len(cases))), flush=True)


if __name__ == '__main__':
    main()
