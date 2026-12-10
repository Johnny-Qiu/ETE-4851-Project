import json, sys
sys.path.insert(0, '/mnt/c/Users/johnn/Projects/_scratch/codex_c12/repo/simulation/coppeliasim/runtime')
from contact_classes import classify_contacts
for d in sys.argv[1:]:
    t = json.load(open(d + '/trace.json')); r = json.load(open(d + '/result.json'))
    c = classify_contacts(t['contacts'], t['samples'])
    ref = r.get('referee') or {}; t0 = ref.get('referee_start_s') or 0
    print(d.split('/')[-1], 'outcome', repr(r.get('outcome')), 'visited', ref.get('referee_visited'), 'core', (ref.get('core') or {}).get('state'), 'rtf', round(r['real_time_factor'], 2))
    print('  steps', c['steps'])
    for e in c['episodes']:
        print(f"   {e['kind']:11s} {e['start_t'] - t0:6.1f}-{e['end_t'] - t0:6.1f} s (referee) steps {e['steps']:3d} {e['aliases']}")
