"""Pi 5 MPPI profiles (J27): reviewed parameters only, same critics as mppi_tuned, only the sample work differs."""
import json
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT.parents[2]


@pytest.mark.parametrize('name,batch,steps', [('light', 800, 45), ('heavy', 2500, 60)])
def test_pi_profiles_render_and_differ_only_in_work(name, batch, steps):
    yaml = pytest.importorskip('yaml')
    from robot_description.geometry import load_geometry
    from robot_navigation.parameters import render
    tuned = json.loads((ROOT / 'config/mppi_tuned.json').read_text())
    prof = json.loads((ROOT / f'config/mppi_pi_{name}.json').read_text())
    a, b = dict(tuned['parameters']['controller_server']), dict(prof['parameters']['controller_server'])
    for k in ('FollowPath.batch_size', 'FollowPath.time_steps'):
        a.pop(k); b.pop(k)
    assert a == b
    cad = json.loads((ROOT.parent / 'robot_description/meshes/cad_manifest.json').read_text())
    out = render((ROOT / 'config/nav2_initial.yaml').read_text(), load_geometry(str(REPO / 'johnny/config/robot_geometry.json')),
                 cad, 'grass', prof)
    fp = out['controller_server']['ros__parameters']['FollowPath']
    assert (fp['batch_size'], fp['time_steps']) == (batch, steps)
