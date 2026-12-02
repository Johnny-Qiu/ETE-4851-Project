"""Nav2 1.5.2 default replanning tree and the servers it requires."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

DEFAULT_REPLANNING_BT = 'navigate_to_pose_w_replanning_and_recovery.xml'
NAVIGATION_NODES = (
    ('map_server', 'nav2_map_server'),
    ('controller_server', 'nav2_controller'),
    ('planner_server', 'nav2_planner'),
    ('behavior_server', 'nav2_behaviors'),
    ('bt_navigator', 'nav2_bt_navigator'),
)


def default_replanning_tree(package_share):
    """Resolve the installed stock tree; fail if its planning branch is not 1 Hz."""
    path = Path(package_share) / 'behavior_trees' / DEFAULT_REPLANNING_BT
    tree = ET.parse(path)
    periodic_planning = [
        node for node in tree.iter('RateController')
        if math.isclose(float(node.get('hz', '0')), 1.0)
        and node.find('.//ComputePathToPose') is not None
    ]
    if not periodic_planning:
        raise ValueError('Installed default BT has no 1 Hz planning branch: ' + str(path))
    return str(path.resolve())

def ackermann_replanning_tree(installed_share, navigation_share, *, event_selectors=False):
    """Audit the installed version, then select our no-spin, short-backup tree."""
    default_replanning_tree(installed_share)
    path=Path(navigation_share)/'config/navigate_ackermann.xml'
    tree=ET.parse(path)
    if any(n.tag=='Spin' for n in tree.iter()):
        raise ValueError('Ackermann recovery tree must not spin')
    if not tree.findall('.//RateController[@hz="1.0"]'):
        raise ValueError('Ackermann tree must retain periodic replanning')
    if event_selectors:
        # Ports verified against the installed Nav2 1.5.2 FollowPathAction header.
        for node in tree.findall('.//FollowPath'):
            for name in ('goal_checker','progress_checker','path_handler'):
                node.set(name+'_id','{selected_'+name+'}')
        import tempfile
        with tempfile.NamedTemporaryFile(prefix='agv_events_bt_',suffix='.xml',mode='w',delete=False) as output:
            output.write(ET.tostring(tree.getroot(),encoding='unicode'))
            return output.name
    return str(path.resolve())
