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