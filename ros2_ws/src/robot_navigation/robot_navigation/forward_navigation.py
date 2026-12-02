"""Opt-in QA candidate for events with front-only obstacle sensing.

Unobserved cover behind the car makes long reverse plans unsafe. Keep the
validated general-purpose/Trader profile unchanged unless explicitly selected.
"""
import copy
import tempfile
import xml.etree.ElementTree as ET


def forward_parameters(parameters):
    result=copy.deepcopy(parameters)
    result['planner_server']['ros__parameters']['GridBased']['motion_model_for_search']='DUBIN'
    result['controller_server']['ros__parameters']['FollowPath']['vx_min']=0.
    result['behavior_server']['ros__parameters']['behavior_plugins']=['wait']
    return result


def forward_tree(path):
    tree=ET.parse(path)
    for parent in tree.iter():
        for child in list(parent):
            if child.tag=='BackUp':parent.remove(child)
    with tempfile.NamedTemporaryFile(prefix='agv_forward_bt_',suffix='.xml',mode='w',delete=False) as output:
        output.write(ET.tostring(tree.getroot(),encoding='unicode'))
        return output.name
