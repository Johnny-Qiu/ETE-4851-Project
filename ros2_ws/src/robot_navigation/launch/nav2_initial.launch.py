import json
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robot_description.geometry import load_geometry
from robot_navigation.parameters import render
from robot_navigation.bt_defaults import NAVIGATION_NODES, default_replanning_tree


def start(context):
    if os.environ.get('ROS_DISTRO')!='lyrical':raise RuntimeError('Source /opt/ros/lyrical/setup.bash')
    get=lambda name:LaunchConfiguration(name).perform(context)
    share=Path(get_package_share_directory('robot_navigation'));cad=Path(get_package_share_directory('robot_description'))/'meshes/cad_manifest.json'
    # Refuse unknown lock before creating nodes or allowing Nav2's default radius.
    params=render((share/'config/nav2_initial.yaml').read_text(),load_geometry(get('geometry_file')),json.loads(cad.read_text()))
    bt_xml=default_replanning_tree(get_package_share_directory('nav2_bt_navigator'))
    sim_time=get('use_sim_time').lower()=='true'
    for key,value in params.items():
        if 'ros__parameters' in value:value['ros__parameters']['use_sim_time']=sim_time
        else:value[key]['ros__parameters']['use_sim_time']=sim_time
    nodes=[]
    # Use a full parameter file so nested costmap node namespaces are honored.
    import tempfile,yaml
    output=Path(tempfile.gettempdir())/('agv_nav2_'+str(os.getpid())+'.yaml')
    output.write_text(yaml.safe_dump(params,sort_keys=False))
    for name,package in NAVIGATION_NODES:
        extra={'yaml_filename':str(Path(get('map_file')).resolve(strict=True))} if name=='map_server' else {}
        if name=='bt_navigator':extra={'default_nav_to_pose_bt_xml':bt_xml}
        nodes.append(Node(package=package,executable=name,name=name,output='screen',parameters=[str(output),extra]))
    nodes.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='navigation_lifecycle',output='screen',parameters=[{'use_sim_time':sim_time,'autostart':True,'node_names':[name for name,_ in NAVIGATION_NODES]}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('geometry_file'),DeclareLaunchArgument('map_file'),DeclareLaunchArgument('use_sim_time',default_value='true'),OpaqueFunction(function=start)])
