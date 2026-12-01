"""Record local package versions; compare only with a supplied J0 log/file.

Never contacts the Pi. arm64/amd64 Debian rebuild suffixes may differ even when
the upstream Nav2 release matches; report both comparisons explicitly.
"""
import argparse
import json
import platform
import re
import subprocess
from pathlib import Path


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',required=True);parser.add_argument('--pi-file')
    args=parser.parse_args()
    text=subprocess.check_output(['dpkg-query','-W','-f=${Package}\t${Version}\n','ros-lyrical-*'],text=True)
    packages=dict(line.split('\t',1) for line in text.splitlines() if '\t' in line)
    versions={}
    for name in ('rclcpp','rclpy','nav2_bringup','nav2_mppi_controller','nav2_controller','nav2_costmap_2d','nav2_smac_planner','nav2_bt_navigator'):
        from ament_index_python.packages import get_package_share_directory
        import xml.etree.ElementTree as ET
        versions[name]=ET.parse(Path(get_package_share_directory(name))/'package.xml').getroot().findtext('version')
    result=dict(ubuntu=Path('/etc/os-release').read_text(),architecture=platform.machine(),kernel=platform.release(),python=platform.python_version(),ros_distro='lyrical',deb_packages=packages,ros_package_versions=versions,pi_comparison=dict(status='pending J0; no Pi connection attempted'))
    if args.pi_file:
        posted=Path(args.pi_file).read_text()
        pi=dict(re.findall(r'(ros-lyrical-[\w-]+)\s+([\d][\w.+:~-]+)',posted))
        rows=[]
        for name,version in pi.items():
            if name in packages:
                local=packages[name];rows.append(dict(package=name,local=local,pi=version,exact_match=local==version,upstream_match=local.split('-')[0]==version.split('-')[0]))
        result['pi_comparison']=dict(status='compared posted file' if rows else 'posted file has no parseable matching versions',source=str(Path(args.pi_file)),packages=rows)
    Path(args.output).write_text(json.dumps(result,indent=2))
    print(json.dumps({k:v for k,v in result.items() if k!='deb_packages'},indent=2))


if __name__=='__main__':main()
