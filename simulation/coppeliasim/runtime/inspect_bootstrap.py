"""Read-only bootstrap status. Candidate/downloaded versions are NOT installed."""
import argparse
import json
import os
import platform
from pathlib import Path
import re
import subprocess

parser=argparse.ArgumentParser();parser.add_argument('--output',required=True);args=parser.parse_args()
if os.environ.get('WSL_DISTRO_NAME')!='AGV-Lyrical':raise SystemExit('Only inspect the new distro')
packages={}
for name in ('ros-lyrical-ros-base','ros-lyrical-rclcpp','ros-lyrical-rclpy','ros-lyrical-nav2-bringup','ros-lyrical-nav2-mppi-controller'):
    policy=subprocess.run(['apt-cache','policy',name],capture_output=True,text=True,check=True).stdout
    installed=re.search(r'Installed: (.+)',policy);candidate=re.search(r'Candidate: (.+)',policy)
    cached=list(Path('/var/cache/apt/archives').glob(name+'_*.deb'))
    packages[name]=dict(installed=installed.group(1) if installed else None,candidate=candidate.group(1) if candidate else None,downloaded_archives=[p.name for p in cached])
audit=subprocess.run(['dpkg','--audit'],capture_output=True,text=True)
result=dict(status='BLOCKED: WSL2 requires firmware virtualization; ROS installation incomplete',distro=os.environ['WSL_DISTRO_NAME'],ubuntu=Path('/etc/os-release').read_text(),kernel=platform.release(),architecture=platform.machine(),python=platform.python_version(),packages=packages,dpkg_audit=audit.stdout+audit.stderr,ros_runtime_tested=False,mppi_tested=False,event_end_to_end_tested=False,pi_comparison='pending posted J0; no Pi contact')
Path(args.output).write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))
