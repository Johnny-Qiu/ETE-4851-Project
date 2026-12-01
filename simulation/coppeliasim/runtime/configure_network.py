"""New-distro-only resolver/mirror repair. Never follows a shared resolver link."""
import os
from pathlib import Path
import argparse

parser=argparse.ArgumentParser();parser.add_argument('--dns',required=True);args=parser.parse_args()
if os.environ.get('WSL_DISTRO_NAME')!='AGV-Lyrical':raise SystemExit('Only AGV-Lyrical is authorized')
import ipaddress
ipaddress.ip_address(args.dns)
folder=Path('/opt/agv-lyrical');folder.mkdir(exist_ok=True)
resolver=Path('/etc/resolv.conf')
if resolver.is_symlink():resolver.rename('/etc/resolv.conf.generated-backup')
resolver.write_text('nameserver '+args.dns+'\n')
Path('/etc/wsl.conf').write_text('[boot]\nsystemd=true\n[network]\ngenerateResolvConf=false\n')
source=Path('/etc/apt/sources.list.d/ubuntu.sources')
backup=folder/'ubuntu.sources.original'
if not backup.exists():backup.write_bytes(source.read_bytes())
text=source.read_text()
for url in ('http://archive.ubuntu.com/ubuntu','http://security.ubuntu.com/ubuntu'):
    text=text.replace(url,'https://mirror.math.princeton.edu/pub/ubuntu')
source.write_text(text)
Path('/etc/apt/apt.conf.d/80agv-network').write_text('Acquire::ForceIPv4 "true";\nAcquire::http::Timeout "20";\nAcquire::https::Timeout "20";\nAcquire::Retries "3";\n')
print('Configured only AGV-Lyrical; Ubuntu signatures remain enforced; cached downloads retained.')
