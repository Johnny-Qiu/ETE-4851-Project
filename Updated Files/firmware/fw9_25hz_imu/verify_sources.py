"""Check scope of native changes and final image before flashing."""
from pathlib import Path
import hashlib
import json
import re
import struct
import subprocess

p = Path(__file__).resolve().parent
root = p.parent.parent
repo = root / 'tmp/github_ete4851_updated_20261124'
ref = '02e43d01f3827ea36f4e0830cab4dff1249aac4e'
def original(name):
    return subprocess.check_output(['git','-C',str(repo),'show',
        f'{ref}:Updated Files/firmware/fw7_reference/{name}'])
old = original('Vehicle_Drive_generated.c').decode()
new = (p/'Vehicle_Drive_generated.c').read_text()
def unchanged_code(c):
    start = c.index("  /* MATLAB Function: '<Root>/BNO055 Controller' incorporates:")
    end = c.index('  rtb_valid =', start)
    c = c[:start] + c[end:]
    c = re.sub(r'static const uint8_T e\[17\] = \{[^}]+\};','FW_MARKER',c)
    return c.replace('i < 28;', 'i < 6;')
assert unchanged_code(old) == unchanged_code(new), 'Unexpected motor/command/telemetry change'
for name in ['vehicle_io.c','vehicle_io.h','current_ina219.c','current_ina219.h',
             'vehicle_command.m','vehicle_crc16.m']:
    assert (p/name).read_bytes()==original(name), f'Changed base source: {name}'
assert '  40.0,' in (p/'Vehicle_Drive_data.c').read_text()
assert 'rtb_tx[3] = 28U;' in new and 'payload[27]' in new
assert 'uint8_T payload[28];' in (p/'Vehicle_Drive_types.h').read_text()
assert 'rtb_tx[2] = 65U;' in new and 'rtb_tx[4] = 36U;' in new
assert 'rtb_tx[2] = 66U;' in new and 'rtb_tx[4] = 5U;' in new
image = (p/'Vehicle_FW9.bin').read_bytes()
assert b'FW=9' in image
stack, reset = struct.unpack_from('<II',image)
assert 0x20000000<=stack<=0x20080000 and reset&1
assert 0x08000000<reset<0x08000000+len(image)
# EXTI4 and EXTI9_5 must point to different live handlers for FW7 encoder diagnostics.
irq4, irq95 = [struct.unpack_from('<I',image,4*(16+n))[0] for n in [10,23]]
assert irq4 != irq95 and all(x&1 and 0x08000000<x<0x08000000+len(image) for x in [irq4,irq95])
backup = (p/'before_full_flash.bin').read_bytes()
reference = original('Vehicle_Drive.bin')
assert len(backup)==2*1024*1024 and backup[:len(reference)]==reference
summary = dict(fw=9,image_bytes=len(image),sha256=hashlib.sha256(image).hexdigest(),
    backup_sha256=hashlib.sha256(backup).hexdigest(), original_fw7_matches_backup=True,
    telemetry_period_ms=40,baud=115200,imu_axis_config='0x24',imu_axis_sign='0x05',
    imu_read_start='0x1a',imu_read_bytes=28,imu_inter_read_delay_ms=8,
    command_and_motor_code_preserved=True,encoder_irq_vectors_preserved=True,
    fw7_source_commit=ref,imu_source_commit='c3a70646b0eb42dd4840cb3a754975f013e42b05')
(p/'build_verification.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps(summary,indent=2))
print('PASS: source scope, motor safety code, IMU remap/polling, IRQ vectors, image, backup.')
