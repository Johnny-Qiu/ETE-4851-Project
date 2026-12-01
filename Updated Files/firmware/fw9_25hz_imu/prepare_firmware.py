"""Rebuild the preserved FW7 C implementation, retaining encoder diagnostics."""
from pathlib import Path
import re
import subprocess

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
REPO = ROOT / 'tmp/github_ete4851_updated_20261124'
BASE = ROOT / 'outputs/vehicle_drive/Vehicle_Drive_ert_rtw'
FW7_REF = '02e43d01f3827ea36f4e0830cab4dff1249aac4e'
IMU_REF = 'c3a70646b0eb42dd4840cb3a754975f013e42b05'

def git_file(ref, path):
    return subprocess.check_output(['git', '-C', str(REPO), 'show', f'{ref}:{path}'])

for name in ['Vehicle_Drive_generated.c', 'vehicle_io.c', 'vehicle_io.h',
             'current_ina219.c', 'current_ina219.h', 'vehicle_command.m',
             'vehicle_crc16.m', 'test_vehicle_protocol.m', 'vehicle_text.m']:
    (HERE / name).write_bytes(git_file(FW7_REF, 'Updated Files/firmware/fw7_reference/' + name))
for name in ['Vehicle_Drive.h', 'Vehicle_Drive_types.h', 'Vehicle_Drive_private.h',
             'Vehicle_Drive_data.c', 'MW_target_hardware_resources.h']:
    (HERE / name).write_bytes((BASE / name).read_bytes())
for name in ['bno055_controller.m', 'test_motor_imu.m', 'bno055_text.m']:
    (HERE / name).write_bytes(git_file(IMU_REF, 'Updated Files/firmware/motor_imu/' + name))

# Telemetry must be fed by fresh IMU acquisitions as well as fresh encoders.
# UART responses and the calibration transaction add to this inter-poll delay.
p = HERE / 'bno055_controller.m'
m = p.read_text().replace("zeros(1,6,'uint8')", "zeros(1,28,'uint8')")
m = m.replace('expected = 6;', 'expected = 28;')
m = m.replace('s.stage == 1 || s.stage == 9 || s.stage == 10', 's.stage == 1 || s.stage == 9')
m = m.replace('s = succeeded(s, 10, 2);\n                elseif s.stage == 10\n                    s.cal = s.payload(1);\n                    s = succeeded(s, 9, 40);',
              's.cal = s.payload(28);\n                    s = succeeded(s, 9, 8);')
m = m.replace('[170 1 26 6]', '[170 1 26 28]').replace('% heading, roll, pitch', '% contiguous Euler through CALIB_STAT, one transaction')
m = m.replace('[170 0 66 1 3]', '[170 0 66 1 5]')
m = m.replace('8 NDOF, 9 Euler, 10 calibration.', '8 NDOF, 9 contiguous Euler through calibration read (28 bytes).')
m = m.replace('Placement P4 =', 'Placement P7 =').replace('0x03 (Y and Z negated: flipped about the sensor X axis)', '0x05 (X and Z negated: flipped about the sensor Y axis)')
m = m.replace('% heading then reads 180 deg off a compass, use P7 (0x24 / 0x05, flipped about Y). P1 (0x24 / 0x00) = default.', '% 2026-11-30 hand checks: P4 read north=179.4 and west=87.0, so use P7 to align sensor X with the nose.')
m = m.replace('placement P4, upside down', 'placement P7, upside down').replace('0x03 (Y, Z negated)', '0x05 (X, Z negated)')
m = m.replace('flipped about the sensor Y axis). If the', 'flipped about the sensor Y axis).')
p.write_text(m, newline='\n')
p = HERE / 'test_motor_imu.m'
m = p.read_text().replace('uint8([187 6 184 7 56 255 212 2])',
                         'uint8([187 28 184 7 56 255 212 2 zeros(1,21) 255])')
m = m.replace('uint8([170 0 66 1 3])', 'uint8([170 0 66 1 5])')
p.write_text(m, newline='\n')
p = HERE / 'Vehicle_Drive_types.h'
p.write_text(p.read_text().replace('uint8_T payload[6];', 'uint8_T payload[28];'), newline='\n')

p = HERE / 'Vehicle_Drive_generated.c'
c = p.read_text()
# Only touch the BNO055 state machine; keep the command engine bit-for-bit source-identical.
start = c.index("  /* MATLAB Function: '<Root>/BNO055 Controller' incorporates:")
end = c.index('  rtb_valid =', start)
engine = c[start:end]
engine = re.sub(r'(s_l\.stage\s*(?:==|<=|=)\s*)([678])\.0',
                lambda m: m[1] + str(int(m[2]) + 2) + '.0', engine)
engine = engine.replace('desired == 6.0', 'desired == 8.0')
assert engine.count('Vehicle_Drive_DW.s_l.delay = 40.0;') == 1
engine = engine.replace('ttl = 6;', 'ttl = 28;')
engine = engine.replace('(Vehicle_Drive_DW.s_l.stage == 10.0)', '(Vehicle_Drive_DW.s_l.stage == 9.0)')
engine = engine.replace('9.0) || (Vehicle_Drive_DW.s_l.stage == 9.0)', '9.0)')
first = engine.index('          Vehicle_Drive_DW.s_l.stage = 10.0;')
last = engine.index('\n        }\n      }\n    } else if ((st1 == 1)', first)
engine = engine[:first] + '''          /* One burst reads Euler through CALIB_STAT, avoiding rapid back-to-back requests. */
          Vehicle_Drive_DW.s_l.cal = Vehicle_Drive_DW.s_l.payload[27];
          Vehicle_Drive_DW.s_l.stage = 9.0;
          Vehicle_Drive_DW.s_l.delay = 8.0;
          Vehicle_Drive_DW.s_l.waiting = false;
          Vehicle_Drive_DW.s_l.timeout = 0.0;
          Vehicle_Drive_DW.s_l.parse = 0.0;
          Vehicle_Drive_DW.s_l.b_index = 0.0;
          Vehicle_Drive_DW.s_l.attempts = 0.0;''' + engine[last:]
engine = engine.replace('rtb_tx[3] = 6U;', 'rtb_tx[3] = 28U;')
needle = '    } else if (Vehicle_Drive_DW.s_l.stage == 8.0) {\n      for (ttl = 0; ttl < 5; ttl++) {\n        rtb_tx[ttl] = g[ttl];'
assert needle in engine
engine = engine.replace(needle, '''    } else if (Vehicle_Drive_DW.s_l.stage == 6.0) {
      /* Bosch P7: no axis swap; confirmed sensor X points toward the rear. */
      rtb_tx[0] = 170U; rtb_tx[1] = 0U; rtb_tx[2] = 65U;
      rtb_tx[3] = 1U; rtb_tx[4] = 36U;
      rtb_count = 5U;
    } else if (Vehicle_Drive_DW.s_l.stage == 7.0) {
      /* Upside down about Y: negate X and Z, proper 180-degree rotation. */
      rtb_tx[0] = 170U; rtb_tx[1] = 0U; rtb_tx[2] = 66U;
      rtb_tx[3] = 1U; rtb_tx[4] = 5U;
      rtb_count = 5U;
    } else if (Vehicle_Drive_DW.s_l.stage == 8.0) {
      for (ttl = 0; ttl < 5; ttl++) {
        rtb_tx[ttl] = g[ttl];''')
c = c[:start] + engine + c[end:]
c = c.replace('for (i = 0; i < 6; i++) {\n      Vehicle_Drive_DW.s_l.payload[i]',
              'for (i = 0; i < 28; i++) {\n      Vehicle_Drive_DW.s_l.payload[i]')
# The FW field is a fixed-width 17-byte ASCII array in generated C.
match = re.search(r'static const uint8_T e\[17\] = \{[^}]+\};', c)
assert match
c = c[:match.start()] + ('static const uint8_T e[17] = { ' +
    ', '.join(f'{ord(x)}U' for x in ' DRIVE=1 FW=9 S1=') + ' };') + c[match.end():]
p.write_text(c, newline='\n')
p = HERE / 'Vehicle_Drive_data.c'
c = p.read_text()
assert c.count('  100.0,') == 1
p.write_text(c.replace('Expression: 100', 'Expression: 40').replace('  100.0,', '  40.0,'), newline='\n')
p = HERE / 'Vehicle_Drive.h'
p.write_text(p.read_text().replace('Expression: 100', 'Expression: 40'), newline='\n')
# Keep MATLAB formatting and tests consistent with the deployed FW marker.
for name in ['vehicle_text.m', 'test_vehicle_protocol.m']:
    p = HERE / name
    p.write_text(p.read_text().replace('FW=2', 'FW=9').replace('FW=7', 'FW=9'), newline='\n')
print('Prepared FW9: 40-ms telemetry, P7 IMU remap, burst IMU polling, retained FW7 diagnostics.')
