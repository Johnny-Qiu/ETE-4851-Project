"""Raw IMU check: read the Nucleo telemetry for N seconds (never arms) and print the IMU fields."""
import re, sys, time, serial

PORT = '/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_0671FF575251717867104619-if02'
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 20
s = serial.Serial(PORT, 115200, timeout=0.2, exclusive=True)
t0 = time.time(); last = 0; n = 0; first = None
while time.time() - t0 < secs:
    line = s.readline().decode(errors='replace').strip()
    if not line:
        continue
    n += 1
    if first is None:
        first = line
        print('FIRST LINE:', line[:300], flush=True)
    if time.time() - last >= 0.5:
        f = dict(re.findall(r'(\w+)=([^\s]+)', line))
        keep = {k: f[k] for k in f if k in ('H', 'VALID', 'ERR', 'SYS', 'CAL', 'GZ', 'GYR', 'FW', 'IMU', 'ST', 'Y', 'R', 'P')}
        print('%5.1f s' % (time.time() - t0), keep or line[:200], flush=True)
        last = time.time()
print('lines', n)
