#!/usr/bin/env python3
"""Read the Waveshare UPS HAT (E) battery status over I2C (address 0x2D, bus 1).

  python3 ups_status.py            one reading
  python3 ups_status.py -w 5       repeat every 5 s (Ctrl+C to stop)

Register map: https://www.waveshare.com/wiki/UPS_HAT_(E)_Register
Needs python3-smbus (sudo apt install python3-smbus) and i2c access (i2c group or sudo).
Also used by johnny/drive_dashboard (read_ups).
"""
import argparse
import time

ADDR = 0x2D
CHARGE_STATES = ['standby', 'trickle', 'constant current', 'constant voltage',
                 'pending', 'full', 'timeout', '?']


def open_bus(number=1):
    try:
        from smbus2 import SMBus
    except ImportError:
        from smbus import SMBus
    return SMBus(number)


def u16(b, i):
    return b[i] | (b[i + 1] << 8)


def s16(b, i):
    v = u16(b, i)
    return v - 0x10000 if v & 0x8000 else v


def decode(st, comm, vb, bt, cl):
    """Raw register bytes (0x02, 0x03, 0x10.., 0x20.., 0x30..) -> dict of plain numbers."""
    cur = s16(bt, 2)  # mA, + charging, - discharging
    if st & 0x80:
        mode = 'fast charging' if st & 0x40 else 'charging'
    else:
        mode = 'discharging' if cur < 0 else 'idle'
    return dict(
        percent=u16(bt, 4), volts=u16(bt, 0) / 1000, milliamps=cur, mah_left=u16(bt, 6),
        minutes_to_empty=u16(bt, 8) if cur < 0 else None,
        minutes_to_full=u16(bt, 10) if st & 0x80 else None,
        cells=[u16(cl, i) / 1000 for i in (0, 2, 4, 6)],
        mode=mode, charge_state=CHARGE_STATES[st & 0x07],
        usb_powered=bool(st & 0x20), usb_volts=u16(vb, 0) / 1000,
        usb_milliamps=s16(vb, 2), usb_watts=u16(vb, 4) / 1000,
        comms_ok=(comm & 0x03) == 0x03)


def read_ups(bus):
    return decode(bus.read_byte_data(ADDR, 0x02), bus.read_byte_data(ADDR, 0x03),
                  bus.read_i2c_block_data(ADDR, 0x10, 6), bus.read_i2c_block_data(ADDR, 0x20, 12),
                  bus.read_i2c_block_data(ADDR, 0x30, 8))


def describe(u):
    time_left = (f"~{u['minutes_to_empty']} min to empty" if u['minutes_to_empty'] is not None else
                 f"~{u['minutes_to_full']} min to full" if u['minutes_to_full'] is not None else '')
    lines = [
        f"Battery : {u['percent']:3d} %   {u['volts']:.2f} V   {u['milliamps']:+d} mA   "
        f"{u['mah_left']} mAh left",
        "Cells   : " + '  '.join(f"{c:.3f}" for c in u['cells']) + " V",
        f"State   : {u['mode']} ({u['charge_state']})" + (', ' + time_left if time_left else ''),
        f"USB-C   : {'powered' if u['usb_powered'] else 'not connected'}   "
        f"{u['usb_volts']:.2f} V  {u['usb_milliamps']} mA  {u['usb_watts']:.2f} W",
    ]
    if not u['comms_ok']:
        lines.append("WARNING : HAT internal comms error; numbers may be stale")
    return '\n'.join(lines)


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('-w', '--watch', type=float, metavar='SEC', help='repeat every SEC seconds')
    p.add_argument('--bus', type=int, default=1)
    a = p.parse_args()
    with open_bus(a.bus) as bus:
        while True:
            print(time.strftime('%H:%M:%S'))
            print(describe(read_ups(bus)))
            if not a.watch:
                break
            print()
            time.sleep(a.watch)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
