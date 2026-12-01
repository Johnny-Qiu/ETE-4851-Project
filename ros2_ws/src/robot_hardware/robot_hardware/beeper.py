"""gpioset command lines for the beeper (pure Python, used by beeper_node)."""


def beep_command(chip, line, duration_s, active_high=True, max_duration_s=5.0):
    """The gpioset call for one beep. Duration is clamped to (0, max_duration_s]."""
    d = min(max(float(duration_s), 0.0), max_duration_s)
    if d <= 0:
        return None
    on, off = (1, 0) if active_high else (0, 1)
    return ['gpioset', '-c', chip, '-t', f'{round(d * 1000)}ms,0', f'{line}={on}'], off


def idle_command(chip, line, active_high=True):
    return ['gpioset', '-c', chip, f'{line}={0 if active_high else 1}']
