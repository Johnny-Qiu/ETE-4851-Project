

def test_crab_locks_from_setup_or_the_geometry_lock():
    """2026-12-10: the re-tuned per-axle / per-direction crab locks come from drive_setup.json, else the one lock."""
    import math
    from robot_hardware.drive_model import crab_locks_deg
    assert crab_locks_deg({}, math.radians(15.84)) == [15.84]
    assert crab_locks_deg({'crab_locks_deg': {'left': {'front': 14.2, 'rear': -13.9}, 'right': [15.1, 16.0]}},
                          math.radians(15.84)) == [13.9, 14.2, 15.1, 16.0]
    assert crab_locks_deg({'crab_locks_deg': {'note': 'x', 'bad': 90}}, math.radians(15.84)) == [15.84]


def test_crab_locks_per_side_with_the_j40b_rear_scales():
    """J40b (2026-12-10): rear at 0.82 (right) / 0.93 (left) of the front -> travel direction atan((tan f + tan r) / 2)."""
    import math
    from robot_hardware.drive_model import CRAB_REAR_SCALES, crab_locks_deg
    lock = math.radians(17.42)
    r, l = crab_locks_deg({'travel_us': 440, 'rear_axle_max_us': 425}, lock, CRAB_REAR_SCALES)
    assert abs(r - 15.94) < .05 and abs(l - 16.85) < .05
    assert crab_locks_deg({}, lock, (1.0, 1.0)) == [17.42, 17.42]
    capped = crab_locks_deg({'travel_us': 440, 'rear_axle_max_us': 400}, lock, (1.0, 1.0))[0]
    assert capped < 17.42                                  # the rear cap binds at scale 1
