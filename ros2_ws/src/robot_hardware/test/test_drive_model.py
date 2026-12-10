

def test_crab_locks_from_setup_or_the_geometry_lock():
    """2026-12-10: the re-tuned per-axle / per-direction crab locks come from drive_setup.json, else the one lock."""
    import math
    from robot_hardware.drive_model import crab_locks_deg
    assert crab_locks_deg({}, math.radians(15.84)) == [15.84]
    assert crab_locks_deg({'crab_locks_deg': {'left': {'front': 14.2, 'rear': -13.9}, 'right': [15.1, 16.0]}},
                          math.radians(15.84)) == [13.9, 14.2, 15.1, 16.0]
    assert crab_locks_deg({'crab_locks_deg': {'note': 'x', 'bad': 90}}, math.radians(15.84)) == [15.84]
