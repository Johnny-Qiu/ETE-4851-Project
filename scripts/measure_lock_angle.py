#!/usr/bin/env python3
"""Infer equivalent steering lock from the OUTER FRONT WHEEL CENTRE track.

Ideal no-slip bicycle geometry; opposite-phase assumes equal front/rear angles.
Measure the track centreline, not the outside tire edge or the chassis envelope.
The resulting angle is an equivalent axle angle, not the outer wheel's own angle.
"""
import argparse
import json
import math
from pathlib import Path

DEFAULT_GEOMETRY = Path(__file__).resolve().parents[1] / 'johnny/config/robot_geometry.json'
MODES = ('front-only', 'opposite-phase')


def positive(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError(name + ' must be finite and positive')
    return value


def effective_length(wheelbase, mode):
    positive(wheelbase, 'wheelbase')
    if mode not in MODES:
        raise ValueError('mode must be front-only or opposite-phase')
    return wheelbase if mode == 'front-only' else wheelbase / 2


def angle_to_radius(angle_deg, wheelbase, mode):
    """Radius to rear-axle centre (front-only) or car centre (opposite-phase)."""
    positive(angle_deg, 'lock angle')
    if angle_deg >= 90:
        raise ValueError('lock angle must be less than 90 degrees')
    return effective_length(wheelbase, mode) / math.tan(math.radians(angle_deg))


def radius_to_angle(radius, wheelbase, mode):
    positive(radius, 'reference radius')
    return math.degrees(math.atan2(effective_length(wheelbase, mode), radius))


def angle_to_outer_diameter(angle_deg, wheelbase, track, mode):
    positive(track, 'track')
    radius = angle_to_radius(angle_deg, wheelbase, mode)
    return 2 * math.hypot(effective_length(wheelbase, mode), radius + track / 2)


def measure(diameter, wheelbase, track, mode):
    positive(diameter, 'outer front wheel track diameter')
    positive(track, 'track')
    arm = effective_length(wheelbase, mode)
    outer = diameter / 2
    if outer <= math.hypot(arm, track / 2):
        raise ValueError('diameter is too small for this geometry/mode and a lock below 90 degrees')
    # Outer-wheel circle: (D/2)^2 = arm^2 + (reference_radius + track/2)^2.
    radius = outer * math.sqrt((1 - arm / outer) * (1 + arm / outer)) - track / 2
    angle = radius_to_angle(radius, wheelbase, mode)
    centre = math.hypot(radius, wheelbase / 2) if mode == 'front-only' else radius
    return dict(lock_angle_deg=angle, mode_reference_radius_m=radius,
                vehicle_center_radius_m=centre,
                nav2_opposite_phase_min_turning_radius_m=angle_to_radius(angle, wheelbase, 'opposite-phase'))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('diameter_m', type=float, help='full-lock outer FRONT wheel track-centre diameter in metres')
    parser.add_argument('--mode', required=True, choices=MODES, help='opposite-phase means symmetric front/rear 4WS')
    parser.add_argument('--geometry', type=Path, default=DEFAULT_GEOMETRY, help='shared robot_geometry.json')
    parser.add_argument('--write', action='store_true', help='store ONLY steering_lock_angle_deg in the shared JSON')
    args = parser.parse_args(argv)
    try:
        path = args.geometry.expanduser().resolve(strict=True)
        data = json.loads(path.read_text(encoding='utf-8-sig'))
        result = measure(args.diameter_m, data['wheelbase_m'], data['track_width_m'], args.mode)
        print(f"Equivalent lock angle: {result['lock_angle_deg']:.6f} deg")
        reference = 'rear axle centre' if args.mode == 'front-only' else 'vehicle centre'
        print(f"Measured-mode reference radius ({reference}): {result['mode_reference_radius_m']:.6f} m")
        print(f"Vehicle-centre path radius in measured mode: {result['vehicle_center_radius_m']:.6f} m")
        print(f"Minimum turning radius for Nav2 opposite-phase 4WS: {result['nav2_opposite_phase_min_turning_radius_m']:.6f} m")
        print('Ideal no-slip estimate; track centreline required. No hardware accessed.')
        if args.write:
            data['steering_lock_angle_deg'] = result['lock_angle_deg']
            path.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n', encoding='utf-8')
            print('Wrote steering_lock_angle_deg to ' + str(path))
        else:
            print('Read-only: use --write to save this measurement.')
    except (OSError, ValueError, KeyError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()