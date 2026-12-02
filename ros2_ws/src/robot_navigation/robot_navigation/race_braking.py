"""Lens-referenced tape distance -> tire-edge brake trigger; no actuation.

Use the camera facing the direction of travel. A recessed lens reaches the tape
AFTER the leading tire edge. Therefore compare tape_distance_m against
stopping_distance_m + lens_to_edge_m (+ an optional clearance margin), rather
than adding the gap to the measured tape distance, which would brake too late.
Rear geometry must be resolved before a race runner uses this helper.
"""
import math


def _number(value, name, nonnegative=True):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f'{name} must be a finite measured/configured distance')
    if nonnegative and value < 0:
        raise ValueError(f'{name} must be nonnegative')
    return float(value)


def brake_trigger_distance_m(stopping_distance_m, lens_to_edge_m, margin_m=0.):
    return (_number(stopping_distance_m, 'stopping_distance_m')
            + _number(lens_to_edge_m, 'lens_to_edge_m')
            + _number(margin_m, 'margin_m'))


def tape_braking_decision(tape_distance_m, stopping_distance_m, camera, margin_m=0.):
    tape = _number(tape_distance_m, 'tape_distance_m', nonnegative=False)
    gap = _number(camera['lens_to_edge_m'], 'lens_to_edge_m')
    trigger = brake_trigger_distance_m(stopping_distance_m, gap, margin_m)
    return {'should_brake': tape <= trigger, 'lens_to_tape_m': tape,
            'edge_to_tape_m': tape - gap, 'lens_to_edge_m': gap,
            'lens_brake_trigger_m': trigger}
