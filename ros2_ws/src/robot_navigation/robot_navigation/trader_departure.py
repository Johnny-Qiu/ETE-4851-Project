"""Retunable Trading Post strategy clearance, derived from source geometry.

User confirmed the former0.25m was a strategy target, not a competition rule.
This is a conservative planar forward-turn bound, not a new measurement.
"""
import math
from robot_description.geometry import turning_radius


def departure_policy(geometry,own_size,posts):
    radius=turning_radius(geometry)
    steering_time=geometry.get('steering_center_to_lock_s')
    if type(steering_time) not in (int,float) or not math.isfinite(steering_time) or steering_time<=0:raise ValueError('Measured J6 steering time is required')
    drift=math.radians(max(abs(v) for v in geometry['drive_calibration']['steering_drift_deg_per_5m_range']))/5
    if radius*drift>=1:raise ValueError('Drift envelope exceeds steering authority')
    effective_radius=radius/(1-radius*drift)
    hx,hy=(v/2 for v in own_size);envelope=math.hypot(hx,hy)
    # Existing tag-servo bounds plus explicit strategy buffers/quantization.
    yaw_bound=.12;gap_min=.03;margin=.05;reserve=.015;quantum=.05
    dock_center_min=(hx+gap_min)*math.cos(yaw_bound)-max(p['pocket_depth_m'] for p in posts)
    target=quantum
    for _ in range(20):
        error=yaw_bound+drift*(target+reserve)/math.cos(yaw_bound+drift*target)
        if error>=math.pi/3:raise ValueError('Departure drift/yaw bound is too large')
        # Any quarter-turn advances toward the mouth by at most R*(1+sin(e));
        # the full swept footprint fits in a radius envelope around the base.
        required=effective_radius*(1+math.sin(error))+envelope+margin-dock_center_min+reserve
        updated=round(math.ceil(required/quantum-1e-10)*quantum,8)
        if updated<=target:break
        target=updated
    else:raise ValueError('Clearance bound did not converge')
    physical_bound=(target+reserve)/math.cos(error)
    limit=round(math.ceil(physical_bound/quantum-1e-10)*quantum,8)
    post_radius=max(math.hypot(p['depth_m'],p['width_m']/2) for p in posts)
    tangent=round(math.ceil((max(p['width_m']/2 for p in posts)+envelope+margin)/quantum-1e-10)*quantum,8)
    route_budget=round(math.ceil((math.pi*effective_radius+envelope+margin)/quantum-1e-10)*quantum,8)
    return dict(reverse_target_m=target,reverse_cutoff_m=target-reserve,reverse_limit_m=limit,
        turn_speed_mps=.08,turn_radius_m=radius,turn_angle_rad=math.pi/2,
        turn_stop_lead_rad=.08/radius*2/geometry['telemetry_rate_hz'],stopped_hold_s=steering_time+2/geometry['telemetry_rate_hz'],
        minimum_audited_turn_rad=math.pi/2-.1,route_reverse_limit_m=route_budget,
        staging_reverse_zone_m=2*effective_radius+envelope+margin,
        tangent_distance_m=tangent,tangent_speed_mps=.2,handoff_heading_tolerance_rad=.05,
        handoff_audit_heading_rad=.1,
        handoff_clearance_m=post_radius+envelope+margin,
        footprint_radius_m=envelope,worst_effective_turn_radius_m=effective_radius,
        dock_center_min_m=dock_center_min,heading_error_bound_rad=error,clearance_margin_m=margin,
        authorization='Former0.25m explicitly confirmed as retunable strategy target by user,2026-12-01; geometry/J6 unchanged')
