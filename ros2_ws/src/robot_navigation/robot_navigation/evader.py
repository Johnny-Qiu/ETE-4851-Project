"""Event 3 Evader strategy core. See event_common.py for shared types and geometry.

States: DEPLOY (DEPLOY_ALIGN / DEPLOY_APPROACH for forward-only starts) -> HIDE -> FLEE (FLEE_BACKOUT, FLEE_STALL)
-> DONE.

Rules this follows (STRATEGY.md section 1): whole robot inside one zone; stationary for 1 min from arrival unless
discovered; if undiscovered, leave within 1 min after the stationary minute; win by breaking the plane of the
diagonally opposite zone before 3:00.

Decisions, all tunable in the constructor:
- SCAN (first scan_s at the origin, match start only): collect the cinder blocks the LiDAR tracker reports
  (grey_block tracks with yaw/length/width) and add them to the covers given at construction.
- Hide pose ('shadow' mode): behind each cover, a grid of parking poses (distance behind, lateral offset, heading),
  at least hide_gap from the cover. Each is scored by the fraction of our body (corners plus a 3x3 grid) hidden from
  the Hunter's spawn (spawn_views: the origin and a 1 m ring around it, i.e. its first moves) by the covers, worst
  case over parking
  errors (park_error: 7 cm sideways, 0.1 rad). The last 1.2 m of the approach must be clear, so the car parks
  nose toward the cover; FLEE then starts with FLEE_BACKOUT, reversing straight out backout_m. The best hidden fraction wins;
  distance from the origin and a straight exit only break ties. A cinder block hides us best when its long
  (16 in) face points at the origin. Assumes the Hunter's LiDAR is below the 8 in block height.
- HIDE -> FLEE: in the stationary minute only when discovered (Hunter approaching us for >= 1 s, or within
  close_radius). After it: when discovered, when the best escape route has a time margin over the Hunter of at
  least go_margin_s, when the Hunter has not been seen for unseen_go_s after 1:00 + its start delay, or at the
  leave deadline.
- FLEE route: straight routes, direct or via a side-zone point, to goals inside the safe zone. Each is scored by
  its worst time margin: Hunter time to a route point (minus capture radius) minus our time to it. Worst-case
  pursuit, so it needs no Hunter velocity. Replanned every replan_s, with hysteresis. route_mode 'grid' (default,
  v4): obstacle-aware grid search, see plan_escape.
- FLEE_STALL (v5): when the Hunter is a threat and the escape plan's lead (route_lead) is under stall_enter_m, hold
  behind nearby cover on its far side (or retreat straight away) instead of running into it; break for the zone
  when the lead reaches stall_break_m, when the Hunter is lost, or at the time limit. self.state stays 'FLEE'.
"""
import math
import random

from .event_common import BOUND, Decision, distance, inside, on_block_track, wrap, zone

# Match-day Evader settings per opponent (EVADER_TUNING_LOG.md v10, held-out 5000-5125 with camera fusion: typical
# 93 / 92 % short / tall, strong 39 / 48 %). Exactly the keyword arguments match2d/evader_bench.py --v10 tests
# (rules_experiments.PER + V10, hunter_speed = 1.25 x opponent top speed); test_match2d checks they stay equal.
# 'typical' = slow diff-drive robot (~1 m/s, 12 m sensor), short or tall: park in the open 11-13 m out.
# 'strong_short' / 'strong_tall' = fast robot (~1.35 m/s, 12 m front sensor): hide behind cover even if it is tall.
# 2026-12-08 every LiDAR at 12 m (Johnny 2026-12-06), our car at 1.5 m/s: typical told 6 m 66 / 63 % short / tall ->
# told 12 m (hunter_range) 81 / 84 % (paired 61 vs 15, p < 0.001); strong 48 / 52 % either way (left as it was).
# johnny/test_logs/2026-12-08_event3_lidar12_evader/.
# 2026-12-08 19:40 typical open hides 11-13 -> 12.5-13 m (outside a 12 m LiDAR at its spawn): CoppeliaSim 12 m opponent
# MPPI typical s3-s6: all 8 hides at 11-12 m discovered at 63-64 s, 7 tagged by 77 s; match2d 84.1 vs 82.5 % (p = 0.71).
# leave_mode 'timeline' (profile 'johnny', 2026-12-11): see Evader._timeline_hide.
TIMELINE_GO_S = 120.           # game time to run for the diagonal zone
TIMELINE_SENSE_S = .5          # a Hunter track held this long (5 scans; one-scan grass blips do not count) = sensed
TIMELINE_DODGE_M = 4.          # (dodge, unused since 13:05: sensed = run)
TIMELINE_DODGE_STEP_M = 3.     # dodge distance
TIMELINE_ZONE_MARGIN_M = 1.    # dodge points stay this far inside our zone from both centre lines (whole car in zone)
TIMELINE_BORDER_MARGIN_M = 1.  # ... and this far inside the 100 x 100 ft border
_V8 = dict(wide_routes=True, stealth=True, stall=True, stall_hold_undiscovered=True, stall_min_cover_m=.7,
           stall_retreat=False)
EVADER_PROFILES = {
    'typical': dict(leave_mode='early', hunter_range=12., hunter_speed=1.25, **_V8, cover_hides=False,
                    open_hide_r=(12.5, 13.), max_escape=15., discover_cap_m=-.5, discover_s=.6, hide_pick='random'),
    # Johnny 2026-12-11 (match day): drive to a random open hide (12.5-13 m) at once (no start scan: open hides do not
    # use blocks, so GO = moving), stay still the stationary minute (leave it only if discovered after 1:00, rules),
    # then before 2:00 run for the diagonal zone the moment the Hunter is sensed anywhere, at 2:00 run anyway.
    'johnny': dict(leave_mode='timeline', hunter_range=12., hunter_speed=1.25, **_V8, cover_hides=False,
                   open_hide_r=(12.5, 13.), max_escape=15., discover_cap_m=-.5, discover_s=.6, hide_pick='random',
                   scan_s=0., scan_turn_rad=0., extract_margin_m=2.),
    'strong_short': dict(leave_mode='early', hunter_fov_deg=180., hunter_speed=1.6875, discover_cap_m=-.5,
                         hide_pick='random'),
    'strong_tall': dict(leave_mode='early', hunter_fov_deg=180., hunter_speed=1.6875, discover_cap_m=-.5,
                        discover_s=1., hide_pick='random'),
}


def _box(cover, default_size):
    """Cover as (x, y, yaw, length, width); bare (x, y) gets a conservative square of default_size."""
    if len(cover) >= 5:
        return tuple(float(v) for v in cover[:5])
    return (float(cover[0]), float(cover[1]), 0., default_size, default_size)


def _box_corners(b):
    x, y, yaw, L, W = b
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * a - s * d, y + s * a + c * d) for a, d in ((L / 2, W / 2), (-L / 2, W / 2), (-L / 2, -W / 2), (L / 2, -W / 2))]


def _seg_hits_box(a, b, box, inflate=0.):
    cx, cy, yaw, L, W = box
    R = (L + W) / 2 + inflate   # >= the half diagonal: cheap reject of segments nowhere near the box
    if (a[0] < cx - R and b[0] < cx - R) or (a[0] > cx + R and b[0] > cx + R) or \
            (a[1] < cy - R and b[1] < cy - R) or (a[1] > cy + R and b[1] > cy + R):
        return False
    c, s = math.cos(-yaw), math.sin(-yaw)
    x0, y0 = (a[0] - cx) * c - (a[1] - cy) * s, (a[0] - cx) * s + (a[1] - cy) * c
    x1, y1 = (b[0] - cx) * c - (b[1] - cy) * s, (b[0] - cx) * s + (b[1] - cy) * c
    hx, hy = L / 2 + inflate, W / 2 + inflate
    t0, t1 = 0., 1.
    for p, q in ((x0 - x1, x0 + hx), (x1 - x0, hx - x0), (y0 - y1, y0 + hy), (y1 - y0, hy - y0)):
        if p == 0:
            if q < 0:
                return False
            continue
        r = q / p
        if p < 0:
            t0 = max(t0, r)
        else:
            t1 = min(t1, r)
        if t0 > t1:
            return False
    return True


class Evader:
    def __init__(self, covers=(), speed=1.5, align_radius=None, straight_approach=False,
                 hide_mode='shadow', hide_gap=.15, hide_offset=1.0, unknown_cover_size=.45,
                 scan_s=1.0, spawn_views=((0., 0.),) + tuple((math.cos(i * math.pi / 4), math.sin(i * math.pi / 4)) for i in range(8)),
                 park_error=(.07, .10),
                 car_length=.40, car_width=.30, max_escape=11., escape_weight=-.8,
                 sensor_range=10., threat_radius=4., close_radius=2., go_margin_s=1.5, unseen_go_s=0.,
                 leave_margin_s=5., capture_radius=.8, hunter_speed=None, replan_s=.5, hysteresis_s=.3,
                 route_mode='grid', grid_m=.5, safe_margin_s=1.5, margin_weight=3., exposure_weight=2.,
                 cover_inflate=.5, keep_out_m=1.2, keep_out_cost=3., discover_s=.3, discover_range=8., react_s=.1, turn_radius=.45,
                 backout_speed=.6, backout_max_m=1.2,
                 stall=False, stall_enter_m=.3, stall_break_m=1., stall_moving_m=3., stall_reserve_s=4., stall_memory_s=2.,
                 stall_switch_s=1., stall_away=(2., 3.), stall_hold_undiscovered=False, stall_wall_m=1.5,
                 leave_mode='early', hunter_fov_deg=360., blind_margin_deg=20.,
                 stall_rings=(.8, 1.3, 2.), stall_exposure_weight=1.5, stall_goal_weight=.15, stall_hold_m=.35,
                 park_accept_m=.3, park_accept_hidden=.05, settle_s=45.,
                 pocket_hide=False, pockets=(), pocket_gap=.03, pocket_stage_m=1.6, pocket_side_m=1.0, pocket_speed=.25,
                 pocket_k_lat=3., pocket_k_yaw=2., pocket_exit_m=.6, pocket_exit_speed=.8,
                 wide_routes=False, wide_wall_m=.8, stealth=False, hunter_range=None, stealth_weight=6.,
                 hunter_cam_range_m=0., hunter_cam_fov_deg=90.,
                 chase_range=8., chase_memory_s=2., stall_min_cover_m=0., stall_cluster_m=.8, stall_retreat=True,
                 block_fit=True, block_size=(.4064, .2032), block_long_min=.28, block_short_max=.22,
                 scan_turn_rad=math.pi, scan_turn_speed=.4, scan_turn_max_s=8., extract_margin_m=0.,
                 hide_pick='best', hide_pick_margin=.15, hide_seed=None,
                 cover_hides=True, discover_cap_m=None, open_hide_r=(), open_hide_step_deg=7.5, open_hide_clear_m=1.,
                 blocks=(), block_margin_m=.1, discover_min_speed=.25, discover_close_m=.25, deploy_speed=None,
                 flee_away_deg=0., flee_away_m=2.5, flee_away_hold_s=3., flee_away_angles_deg=(90., 135.),
                 open_hide_turn_deg=0., flee_rollout=False, rollout_speeds=(1.35,), rollout_keep=.15,
                 rollout_own_speed=None):
        # hide_mode 'shadow' (scored poses behind covers, see module doc) or 'radial' (original: hide_offset m
        # beyond the cover centre, facing the origin). hide_gap: min footprint-to-cover clearance (Nav2 inflation
        # 0.45 m makes the cost high this close, not lethal). unknown_cover_size: square assumed for bare (x, y).
        self.speed = speed
        self.hunter_speed = hunter_speed or speed
        self.car = (car_length, car_width)
        self.sensor_range, self.threat_radius, self.close_radius = sensor_range, threat_radius, close_radius
        self.go_margin_s, self.unseen_go_s, self.leave_margin_s = go_margin_s, unseen_go_s, leave_margin_s
        self.capture_radius, self.replan_s, self.hysteresis_s = capture_radius, replan_s, hysteresis_s
        self.max_escape, self.escape_weight = max_escape, escape_weight
        self.boxes = [_box(c, unknown_cover_size) for c in covers]
        self.spawn_views, self.scan_s, self.scan_until, self.scanned = tuple(spawn_views), scan_s, None, {}
        self.park_error = park_error  # (lateral m, yaw rad) the hide must tolerate: Nav2 goal tolerance
        self.backout_from = None
        # v9 step 0 (EVADER_TUNING_LOG.md): a LiDAR track of a cinder block is the face(s) we can see (centre pulled
        # toward us, size a lower bound, axis along the visible face). block_fit turns it into the real 16 x 8 in
        # box. scan_turn_rad: after the scan_s look, reverse on full lock through this angle at the origin so a
        # front-only LiDAR also sees the blocks behind (0 = off).
        self.block_fit, self.block_size = block_fit, tuple(block_size)
        self.block_long_min, self.block_short_max = block_long_min, block_short_max
        self.scan_turn_rad, self.scan_turn_speed, self.scan_turn_max_s = scan_turn_rad, scan_turn_speed, scan_turn_max_s
        self.scan_turn = None   # [last yaw, turned so far, start time]
        self.scan_at_start = False
        # v4 (see docs/EVADER_TUNING_LOG.md): fast reaction, steering backout, obstacle-aware grid escape planner.
        self.route_mode, self.grid_m, self.safe_margin_s = route_mode, grid_m, safe_margin_s
        self.margin_weight, self.exposure_weight, self.cover_inflate = margin_weight, exposure_weight, cover_inflate
        self.keep_out_m, self.keep_out_cost = keep_out_m, keep_out_cost  # s per grid step within the Hunter's reach
        self.discover_s, self.discover_range, self.react_s = discover_s, discover_range, react_s
        self.turn_radius, self.backout_speed, self.backout_max_m = turn_radius, backout_speed, backout_max_m
        self.hide_mode, self.hide_gap, self.hide_offset = hide_mode, hide_gap, hide_offset
        # v5 STALL (see docs/EVADER_TUNING_LOG.md): when no escape beats the Hunter, hold behind cover and break later.
        self.stall, self.stall_enter_m, self.stall_break_m = stall, stall_enter_m, stall_break_m
        self.stall_switch_s, self.stall_away, self.stall_moving_m = stall_switch_s, tuple(stall_away), stall_moving_m
        self.stall_hold_undiscovered = stall_hold_undiscovered   # park at a hold point before being discovered
        self.stall_wall_m = stall_wall_m   # hold points at least this far inside the boundary (retreats ran out)
        # v6: 'early' (v4: after the stationary minute leave when a route is open / the Hunter is not in view /
        # within threat_radius) or 'patient' (stay until discovered or the leave deadline; for opponents with
        # weaker sensing). Chosen per opponent before the match.
        if leave_mode not in ('early', 'patient', 'timeline'):
            raise ValueError(leave_mode)
        self.leave_mode = leave_mode
        # extract_margin_m (2026-12-11 Evader round, Johnny): plan to and stop only this far inside the diagonal zone on
        # BOTH axes. 13:35 the car stopped 7-13 cm past the corner by its own odometry and was short of the zone for
        # the referee (~2.5 % odometry error over ~30 m). 0 = the old rule (centre just past both centre lines).
        self.extract_margin_m = float(extract_margin_m)
        self.sensed_since = None   # timeline: when the Hunter track was first seen in a row
        # v6: the opponent's sensor field of view (360 = sees all round). With a forward-only Hunter we leave when
        # it drives away from us (we are in its blind spot) and the escape planner does not count route points
        # outside its view as exposed. Its heading comes from its track velocity.
        self.hunter_fov_deg, self.blind_margin_deg = hunter_fov_deg, blind_margin_deg
        self.hunter_heading = None   # (time, yaw) from the last moving track
        self.stall_reserve_s, self.stall_memory_s, self.stall_rings = stall_reserve_s, stall_memory_s, tuple(stall_rings)
        self.stall_exposure_weight, self.stall_goal_weight, self.stall_hold_m = stall_exposure_weight, stall_goal_weight, stall_hold_m
        self.stalling, self.stall_goal, self.stall_score, self.stall_reason = False, None, None, None
        self.stall_count, self.stall_s, self.stall_since = 0, 0., None
        self.flee_margin = None      # escape margin at the moment HIDE ended (for the scorecard subset)
        self.route_margin_s = None   # margin of the current escape plan
        self.route_lead_m = None     # our lead on the current escape plan (see route_lead)
        # v7 deployment fallback (seed 5080: Nav2 stand-in parked 4 cm off but 9 deg off the hide yaw, backed off
        # and retried for 54 s, then DONE = rule loss). Accept a near pose that hides as well (within
        # park_accept_m, hidden share >= goal - park_accept_hidden); from settle_s on, accept any stopped pose
        # whose whole footprint is in one zone.
        self.park_accept_m, self.park_accept_hidden, self.settle_s = park_accept_m, park_accept_hidden, settle_s
        # v7 pocket hide (Johnny's idea, EVADER_TUNING_LOG.md v7): reverse into a post's 16 x 8 in pocket, nose out.
        # pockets = (x, y, outward yaw) of each pocket's back face midpoint (config/event_posts.json centre +
        # outward). Deploy: forward to a staging pose pocket_stage_m out, facing outward, then reverse in on the
        # pocket axis (real car: rear camera on the back-wall tag gives the same along/lateral/yaw errors).
        # Flee: straight out pocket_exit_m first, then the normal escape planner.
        self.pocket_hide, self.pockets = pocket_hide and bool(pockets), [tuple(map(float, p)) for p in pockets]
        self.pocket_gap, self.pocket_stage_m, self.pocket_speed = pocket_gap, pocket_stage_m, pocket_speed
        self.pocket_k_lat, self.pocket_k_yaw = pocket_k_lat, pocket_k_yaw
        self.pocket_exit_m, self.pocket_exit_speed = pocket_exit_m, pocket_exit_speed
        self.pocket, self.pocket_staged, self.pocket_exit_from = None, False, None
        self.pocket_side_m, self.pocket_side_done = pocket_side_m, False
        # v8 wide routes (Johnny: the Hunter is blind at spawn and does not know our zone, so a longer route around
        # the outside can be safer than the diagonal through the centre): the escape planner searches the whole
        # field (wide_wall_m inside the boundary) instead of a box spanning us and the near corner of the safe zone.
        self.wide_routes, self.wide_wall_m = wide_routes, wide_wall_m
        # v8 stealth: until the Hunter is chasing us (seen within chase_range with its velocity pointed at us, in
        # the last chase_memory_s), score escape steps by exposure to its sensor (hunter_range, its view, cover)
        # at stealth_weight s per s, not by the race margin: a blind Hunter cannot race us to a route it has
        # not seen. Once it chases, the v4 race-margin cost is used again.
        self.stealth, self.stealth_weight = stealth, stealth_weight
        self.hunter_range = hunter_range or sensor_range
        # strong stereo robot (2026-12-09): > 0 = a point inside this range and the camera cone counts as exposed even
        # behind cover (its high camera sees over the 8 in blocks). 0 = off (today).
        self.hunter_cam_range_m, self.hunter_cam_fov_deg = hunter_cam_range_m, hunter_cam_fov_deg
        # v8 juke + re-hide (Johnny: stopping to hide on the way to the safe zone is allowed): v5 stall restricted
        # to cover big enough to break line of sight around (longest side >= stall_min_cover_m: the U posts, or
        # blocks whose centres are within stall_cluster_m of each other, taken as one box), optionally without
        # the open-field retreats. Use with stall=True, stall_hold_undiscovered=True.
        self.stall_min_cover_m, self.stall_cluster_m, self.stall_retreat = stall_min_cover_m, stall_cluster_m, stall_retreat
        self.chase_range, self.chase_memory_s, self.chased_at, self._now = chase_range, chase_memory_s, None, 0.
        # v9 (Event 3 pinwheel rules 2026-12-06): on a fixed, announced field the best-scoring hide is the same every
        # match, so a Hunter whose search passes it always wins. hide_pick 'random': take the best pose per cover,
        # keep covers scoring within hide_pick_margin of the best, pick one at random (hide_seed: None = OS entropy).
        if hide_pick not in ('best', 'random'):
            raise ValueError(hide_pick)
        self.hide_pick, self.hide_pick_margin, self.hide_seed = hide_pick, hide_pick_margin, hide_seed
        self.hide_rng = random.Random(hide_seed)
        # 2026-12-07 tall opponents: cover_hides=False when the opponent's sensor is above 8 in (it sees over the
        # cinder blocks and the U posts, all 8 in): no cover conceals us, so exposure is range + view only and the
        # hide is not scored by cover. discover_cap_m: in the stationary minute, only a Hunter within its own
        # sensor range + this margin can have discovered us (a camera-only track far out has a noisy velocity, and
        # moving before we are discovered loses on the rules). None = off.
        self.cover_hides, self.discover_cap_m = cover_hides, discover_cap_m
        # 2026-12-08 (CoppeliaSim C2 simple_evader_typical_seed04_opp17, FLEE at 60.5 s while the scripted Hunter
        # stood still at the origin): in the stationary minute "heading at us" also needs a real approach, i.e. a
        # track speed >= discover_min_speed and the range to it closed by >= discover_close_m since it first pointed
        # at us. A still Hunter's track takes our odometry creep (0.08 m/s after the stop pulse) as its own velocity,
        # pointed at us, at a constant range (repro: johnny/test_logs/2026-12-08_evader_early_flee/repro.py).
        self.discover_min_speed, self.discover_close_m = discover_min_speed, discover_close_m
        self.discovery_from = None   # range to the Hunter when its track first pointed at us
        self.open_hide_r, self.open_hide_step_deg = tuple(open_hide_r), open_hide_step_deg
        self.open_hide_clear_m = open_hide_clear_m
        # 2026-12-09 open_hide_turn_deg (deg, 0 = off, face the origin): park an open hide turned this far from the
        # origin toward the nearer side zone, i.e. already pointing along the escape. Facing the origin, the forward-only
        # car starts its flee by driving at a Hunter that comes from the centre (match2d strong_hybrid: 13 of 33 losses
        # were hit within 4 s of FLEE). Keep it under 90 minus some margin: the front 180 deg LiDAR must still see the
        # centre.
        self.open_hide_turn_deg = open_hide_turn_deg
        # 2026-12-08 (CoppeliaSim C2, typical 0/12 and strong 0/6): the car's LiDAR tracker never sets grey_block
        # (that needs the camera), so every cinder-block face in view came through as a still "Hunter" track. Typical
        # (open hide 11-13 m out facing the origin, a block ~5-6 m ahead): a route never "open" past it, so HIDE lasted
        # until the real Hunter found us (9 hits) or the leave deadline (2 timeouts). Strong (nose-in at a block): the
        # block 0.4-0.6 m away = "Hunter within 2 m", FLEE during deployment. A track on a known block (blocks: the
        # drawn layout, or both coin-flip layouts; plus every cover we know) grown by block_margin_m is never the
        # Hunter (hunter.py c7e46d4 does the same for its targets).
        self.blocks, self.block_margin_m = [tuple(float(v) for v in b[:5]) for b in blocks], block_margin_m
        # Still tracks (event_common.on_block_track, grass 12-11): 0.45 m, not the Hunter's 0.6, so a Hunter stopped
        # ~0.5 m beside a block stays the Hunter (test_a_hunter_beside_a_block_is_still_the_hunter).
        self.block_still_margin_m = .45
        self._edges = {}
        self.hide, self.hide_yaw = self._choose_hide(hide_mode, hide_gap, hide_offset)
        self.hidden = self.hidden_fraction(*self.hide, self.hide_yaw)
        self._apply_pocket()
        self.home = zone(self.hide)
        self.state = 'DEPLOY'
        self.arrive = None
        # Arrival (HIDE, the stationary minute starts) only after arrive_still_s at rest: CoppeliaSim C2 2026-12-08,
        # simple and MPPI, the car still rocked from the stop pulse when HIDE was declared on the first slow tick and
        # the referee called movement in the stationary minute (seed 1). Strategy margin, not a measurement.
        self.arrive_still_s = 0.   # event_node sets 0.4 s for the car and the simulator
        self.still_since = None
        self.last_route = -math.inf
        self.route = []
        self.route_score = -math.inf
        self.discovery_since = None
        self.approach_s = 0.
        self.flee_reason = None
        self.last_hunter = None   # (time, x, y)
        self.align_radius = align_radius
        self.align_goal = None
        self.align_active = False
        self.align_done = align_radius is None
        self.approach_done = align_radius is None or not straight_approach
        # deploy_speed (m/s): the speed limit for the drive to the hide (DEPLOY); None = event_node's default 1.0.
        # DEPLOY_ALIGN 0.4 / DEPLOY_APPROACH 0.6 and forward-only QA (straight_approach, 0.4) keep their own limits.
        self.straight_approach = straight_approach
        self.deploy_speed_limit = .4 if straight_approach else deploy_speed
        # T5 flee_away_deg (deg, 0 = off): on the FIRST flee route, if its first leg points within this angle of the
        # Hunter's bearing (the forward-only car would drive into a Hunter coming straight down our centreline:
        # CoppeliaSim s4/s7/s13/s16 lost at 6-11 deg, wins at 32-47 deg), first drive to a side waypoint flee_away_m
        # out at the Hunter bearing +-flee_away_angles_deg (inside the field, clear of covers, the side with the lower
        # plan_escape cost) and hold it (no replan) until within 0.5 m or flee_away_hold_s.
        self.flee_away_deg, self.flee_away_m, self.flee_away_hold_s = flee_away_deg, flee_away_m, flee_away_hold_s
        self.flee_away_angles = tuple(flee_away_angles_deg)
        self.flee_away_tried = False
        self.flee_away = None        # (waypoint, hold until) while the side leg is held
        # 2026-12-09 flee_rollout (off): once the Hunter has discovered us, pick the escape by simulating the chase
        # (flee_rollout.py) against pursuers of rollout_speeds m/s instead of plan_escape, without FLEE_STALL. While we
        # do not see the Hunter (our rear is blind) its last track is moved on as a pursuer.
        self.flee_rollout, self.rollout_keep = flee_rollout, rollout_keep
        self.rollout_speeds = (rollout_speeds,) if isinstance(rollout_speeds, (int, float)) else tuple(rollout_speeds)
        self.rollout_own_speed = rollout_own_speed or speed   # our real top speed when the follower caps it lower
        self.belief = None           # (time, (x, y, yaw, v)) of the Hunter
        self.rollout_on = False

    # ------------------------------------------------------------------ hide spot
    def _pose_ok(self, x, y, yaw):
        fp = _box_corners((x, y, yaw, *self.car))
        if any(not inside(p, .5) for p in fp):
            return False
        if len({(p[0] > 0, p[1] > 0) for p in fp}) != 1 or min(min(abs(p[0]), abs(p[1])) for p in fp) < .25:
            return False  # whole robot inside one zone, with margin
        if abs(x) + abs(y) + .6 > self.max_escape:
            return False
        return not any(_seg_hits_box(fp[i], fp[(i + 1) % 4], b, .05) for b in self.boxes for i in range(4))

    def body_points(self, x, y, yaw):
        L, W = self.car
        c, s_ = math.cos(yaw), math.sin(yaw)
        local = [(a * L / 2, d * W / 2) for a in (-1, 0, 1) for d in (-1, 0, 1)]
        local += [(a * L / 2 * .999, d * W / 2 * .999) for a in (-1, 1) for d in (-1, 1)]
        return [(x + c * a - s_ * d, y + s_ * a + c * d) for a, d in local]

    def hidden_fraction(self, x, y, yaw, views=None):
        """Share of (spawn viewpoint, body point) rays blocked by a cover."""
        if not self.cover_hides:
            return 0.
        views = views or self.spawn_views
        pts = self.body_points(x, y, yaw)
        blocked = sum(any(_seg_hits_box(v, p, b) for b in self.boxes) for v in views for p in pts)
        return blocked / (len(views) * len(pts))

    def robust_hidden(self, x, y, yaw):
        """Worst hidden fraction over parking errors (sideways to the origin ray, and heading)."""
        dl, dy = self.park_error
        r = math.hypot(x, y) or 1.
        nx, ny = -y / r, x / r
        poses = [(x, y, yaw), (x + nx * dl, y + ny * dl, yaw), (x - nx * dl, y - ny * dl, yaw),
                 (x, y, yaw + dy), (x, y, yaw - dy)]
        return min(self.hidden_fraction(*p) for p in poses)

    def approach_clear(self, x, y, yaw, length=1.2, inflate=.25):
        """The last `length` m of a forward approach to this pose (straight along its heading) misses every cover."""
        start = (x - length * math.cos(yaw), y - length * math.sin(yaw))
        return not any(_seg_hits_box(start, (x, y), b, inflate) for b in self.boxes)

    def nose_blocked(self, pose, length=.8, inflate=.2):
        ahead = (pose[0] + length * math.cos(pose[2]), pose[1] + length * math.sin(pose[2]))
        return any(_seg_hits_box(pose[:2], ahead, b, inflate) for b in self.boxes)

    def _clear_of_covers(self, x, y, yaw, gap):
        fp = _box_corners((x, y, yaw, *self.car))
        return not any(_seg_hits_box(fp[i], fp[(i + 1) % 4], b, gap) for b in self.boxes for i in range(4))

    def _shadow_candidates(self, b, gap):
        x, y, yaw, bl, bw = b
        r = math.hypot(x, y)
        if r < 1.:
            return []
        ux, uy = x / r, y / r                       # ray from the origin through the cover
        ray = math.atan2(uy, ux)
        yaws = {round(wrap(a), 4) for a in (ray, ray + math.pi, ray + math.pi / 2, ray - math.pi / 2,
                                            yaw, yaw + math.pi, yaw + math.pi / 2, yaw - math.pi / 2)}
        out = []
        for hy in yaws:
            for lat in (-.15, -.075, 0., .075, .15):
                for back in [.2 + .05 * i for i in range(17)]:   # first clear pose behind the cover, then two more
                    px, py = x + ux * back - uy * lat, y + uy * back + ux * lat
                    if self._clear_of_covers(px, py, hy, gap):
                        out += [(px + ux * k, py + uy * k, hy) for k in (0., .1, .2)]
                        break
        return out

    def _open_hide(self):
        """Tall opponent (cover_hides=False): no cover conceals us, distance does. Parking spots in the open at
        open_hide_r from the origin (the Hunter's spawn), every open_hide_step_deg, facing the origin so the LiDAR and
        front camera watch the centre. One spot per angle bin; hide_pick 'random' draws among all of them,
        'best' takes the farthest."""
        cands = []
        step = math.radians(self.open_hide_step_deg)
        for r in self.open_hide_r:
            for k in range(int(round(2 * math.pi / step))):
                a = k * step + step / 2
                x, y = r * math.cos(a), r * math.sin(a)
                yaw = math.atan2(-y, -x)
                if self.open_hide_turn_deg:
                    side = (-x, 0.) if abs(x) < abs(y) else (0., -y)   # across the nearer axis
                    left = math.cos(yaw) * side[1] - math.sin(yaw) * side[0] > 0
                    yaw = wrap(yaw + math.radians(self.open_hide_turn_deg if left else -self.open_hide_turn_deg))
                if self._pose_ok(x, y, yaw) and self._clear_of_covers(x, y, yaw, self.open_hide_clear_m):
                    cands.append((r, (x, y), yaw))
        if not cands:
            return None
        if self.hide_pick == 'random':
            prev = getattr(self, 'hide', None)
            near = [c for c in cands if prev is not None and math.dist(c[1], prev) < 1.]
            pick = min(near, key=lambda c: math.dist(c[1], prev)) if near else self.hide_rng.choice(cands)
        else:
            pick = max(cands, key=lambda c: c[0])
        return pick[1], pick[2]

    def _choose_hide(self, mode, gap, offset):
        if not self.cover_hides and self.open_hide_r:
            out = self._open_hide()
            if out is not None:
                return out
        cands = []
        for i, b in enumerate(self.boxes):
            x, y = b[0], b[1]
            if mode == 'radial':
                n = math.hypot(x, y)
                if n:
                    cands.append((i, x + offset * x / n, y + offset * y / n, math.atan2(-y, -x)))
            else:
                cands += [(i, *c) for c in self._shadow_candidates(b, gap)]
        best, per_cover = None, {}
        for i, x, y, yaw in cands:
            if not self._pose_ok(x, y, yaw) or (mode != 'radial' and not self.approach_clear(x, y, yaw)):
                continue
            hidden = 1. if mode == 'radial' else self.robust_hidden(x, y, yaw)
            # Tie-breaks only: a little for distance (Hunter arrives later), a little for a heading that leaves
            # sideways or toward the safe zone instead of straight back into the cover.
            out = math.atan2(y, x)
            exit_ok = 1. - abs(math.cos(wrap(yaw - out)))
            # escape_weight -0.8 -> +0.08 per m from the origin: a farther shadow survives more Hunter movement
            # (sim: 11.7 % -> 19-21 % Evader wins); hidden fraction still decides between near-equal distances.
            score = round(hidden, 2) - self.escape_weight * .1 * (abs(x) + abs(y)) + .01 * exit_ok
            if best is None or score > best[0]:
                best = (score, (x, y), yaw)
            if i not in per_cover or score > per_cover[i][0]:
                per_cover[i] = (score, (x, y), yaw)
        if best is not None and self.hide_pick == 'random':
            good = sorted(c for c in per_cover.values() if c[0] >= best[0] - self.hide_pick_margin)
            prev = getattr(self, 'hide', None)   # re-choice after the scan: stay at the cover drawn before it
            near = [c for c in good if prev is not None and math.dist(c[1], prev) < 1.]
            best = min(near, key=lambda c: math.dist(c[1], prev)) if near else self.hide_rng.choice(good)
        if best is None:  # no usable cover: explicit exposed fallback in the inner half, facing the origin
            return (3.5, 3.5), math.atan2(-3.5, -3.5)
        return best[1], best[2]

    def add_scanned_covers(self, tracks, pose=None):
        """Grey-block tracks seen during SCAN become covers (replacing any given cover within 0.3 m)."""
        for t in tracks:
            if t.grey_block:
                box = self.block_from_track(t, pose)
                sure = box[3] != box[4]
                # The same block under another track id (seen again during the scan turn): keep one, preferring a
                # fit whose axis we could tell (not the 16 x 16 in fallback), else the latest.
                dup = [k for k, b in self.scanned.items() if k != t.id and math.hypot(b[0] - box[0], b[1] - box[1]) < .35]
                if dup and not sure and any(self.scanned[k][3] != self.scanned[k][4] for k in dup):
                    continue
                for k in dup:
                    del self.scanned[k]
                self.scanned[t.id] = box

    def block_from_track(self, t, pose=None):
        """Full cinder-block box (x, y, yaw, length, width) from a track that may show only the faces facing us.
        A visible length >= block_long_min is the 16 in face; <= block_short_max the 8 in end (long axis turned
        90 deg); in between we cannot tell, so a 16 x 16 in square. The centre moves away from us along the face
        normal by half the depth we cannot see."""
        if not self.block_fit or pose is None:
            return (t.x, t.y, t.yaw, t.length, t.width)
        L, W = self.block_size
        lo, wo = t.length, t.width
        if lo >= self.block_long_min:
            yaw, size, depth = t.yaw, (L, W), W
        elif lo <= self.block_short_max:
            yaw, size, depth = t.yaw + math.pi / 2, (L, W), L
        else:
            yaw, size, depth = t.yaw, (L, L), L
        nx, ny = -math.sin(t.yaw), math.cos(t.yaw)          # face normal
        if nx * (t.x - pose[0]) + ny * (t.y - pose[1]) < 0:  # point it away from us
            nx, ny = -nx, -ny
        push = max(0., depth / 2 - wo / 2)
        return (t.x + push * nx, t.y + push * ny, wrap(yaw), *size)

    def _scan_turning(self, o):
        """True while the v9 scan turn is still going (reverse full-lock arc at the origin)."""
        if self.scan_turn_rad <= 0 or not self.scan_at_start or self.straight_approach:
            return False   # off, the match started late (no scan at the origin, see tick), or forward-only QA
        if self.scan_turn is None:
            self.scan_turn = [o.pose[2], 0., self.scan_until]   # time limit counts from the end of the look
        st = self.scan_turn
        st[1] += abs(wrap(o.pose[2] - st[0]))
        st[0] = o.pose[2]
        return st[1] < self.scan_turn_rad - .05 and o.now - st[2] < self.scan_turn_max_s

    def _finish_scan(self):
        if not self.scanned:
            return
        new = list(self.scanned.values())
        self.boxes = [b for b in self.boxes if all(math.hypot(b[0] - n[0], b[1] - n[1]) > .3 for n in new)] + new
        self._edges = {}
        self.hide, self.hide_yaw = self._choose_hide(self.hide_mode, self.hide_gap, self.hide_offset)
        self.hidden = self.hidden_fraction(*self.hide, self.hide_yaw)
        self._apply_pocket()
        self.home = zone(self.hide)

    # ------------------------------------------------------------------ v7 pocket hide
    def _apply_pocket(self):
        """Pocket mode: hide in the pocket nearest the cover hide (keeps the zone choice), nose out."""
        if not self.pocket_hide:
            return
        bx, by, yaw = min(self.pockets, key=lambda p: math.hypot(p[0] - self.hide[0], p[1] - self.hide[1]))
        self.pocket = (bx, by, yaw)
        d = self.pocket_gap + self.car[0] / 2
        self.hide, self.hide_yaw = (bx + d * math.cos(yaw), by + d * math.sin(yaw)), yaw
        self.hidden = self.hidden_fraction(*self.hide, self.hide_yaw)

    def pocket_frame(self, pose):
        """(along, lateral, yaw error) of the car centre in the pocket frame (origin = back face midpoint)."""
        bx, by, yaw = self.pocket
        dx, dy = pose[0] - bx, pose[1] - by
        c, s = math.cos(yaw), math.sin(yaw)
        return dx * c + dy * s, -dx * s + dy * c, wrap(pose[2] - yaw)

    def _pocket_deploy(self, o):
        bx, by, yaw = self.pocket
        target = self.pocket_gap + self.car[0] / 2
        if not self.pocket_staged and not self.pocket_side_done:
            # Via a point beside the U, so the path to the staging pose does not wrap tightly round an arm.
            c, s_ = math.cos(yaw), math.sin(yaw)
            side = 1. if (o.pose[0] - bx) * -s_ + (o.pose[1] - by) * c >= 0 else -1.
            via = (bx + c * (target + .3) - s_ * side * self.pocket_side_m, by + s_ * (target + .3) + c * side * self.pocket_side_m)
            if distance(o.pose, via) < .35:
                self.pocket_side_done = True
            else:
                return Decision('DEPLOY', goal=(*via, yaw), speed_limit=self.deploy_speed_limit)
        if not self.pocket_staged:
            d = target + self.pocket_stage_m
            stage = (bx + d * math.cos(yaw), by + d * math.sin(yaw), yaw)
            if distance(o.pose, stage) < .2 and abs(wrap(o.pose[2] - yaw)) < .25 and abs(o.linear_speed_mps) < .03:
                self.pocket_staged = True
            else:
                return Decision('DEPLOY', goal=stage, speed_limit=self.deploy_speed_limit)
        along, lat, h = self.pocket_frame(o.pose)
        left = along - target
        if left <= .01:
            return Decision('DEPLOY_POCKET', velocity=(0., 0.))
        # Reversing: lateral error decays when sin(h) = k_lat * lat (de/dt = v sin h with v < 0).
        want = math.asin(max(-.5, min(.5, self.pocket_k_lat * lat)))
        v = -max(.08, min(self.pocket_speed, left))
        return Decision('DEPLOY_POCKET', velocity=(v, self.pocket_k_yaw * (want - h)))

    def _park_ok(self, o):
        """Stopped where the hide is (nearly) as good, or (after settle_s) anywhere fully inside one zone."""
        if abs(o.linear_speed_mps) >= .03 or abs(o.angular_speed_rps) >= .05:
            return False
        if self.pocket_hide:
            along, lat, h = self.pocket_frame(o.pose)
            if self.pocket_staged and along - (self.pocket_gap + self.car[0] / 2) <= .01:
                return True
        elif distance(o.pose, self.hide) < self.park_accept_m and \
                self.hidden_fraction(o.pose[0], o.pose[1], o.pose[2]) >= self.hidden - self.park_accept_hidden:
            return True
        return o.now >= self.settle_s and self._in_one_zone(o.pose)

    def _at_hide(self, pose):
        """Pose part of the arrival test: on the hide (0.15 m, 0.15 rad) or where it is nearly as good (_park_ok)."""
        if distance(pose, self.hide) < .15 and abs(wrap(pose[2] - self.hide_yaw)) < .15:
            return True
        return distance(pose, self.hide) < self.park_accept_m and             self.hidden_fraction(pose[0], pose[1], pose[2]) >= self.hidden - self.park_accept_hidden

    def _in_one_zone(self, pose, margin=.1):
        fp = _box_corners((pose[0], pose[1], pose[2], *self.car))
        return len({(c[0] > 0, c[1] > 0) for c in fp}) == 1 and min(min(abs(c[0]), abs(c[1])) for c in fp) > margin

    # ------------------------------------------------------------------ deployment (forward-only starts)
    def deployment_alignment(self, o):
        """Short forward arc goals warm-start a backwards-facing deployment.

        Nav2 plans/collision-checks every waypoint; no direct blind arc command.
        Complete each at measured rest before handing off the next goal.
        """
        if self.align_done:
            return None
        if self.align_goal is not None:
            if not (distance(o.pose, self.align_goal) < .15 and abs(wrap(o.pose[2] - self.align_goal[2])) < .15
                    and abs(o.linear_speed_mps) < .03 and abs(o.angular_speed_rps) < .05):
                return self.align_goal
            self.align_goal = None
        bearing = math.atan2(self.hide[1] - o.pose[1], self.hide[0] - o.pose[0])
        error = wrap(bearing - o.pose[2])
        if abs(error) <= (math.pi / 4 if self.align_active else math.pi / 2):
            self.align_done = True
            return None
        self.align_active = True
        sign = 1 if error > 0 else -1
        sweep = sign * min(math.pi / 2, abs(error) - math.pi / 6)
        radius = 1.5 * self.align_radius
        yaw = wrap(o.pose[2] + sweep)
        self.align_goal = (o.pose[0] + sign * radius * (math.sin(yaw) - math.sin(o.pose[2])),
                           o.pose[1] - sign * radius * (math.cos(yaw) - math.cos(o.pose[2])), yaw)
        return self.align_goal

    def deployment_approach(self, o):
        if self.approach_done:
            return None
        yaw = self.hide_yaw
        # Approach the hide in its final forward direction. Intermediate heading
        # capture is broader; the original final hide tolerances stay unchanged.
        goal = (self.hide[0] - 2 * self.align_radius * math.cos(yaw), self.hide[1] - 2 * self.align_radius * math.sin(yaw), yaw)
        if distance(o.pose, goal) < .15 and abs(wrap(o.pose[2] - yaw)) < math.pi / 3 and abs(o.linear_speed_mps) < .03 and abs(o.angular_speed_rps) < .05:
            self.approach_done = True
            return None
        return goal

    # ------------------------------------------------------------------ escape routes
    def _routes(self, pose):
        sx, sy = self.home
        m = self.extract_margin_m
        goals = [(-sx * (a + m), -sy * (b + m)) for a in (.6, 1.5, 3., 5.) for b in (.6, 1.5, 3., 5.)]
        vias = [(-sx * a, sy * b) for a in (1., 3.) for b in (1.5, 4.)] + [(sx * a, -sy * b) for a in (1.5, 4.) for b in (1., 3.)]
        routes = [[g] for g in goals]
        for v in vias:
            routes += [[v, g] for g in goals if (g[0] * v[0] > 0) or (g[1] * v[1] > 0)]
        return routes

    def score_route(self, pose, route, hunter_xy):
        """(worst time margin over the route until we are in the safe zone, -travel)."""
        sx, sy = self.home
        heading = math.atan2(route[0][1] - pose[1], route[0][0] - pose[0])
        turn = abs(wrap(heading - pose[2])) * .6 / max(.3, self.speed)  # time lost turning onto the route
        worst = math.inf
        elapsed = turn
        previous = pose[:2]
        travel = 0.
        penalty = 0.
        for target in route:
            length = distance(previous, target)
            if any(_seg_hits_box(previous, target, b, .3) for b in self.boxes):
                penalty += 3.
            steps = max(1, int(length / .25))
            for i in range(1, steps + 1):
                f = i / steps
                q = (previous[0] + f * (target[0] - previous[0]), previous[1] + f * (target[1] - previous[1]))
                t_us = elapsed + f * length / self.speed
                if hunter_xy is not None:
                    worst = min(worst, max(0., distance(q, hunter_xy) - self.capture_radius) / self.hunter_speed - t_us)
                if q[0] * sx < -.2 and q[1] * sy < -.2:  # safely across: the rest of the route does not matter
                    return (worst - penalty, -(travel + f * length))
            elapsed += length / self.speed
            travel += length
            previous = target
        return (worst - penalty, -travel)

    def best_route(self, pose, hunter_xy):
        return max(((self.score_route(pose, r, hunter_xy), r) for r in self._routes(pose)), key=lambda z: z[0])

    def in_hunter_view(self, q, hunter_xy, margin_deg=0.):
        """q is inside the Hunter's field of view (always true for a 360 deg Hunter or unknown heading)."""
        if self.hunter_fov_deg >= 360 or self.hunter_heading is None:
            return True
        bearing = math.atan2(q[1] - hunter_xy[1], q[0] - hunter_xy[0])
        return abs(wrap(bearing - self.hunter_heading[1])) <= math.radians(self.hunter_fov_deg / 2 + margin_deg)

    def _exposed(self, q, hunter_xy):
        """Hunter has a clear line of sight to q (no cover in between) within sensor range and view."""
        if self.hunter_cam_range_m > 0 and distance(q, hunter_xy) <= self.hunter_cam_range_m and (
                self.hunter_heading is None or abs(wrap(math.atan2(q[1] - hunter_xy[1], q[0] - hunter_xy[0]) -
                                                        self.hunter_heading[1])) <= math.radians(self.hunter_cam_fov_deg / 2)):
            return True      # a high forward camera sees over the 8 in cover (default off: hunter_cam_range_m = 0)
        return distance(q, hunter_xy) <= self.hunter_range and self.in_hunter_view(q, hunter_xy) and \
            not (self.cover_hides and any(_seg_hits_box(hunter_xy, q, b) for b in self.boxes))

    def _step_cost(self, q, t_us, dt, hunter_xy):
        """Penalty seconds for being at q at time t_us for dt seconds."""
        if hunter_xy is None:
            return 0.
        if self.stealth and not self.chased:
            cost = self.stealth_weight * dt if self._exposed(q, hunter_xy) else 0.
            if distance(q, hunter_xy) < self.keep_out_m:
                cost += self.keep_out_cost
            return cost
        margin = max(0., distance(q, hunter_xy) - self.capture_radius) / self.hunter_speed - t_us
        cost = self.margin_weight * max(0., self.safe_margin_s - margin) * dt
        if self._exposed(q, hunter_xy):
            cost += self.exposure_weight * dt
        if distance(q, hunter_xy) < self.keep_out_m:  # inside the Hunter's reach now: avoid unless no other way
            cost += self.keep_out_cost
        return cost

    def plan_escape(self, pose, hunter_xy):
        """Grid Dijkstra from pose into the safe zone. Returns (cost, waypoints) or (inf, [])."""
        import heapq
        sx, sy = self.home
        g = self.grid_m
        lim = 15.24 - .6
        xs = sorted((pose[0], -sx * (5. + self.extract_margin_m)))
        ys = sorted((pose[1], -sy * (5. + self.extract_margin_m)))
        x0, x1 = max(-lim, xs[0] - 2.5), min(lim, xs[1] + 2.5)
        y0, y1 = max(-lim, ys[0] - 2.5), min(lim, ys[1] + 2.5)
        if self.wide_routes:
            x0 = y0 = -(15.24 - self.wide_wall_m)
            x1 = y1 = 15.24 - self.wide_wall_m
        nx, ny = int((x1 - x0) / g) + 1, int((y1 - y0) / g) + 1
        cell = lambda i, j: (x0 + i * g, y0 + j * g)
        free = {}
        # Full clearance everywhere except within 1.2 m of the start, where the hide itself sits close to its
        # cover: there only 0.2 m, so the planner can lead out of the hide instead of failing.
        infl = lambda q: .2 if distance(q, pose) < 1.2 else self.cover_inflate
        def is_free(i, j):
            if (i, j) not in free:
                q = cell(i, j)
                free[(i, j)] = not any(_seg_hits_box(q, q, b, infl(q)) for b in self.boxes)
            return free[(i, j)]
        si = min(nx - 1, max(0, round((pose[0] - x0) / g)))
        sj = min(ny - 1, max(0, round((pose[1] - y0) / g)))
        best = {(si, sj): 0.}
        prev = {}
        times = {(si, sj): 0.}
        heap = [(0., si, sj)]
        goal = None
        while heap:
            c, i, j = heapq.heappop(heap)
            if c > best.get((i, j), math.inf) + 1e-9:
                continue
            q = cell(i, j)
            if q[0] * sx < -.3 - self.extract_margin_m and q[1] * sy < -.3 - self.extract_margin_m:
                goal = (i, j)
                break
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                a, b = i + di, j + dj
                if not (0 <= a < nx and 0 <= b < ny) or not is_free(a, b):
                    continue
                r = cell(a, b)
                if self._edge_blocked(q, r, min(infl(q), infl(r))):
                    continue
                step = distance(q, r) / self.speed
                if (i, j) == (si, sj):  # first move: time to turn onto it (forward arc of turn_radius)
                    step += abs(wrap(math.atan2(r[1] - pose[1], r[0] - pose[0]) - pose[2])) * self.turn_radius / self.speed
                t = times[(i, j)] + step
                nc = c + step + self._step_cost(r, t, step, hunter_xy)
                if nc < best.get((a, b), math.inf) - 1e-9:
                    best[(a, b)], times[(a, b)], prev[(a, b)] = nc, t, (i, j)
                    heapq.heappush(heap, (nc, a, b))
        if goal is None:
            return math.inf, []
        path = [goal]
        while path[-1] in prev:
            path.append(prev[path[-1]])
        pts = [cell(i, j) for i, j in reversed(path)][1:]
        # string-pull: drop points while the shortcut stays clear of covers
        out, k = [], 0
        anchor = pose[:2]
        while k < len(pts):
            far = k
            while far + 1 < len(pts) and not any(_seg_hits_box(anchor, pts[far + 1], b,
                                                               min(infl(anchor), infl(pts[far + 1])))
                                                 for b in self.boxes) and far - k < 6:
                far += 1
            out.append(pts[far])
            anchor, k = pts[far], far + 1
        return best[goal], out

    def flee_away_leg(self, pose, route, hunter_xy):
        """T5: [side waypoint] + escape route from it when the first leg of route heads within flee_away_deg of the
        Hunter's bearing, else None. Candidates at the Hunter bearing +-flee_away_angles, flee_away_m out, inside(p, 0.6)
        and clear of covers; the cheapest (leg cost + plan_escape from the waypoint) wins."""
        if self.flee_away_deg <= 0 or hunter_xy is None or not route:
            return None
        to_hunter = math.atan2(hunter_xy[1] - pose[1], hunter_xy[0] - pose[0])
        leg = math.atan2(route[0][1] - pose[1], route[0][0] - pose[0])
        if abs(wrap(leg - to_hunter)) >= math.radians(self.flee_away_deg):
            return None
        best = None
        for a in self.flee_away_angles:
            for sgn in (1, -1):
                h = to_hunter + sgn * math.radians(a)
                p = (pose[0] + self.flee_away_m * math.cos(h), pose[1] + self.flee_away_m * math.sin(h))
                if not inside(p, .6) or any(_seg_hits_box(p, p, b, self.cover_inflate) or
                                            _seg_hits_box(pose[:2], p, b, .2) for b in self.boxes):
                    continue
                if self.route_mode == 'grid':
                    cost, rest = self.plan_escape((*p, h), hunter_xy)
                else:
                    score, rest = self.best_route((*p, h), hunter_xy)
                    cost = -score[0]
                if not rest:
                    continue
                total = self.path_cost(pose, [p], hunter_xy) + cost
                if best is None or total < best[0]:
                    best = (total, [p] + list(rest))
        return best[1] if best else None

    def _edge_blocked(self, q, r, inflate):
        """Grid edge q-r crosses a cover (cached: covers only change at the scan, which clears the cache)."""
        key = (round(q[0], 3), round(q[1], 3), round(r[0], 3), round(r[1], 3), inflate, len(self.boxes))
        hit = self._edges.get(key)
        if hit is None:
            hit = self._edges[key] = any(_seg_hits_box(q, r, bx, inflate) for bx in self.boxes)
        return hit

    def path_cost(self, pose, route, hunter_xy):
        """Cost of an existing waypoint route under the planner's cost (for switching hysteresis)."""
        cost, t, prev = 0., abs(wrap(math.atan2(route[0][1] - pose[1], route[0][0] - pose[0]) - pose[2])) * \
            self.turn_radius / self.speed, pose[:2]
        for target in route:
            length = distance(prev, target)
            if any(_seg_hits_box(prev, target, b, self.cover_inflate) for b in self.boxes):
                cost += 5.
            n = max(1, int(length / self.grid_m))
            for i in range(1, n + 1):
                q = (prev[0] + i / n * (target[0] - prev[0]), prev[1] + i / n * (target[1] - prev[1]))
                dt = length / n / self.speed
                t += dt
                cost += dt + self._step_cost(q, t, dt, hunter_xy)
            prev = target
        return cost + t * 0.

    # ------------------------------------------------------------------ v5 stall
    def route_margin(self, pose, route, hunter_xy):
        """Worst (Hunter time - our time) along a waypoint route until we are safely in the zone. Hunter time is
        straight-line minus capture_radius at hunter_speed (ignores cover: conservative)."""
        if hunter_xy is None or not route:
            return math.inf
        sx, sy = self.home
        t, prev, worst = abs(wrap(math.atan2(route[0][1] - pose[1], route[0][0] - pose[0]) - pose[2])) * \
            self.turn_radius / self.speed, pose[:2], math.inf
        for target in route:
            length = distance(prev, target)
            n = max(1, int(length / .25))
            for i in range(1, n + 1):
                q = (prev[0] + i / n * (target[0] - prev[0]), prev[1] + i / n * (target[1] - prev[1]))
                tq = t + i / n * length / self.speed
                worst = min(worst, max(0., distance(q, hunter_xy) - self.capture_radius) / self.hunter_speed - tq)
                if q[0] * sx < -.2 and q[1] * sy < -.2:
                    return worst
            t += length / self.speed
            prev = target
        return worst

    def route_lead(self, pose, route, hunter_xy):
        """Our lead in metres on the route: min over route points (until safely in the zone) of the Hunter's
        straight-line distance to the point minus our distance along the route. A chase from behind keeps it at
        about the current gap; a Hunter between us and the zone makes it negative."""
        if hunter_xy is None or not route:
            return math.inf
        sx, sy = self.home
        prev, along, worst = pose[:2], 0., math.inf
        for target in route:
            length = distance(prev, target)
            n = max(1, int(length / .25))
            for i in range(1, n + 1):
                q = (prev[0] + i / n * (target[0] - prev[0]), prev[1] + i / n * (target[1] - prev[1]))
                worst = min(worst, distance(q, hunter_xy) - (along + i / n * length))
                if q[0] * sx < -.2 and q[1] * sy < -.2:
                    return worst
            along += length
            prev = target
        return worst

    def _zone_distance(self, q):
        """Distance from q to the nearest point of the safe zone (diagonally opposite our home zone)."""
        sx, sy = self.home
        return math.hypot(max(0., q[0] * sx), max(0., q[1] * sy))

    def stall_point(self, pose, hunter_xy, exclude=None):
        """Best hold point: rings around nearby covers on the far side from the Hunter, or a retreat straight away
        from it. Scored by reaching it before the Hunter, cover between us and it, a little toward the safe zone.
        Returns (cost, (x, y)) or (inf, None)."""
        best = (math.inf, None)
        for q in self._stall_candidates(pose, hunter_xy):
            if exclude is not None and distance(q, exclude) < 1.:
                continue
            cost = self._stall_cost(pose, q, hunter_xy)
            if cost < best[0]:
                best = (cost, q)
        return best

    def _stall_cost(self, pose, q, hunter_xy):
        margin = self.score_route(pose, [q], hunter_xy)[0]   # straight there; -3 if it crosses a cover
        yaw = math.atan2(q[1] - pose[1], q[0] - pose[0])
        hidden = self.hidden_fraction(q[0], q[1], yaw, views=[hunter_xy])
        return -min(margin, 2.) + self.stall_exposure_weight * (1 - hidden) + self.stall_goal_weight * self._zone_distance(q)

    def _stall_covers(self):
        """Covers to hide behind: all of them, or (v8, stall_min_cover_m > 0) only the big ones plus clusters of
        small ones merged into one axis-aligned box."""
        if self.stall_min_cover_m <= 0:
            return self.boxes
        big = [b for b in self.boxes if max(b[3], b[4]) >= self.stall_min_cover_m]
        small = [b for b in self.boxes if max(b[3], b[4]) < self.stall_min_cover_m]
        groups, seen = [], set()
        for i in range(len(small)):
            if i in seen:
                continue
            group, todo = [], [i]
            seen.add(i)
            while todo:
                k = todo.pop()
                group.append(small[k])
                for j in range(len(small)):
                    if j not in seen and distance(small[k], small[j]) < self.stall_cluster_m:
                        seen.add(j)
                        todo.append(j)
            if len(group) > 1:
                pts = [c for b in group for c in _box_corners(b)]
                xs, ys = [p[0] for p in pts], [p[1] for p in pts]
                groups.append(((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, 0., max(xs) - min(xs), max(ys) - min(ys)))
        return big + groups

    def _stall_candidates(self, pose, hunter_xy):
        away = math.atan2(pose[1] - hunter_xy[1], pose[0] - hunter_xy[0])
        for r in (self.stall_away if self.stall_retreat else ()):   # open-field retreat away from the Hunter (+-45 deg)
            for k in (-1, 0, 1):
                q = (pose[0] + r * math.cos(away + k * math.pi / 4), pose[1] + r * math.sin(away + k * math.pi / 4))
                if inside(q, self.stall_wall_m) and self._clear_of_covers(q[0], q[1], away, .2):
                    yield q
        for b in self._stall_covers():
            if distance(b, pose) > 4.:
                continue
            half = math.hypot(b[3], b[4]) / 2
            behind = math.atan2(b[1] - hunter_xy[1], b[0] - hunter_xy[0])  # far side of the cover from the Hunter
            for r in self.stall_rings:
                for k in range(-4, 5):
                    a = behind + k * math.pi / 8
                    q = (b[0] + (half + r) * math.cos(a), b[1] + (half + r) * math.sin(a))
                    if inside(q, self.stall_wall_m) and self._clear_of_covers(q[0], q[1], a, .2):
                        yield q

    def _stall_decision(self, o, hunter_xy):
        """Hold behind cover while no route beats the Hunter. Returns a Decision, or None to run the escape."""
        seen = self.last_hunter is not None and o.now - self.last_hunter[0] <= self.stall_memory_s
        lead = self.route_lead_m if self.route_lead_m is not None else math.inf
        route_s = sum(distance(a, b) for a, b in zip([o.pose[:2]] + self.route[:-1], self.route)) / self.speed
        deadline = 180. - route_s - self.stall_reserve_s
        if self.stalling:
            if not seen or lead >= self.stall_break_m or o.now >= deadline or hunter_xy is None:
                self.stalling, self.stall_goal = False, None
                self.stall_s += o.now - self.stall_since
                self.stall_reason = ('Hunter lost' if not seen else 'deadline' if o.now >= deadline else
                                     'route lead %.1f m' % lead)
                return None
        else:
            if not (self.stall and seen and hunter_xy is not None and lead < self.stall_enter_m and o.now < deadline - 2.):
                return None
            self.stalling, self.stall_since, self.stall_goal = True, o.now, None
            self.stall_count += 1
        if self.stall_goal is None or o.now - self.last_route < 1e-6:
            cost, q = self.stall_point(o.pose, hunter_xy)
            if q is not None:
                cur = None if self.stall_goal is None else self._stall_cost(o.pose, self.stall_goal, hunter_xy)
                if cur is None or cost < cur - self.stall_switch_s:
                    self.stall_goal = q
        if self.stall_goal is None:   # no cover nearby: run the escape anyway
            self.stalling = False
            self.stall_s += o.now - self.stall_since
            return None
        q = self.stall_goal
        if distance(o.pose, q) < self.stall_hold_m:
            # Hold still only once discovered (the rules want an undiscovered Evader to leave, not park somewhere
            # else) and while the Hunter is > stall_moving_m away; otherwise keep moving to the next hold point.
            threat = self.stall_hold_undiscovered or (self.flee_reason or '').startswith(('discovered', 'Hunter within'))
            if threat and distance(o.pose, hunter_xy) > self.stall_moving_m:
                return Decision('FLEE_STALL', velocity=(0., 0.))
            nxt = self.stall_point(o.pose, hunter_xy, exclude=q)[1]
            if nxt is not None:
                self.stall_goal = q = nxt
        return Decision('FLEE_STALL', goal=(*q, math.atan2(q[1] - o.pose[1], q[0] - o.pose[0])), speed_limit=self.speed)

    # ------------------------------------------------------------------ main tick
    def tick(self, o):
        self._now = o.now
        if o.hit_confirmed:
            return Decision('DONE', velocity=(0., 0.), result='hunter_hit')
        if o.now >= 180:
            return Decision('DONE', velocity=(0., 0.), result='timeout_hunter_wins')
        if not inside(o.pose, 0):
            return Decision('DONE', velocity=(0., 0.), result='out_of_bounds')
        hunters = [t for t in o.tracks if 0 <= o.now - t.seen < .3 and not t.known_post and not t.grey_block
                   and not self.on_block(t)]
        hunter = min(hunters, key=lambda t: distance(t.xy, o.pose)) if hunters else None
        if hunter:
            self.last_hunter = (o.now, hunter.x, hunter.y)
            dx, dy = o.pose[0] - hunter.x, o.pose[1] - hunter.y
            v, d = math.hypot(hunter.vx, hunter.vy), math.hypot(dx, dy)
            if d < self.close_radius or (d < self.chase_range and v > .05 and
                                         hunter.vx * dx + hunter.vy * dy > math.cos(math.pi / 6) * v * d):
                self.chased_at = o.now
            if math.hypot(hunter.vx, hunter.vy) > .1:
                self.hunter_heading = (o.now, math.atan2(hunter.vy, hunter.vx))
        if self.flee_rollout:
            self._update_belief(o, hunter)
        if self.state == 'DEPLOY' and self.scan_s > 0 and self.scan_until is None:
            self.scan_at_start = o.now < 5.
            self.scan_until = o.now + self.scan_s if self.scan_at_start else o.now  # only at the match start
        if self.state == 'DEPLOY' and self.scan_until is not None and o.now < self.scan_until:
            self.add_scanned_covers(o.tracks, o.pose)
            return Decision('SCAN', velocity=(0., 0.))
        if self.state == 'DEPLOY' and self.scan_until is not None and self.scanned is not None and self._scan_turning(o):
            self.add_scanned_covers(o.tracks, o.pose)
            v = self.scan_turn_speed
            return Decision('SCAN', velocity=(-v, -v / self.turn_radius))
        if self.state == 'DEPLOY' and self.scan_until is not None and self.scanned is not None:
            self.add_scanned_covers(o.tracks, o.pose)
            self._finish_scan()
            self.scanned = None  # scan done: choose once
        if self.state == 'DEPLOY':
            goal = (*self.hide, self.hide_yaw)
            still = abs(o.linear_speed_mps) < .03 and abs(o.angular_speed_rps) < .05
            self.still_since = (self.still_since if self.still_since is not None else o.now) if still else None
            settled = still and o.now - self.still_since >= self.arrive_still_s
            if settled and ((distance(o.pose, self.hide) < .15 and abs(wrap(o.pose[2] - goal[2])) < .15) or self._park_ok(o)):
                self.arrive = o.now
                self.state = 'HIDE'
                self.home = zone(o.pose)
            elif o.now >= 55:
                return Decision('DONE', velocity=(0., 0.), result='deployment_deadline_missed')
            elif self.arrive_still_s > 0 and not self.pocket_hide and self._at_hide(o.pose):
                # At the hide but not yet settled: stop and let it settle. Re-sending the reached goal made the simple
                # follower back up 0.8 m and re-approach (84dc6f4) every ~4 s, so the car was never still for
                # arrive_still_s and every CoppeliaSim planner_1208d match parked only at the 50 s DEPLOY_STOP.
                return Decision('DEPLOY_SETTLE', velocity=(0., 0.))
            elif o.now >= self.settle_s + 5 and self._in_one_zone(o.pose):   # 50 s: stop here, parked by 0:55
                return Decision('DEPLOY_STOP', velocity=(0., 0.))
            elif self.pocket_hide:
                return self._pocket_deploy(o)
            else:
                align = self.deployment_alignment(o)
                if align is not None:
                    return Decision('DEPLOY_ALIGN', goal=align, speed_limit=.4)
                approach = self.deployment_approach(o)
                if approach is not None:
                    return Decision('DEPLOY_APPROACH', goal=approach, speed_limit=.6)
                return Decision(self.state, goal=goal, speed_limit=self.deploy_speed_limit)
        if self.state == 'HIDE':
            if self.leave_mode == 'timeline':
                d = self._timeline_hide(o, hunter)
                if d is not None:
                    return d
                go = True
            else:
                go = self._should_flee(o, hunter)
            if go:
                self.state = 'FLEE'
                self.backout_from = o.pose if self.nose_blocked(o.pose) and not self.pocket_hide else None
                self.backout_t = o.now
                if self.pocket_hide and self.pocket_frame(o.pose)[0] < self.pocket_exit_m + self.car[0]:
                    self.pocket_exit_from = o.pose
            else:
                return Decision('HIDE', velocity=(0., 0.))
        if self.state == 'FLEE':
            sx, sy = self.home
            m = self.extract_margin_m
            if o.pose[0] * sx < -m and o.pose[1] * sy < -m:
                return Decision('DONE', velocity=(0., 0.), result='extracted')
            hunter_xy = self._hunter_estimate(o.now)
            if self.pocket_exit_from is not None:
                # Out of the pocket first (the planner cannot start inside the post's box): straight ahead.
                if distance(o.pose, self.pocket_exit_from) < self.pocket_exit_m:
                    along, lat, h = self.pocket_frame(o.pose)
                    return Decision('FLEE_POCKET_EXIT', velocity=(self.pocket_exit_speed, -self.pocket_k_yaw * h))
                self.pocket_exit_from = None
            if self.flee_rollout and self.belief is not None and self.backout_from is None and (
                    self.rollout_on or self.chased or (self.flee_reason or '').startswith('discovered')):
                self.rollout_on = True
                return self._rollout_decision(o)
            if self.flee_away is not None and (distance(o.pose, self.flee_away[0]) < .5 or o.now >= self.flee_away[1]):
                self.flee_away = None
                self.last_route = -math.inf   # plan normally from here
            if self.flee_away is None and (not self.route or o.now - self.last_route >= self.replan_s):
                if self.route_mode == 'grid':
                    cost, route = self.plan_escape(o.pose, hunter_xy)
                    if route and (not self.route or cost < self.path_cost(o.pose, self.route, hunter_xy) - self.hysteresis_s):
                        self.route, self.route_score = list(route), -cost
                    if not self.route:  # boxed in: fall back to the straight routes
                        self.route = list(self.best_route(o.pose, hunter_xy)[1])
                else:
                    score, route = self.best_route(o.pose, hunter_xy)
                    current = self.score_route(o.pose, self.route, hunter_xy) if self.route else (-math.inf, 0)
                    if not self.route or score[0] > current[0] + self.hysteresis_s:
                        self.route, self.route_score = list(route), score[0]
                    else:
                        self.route_score = current[0]
                if not self.flee_away_tried:
                    self.flee_away_tried = True
                    side = self.flee_away_leg(o.pose, self.route, hunter_xy)
                    if side is not None:
                        self.route = side
                        self.flee_away = (side[0], o.now + self.flee_away_hold_s)
                self.last_route = o.now
                self.route_margin_s = self.route_margin(o.pose, self.route, hunter_xy)
                self.route_lead_m = self.route_lead(o.pose, self.route, hunter_xy)
                if self.flee_margin is None:
                    self.flee_margin = self.route_margin_s
            if len(self.route) > 1 and distance(o.pose, self.route[0]) < .5:
                self.route.pop(0)
            q = self.route[0]
            if self.backout_from is not None:
                # Nose-in behind the cover: reverse on full lock so the nose swings toward the first waypoint,
                # until it points within ~30 deg of it and the way ahead is clear (or backout_max_m / 3 s).
                want = math.atan2(q[1] - o.pose[1], q[0] - o.pose[0])
                err = wrap(want - o.pose[2])
                done = (abs(err) < .5 and not self.nose_blocked(o.pose, .8, .3)) or \
                    distance(o.pose, self.backout_from) > self.backout_max_m or o.now - self.backout_t > 3.
                if not done:
                    wz = math.copysign(self.backout_speed / self.turn_radius, err)  # yaw rate toward the waypoint
                    return Decision('FLEE_BACKOUT', velocity=(-self.backout_speed, wz))
                self.backout_from = None
            stall = self._stall_decision(o, hunter_xy)
            if stall is not None:
                return stall
            if len(self.route) == 1:  # aim past the crossing so the plane is broken with momentum
                d = math.atan2(q[1] - o.pose[1], q[0] - o.pose[0])
                return Decision('FLEE', goal=(q[0] + .5 * math.cos(d), q[1] + .5 * math.sin(d), d), speed_limit=self.speed)
            nxt = self.route[1]
            return Decision('FLEE', goal=(*q, math.atan2(nxt[1] - q[1], nxt[0] - q[0])), speed_limit=self.speed)

    def _update_belief(self, o, hunter):
        if hunter:
            v = math.hypot(hunter.vx, hunter.vy)
            yaw = math.atan2(hunter.vy, hunter.vx) if v > .1 else \
                self.belief[1][2] if self.belief else math.atan2(o.pose[1] - hunter.y, o.pose[0] - hunter.x)
            self.belief = (o.now, (hunter.x, hunter.y, yaw, min(v, max(self.rollout_speeds))))
        elif self.belief is not None and self.state == 'FLEE':
            from .flee_rollout import pursue
            dt = min(.5, max(0., o.now - self.belief[0]))
            self.belief = (o.now, tuple(float(q) for q in pursue(self.belief[1], o.pose[:2], dt, max(self.rollout_speeds))))

    def _rollout_decision(self, o):
        from .flee_rollout import candidates, simulate
        if len(self.route) > 1 and distance(o.pose, self.route[0]) < .5:
            self.route.pop(0)
        if not self.route or o.now - self.last_route >= self.replan_s:
            def clear(route):
                prev = o.pose[:2]
                for q in route:
                    near = distance(prev, o.pose) < .01
                    if any(_seg_hits_box(prev, q, b, .3 if near else self.cover_inflate) for b in self.boxes):
                        return False
                    prev = q
                return True
            cands = [c for c in candidates(o.pose, self.home) if clear(c)]
            keep = [list(self.route)] if self.route and clear(self.route) else []
            if keep + cands:
                score = simulate(o.pose, o.linear_speed_mps, self.belief[1], keep + cands, self.home, self.rollout_own_speed,
                                 hunter_speeds=self.rollout_speeds)
                if keep:
                    score[0] += self.rollout_keep
                k = int(score.argmax())
                self.route, self.route_score = (keep + cands)[k], float(score[k])
            elif not self.route:
                self.route = list(self.best_route(o.pose, self.belief[1][:2])[1])
            self.last_route = o.now
        q = self.route[0]
        if len(self.route) == 1:
            d = math.atan2(q[1] - o.pose[1], q[0] - o.pose[0])
            return Decision('FLEE', goal=(q[0] + .5 * math.cos(d), q[1] + .5 * math.sin(d), d), speed_limit=self.speed)
        nxt = self.route[1]
        return Decision('FLEE', goal=(*q, math.atan2(nxt[1] - q[1], nxt[0] - q[0])), speed_limit=self.speed)

    def on_block(self, t):
        """True if a track sits on a known block or cover footprint grown by block_margin_m (a block face, not the
        Hunter: see __init__)."""
        return on_block_track(t, self.blocks + self.boxes, self.block_margin_m, self.block_still_margin_m)

    @property
    def preempt_goals(self):
        """event_node replaces our Nav2 goal in place (no cancel + stop) while fleeing. CoppeliaSim C2 2026-12-08: with
        cancel + zero per goal change the MPPI car stopped every 1-2 s of the flee (0.1-0.5 m/s average)."""
        return self.state == 'FLEE'

    def _timeline_hide(self, o, hunter):
        """leave_mode 'timeline' (profile 'johnny'): HIDE decision, or None when it is time to run for the safe zone.
        Stationary minute from arrival: still, unless DISCOVERED after the Hunter's 1:00 release (rules: heading at us
        or within close_radius, _flee_reason). After the minute and before TIMELINE_GO_S (2:00): the Hunter sensed
        ANYWHERE (a non-block, non-post track held TIMELINE_SENSE_S, after 1:00) -> run for the diagonal zone at once
        (Johnny 12-11 13:05). From 2:00 (and always early enough for 3:00): run."""
        sensed = hunter is not None and o.now >= 60
        self.sensed_since = (self.sensed_since if self.sensed_since is not None else o.now) if sensed else None
        if o.now - self.arrive < 60:
            reason = self._flee_reason(o, hunter) if o.now >= 60 else None
            if reason:
                self.flee_reason = reason
                return None
            return Decision('HIDE', velocity=(0., 0.))
        escape = abs(o.pose[0]) + abs(o.pose[1]) + .6 + 2 * self.extract_margin_m
        if o.now >= min(TIMELINE_GO_S, 180 - escape / self.speed - self.leave_margin_s):
            self.flee_reason = 'timeline: 2:00, run to the diagonal zone'
            return None
        if self.sensed_since is not None and o.now - self.sensed_since >= TIMELINE_SENSE_S:
            self.flee_reason = 'timeline: Hunter sensed %.1f m away, run to the diagonal zone' % distance(hunter.xy, o.pose)
            return None
        return Decision('HIDE', velocity=(0., 0.))

    def _dodge_point(self, pose, threat):
        """A point TIMELINE_DODGE_STEP_M from pose, away from the threat, kept inside our own zone; if the zone corner
        boxes us in, the side direction (+-90 deg) that ends farthest from the threat."""
        sx, sy = self.home
        lo, hi = TIMELINE_ZONE_MARGIN_M, BOUND - TIMELINE_BORDER_MARGIN_M
        def clamp(p):
            return (sx * min(max(sx * p[0], lo), hi), sy * min(max(sy * p[1], lo), hi))
        away = math.atan2(pose[1] - threat[1], pose[0] - threat[0])
        best = None
        for a in (away, away + math.pi / 2, away - math.pi / 2):
            q = clamp((pose[0] + TIMELINE_DODGE_STEP_M * math.cos(a), pose[1] + TIMELINE_DODGE_STEP_M * math.sin(a)))
            score = math.hypot(q[0] - threat[0], q[1] - threat[1])
            if best is None or score > best[0] + .3:
                best = (score, q)
        return best[1]

    @property
    def chased(self):
        """v8: the Hunter has recently been seen coming at us (or very close): it knows where we are."""
        return self.chased_at is not None and self._now - self.chased_at <= self.chase_memory_s

    def _hunter_estimate(self, now):
        if self.last_hunter and now - self.last_hunter[0] < 5:
            return self.last_hunter[1:]
        return None if now < 60 else (0., 0.)  # unseen: assume it guards the centre (worst case)

    def _should_flee(self, o, hunter):
        """True when HIDE must end; the reason is kept in self.flee_reason (logged / shown in the sim video)."""
        reason = self._flee_reason(o, hunter)
        if reason:
            self.flee_reason = reason
        return reason is not None

    def _flee_reason(self, o, hunter):
        elapsed = o.now - self.arrive
        approaching = False
        self.approach_s = 0.
        if hunter and o.now >= 60:
            # LiDAR track of the Hunter: is its velocity pointed at us (within 30 deg)?
            dx, dy = o.pose[0] - hunter.x, o.pose[1] - hunter.y
            v = math.hypot(hunter.vx, hunter.vy)
            minute = elapsed < 60
            toward = v > (self.discover_min_speed if minute else .05) and                 (hunter.vx * dx + hunter.vy * dy) > math.cos(math.pi / 6) * v * math.hypot(dx, dy)
            dist_h = distance(hunter.xy, o.pose)
            if toward:
                if self.discovery_since is None:
                    self.discovery_since, self.discovery_from = o.now, dist_h
            else:
                self.discovery_since = None
            self.approach_s = o.now - self.discovery_since if self.discovery_since is not None else 0.
            closing = not minute or (self.discovery_since is not None and
                                     self.discovery_from - dist_h >= self.discover_close_m)
            # Stationary minute: the rules allow leaving once discovered, so a short confirmation (discover_s)
            # and only when it is close enough to really be coming for us. After the minute: react_s.
            need = self.discover_s if elapsed < 60 else self.react_s
            reach = self.discover_range
            if self.discover_cap_m is not None and elapsed < 60:
                reach = min(reach, self.hunter_range + self.discover_cap_m)
            approaching = self.approach_s >= need and closing and (
                (elapsed >= 60 and self.leave_mode == 'early') or dist_h <= reach)
        else:
            self.discovery_since = None  # lost sight: the 1 s must be continuous
        dist = distance(hunter.xy, o.pose) if hunter else math.inf
        if approaching:
            return 'discovered: Hunter heading at us (%.1f s)' % self.approach_s
        # The Hunter is released at 1:00 (rules): before that nothing can have discovered us. Grass 12-11 12:34: a person
        # walking beside the car read as a 'Hunter within 2 m' and the Evader fled 1 s after parking, at 31 s.
        if dist < self.close_radius and o.now >= 60:
            return 'discovered: Hunter within %.0f m' % self.close_radius
        if elapsed < 60:
            return None  # stationary minute
        escape = abs(o.pose[0]) + abs(o.pose[1]) + .6 + 2 * self.extract_margin_m
        deadline = min(self.arrive + 120 - self.leave_margin_s, 180 - escape / self.speed - self.leave_margin_s)
        if o.now >= deadline:
            return 'leave deadline'
        if self.leave_mode == 'patient':
            return None   # only discovery (above) or the deadline
        if hunter and self.hunter_fov_deg < 360 and self.hunter_heading and o.now - self.hunter_heading[0] < .5 \
                and not self.in_hunter_view(o.pose, hunter.xy, self.blind_margin_deg):
            return 'Hunter facing away'
        if dist < self.threat_radius:
            return 'Hunter within %.0f m' % self.threat_radius
        if hunter:
            score, _ = self.best_route(o.pose, hunter.xy)
            return 'escape route open' if score[0] >= self.go_margin_s else None
        if self.unseen_go_s is not None and o.now >= 60 + self.unseen_go_s and                 (self.last_hunter is None or o.now - self.last_hunter[0] >= self.unseen_go_s):
            return 'minute over, Hunter not in view'
        return None
