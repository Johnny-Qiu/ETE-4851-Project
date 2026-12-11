"""LiDAR grass-noise filter (2026-12-11, Johnny): keep clumps, drop sporadic dots. Pure Python, no ROS.

On sloped grass the scan plane grazes the ground and returns scattered dots: single beams or short broken runs
with big range jumps between neighbours, often along a loose "line" (the ground ring), that blink in and out
from scan to scan. Real objects (robots, posts, blocks, people, walls) give a run of consecutive beams with smooth
ranges that is there again in the next scan.

Per scan, in beam order (the 360 deg scan wraps around):
1. segment: neighbouring valid returns join one segment while at most `max_gap_beams` beams are missing between
   them and the range step is <= jump_abs_m + jump_rel * range.
2. clump test: a segment is a clump when it has >= need(r) points and fills >= min_fill of the beams it spans.
   need(r) = the points an object `min_width_m` wide gives at range r, clamped to [min_points_far, min_points].
3. persistence (`persist`): a clump smaller than `keep_points` must overlap (beams within persist_beams, range within
   persist_tol_m + persist_tol_rel * r) a clump of the previous scan; big clumps (walls, long curves) always stay.
   Give filter() the car's heading (`yaw`, any fixed frame, e.g. odom) and the previous clumps are first shifted by
   the car's turn since then, so a real object does not "blink" just because the car turned. `beam_sign` = +1 for an
   upside-down LiDAR (roll 180 deg: a left turn moves objects to higher beam angles), -1 for an upright one.
   Note (J36c/J30 bags 12-10): with the car still, the grass ring is NOT sporadic (smooth 2-27 point runs at
   4-7 m, same place every scan); it only blinks while the car moves. This filter cannot tell a still ring from an
   object; tracking.GroundRing (tracker ground cut) removes the ring by its cone shape.
Everything else is removed (range set to inf, i.e. "no return"). With enabled=False the scan passes unchanged.
"""
import math

DEFAULTS = dict(
    enabled=True,
    max_gap_beams=1,        # missing beams allowed inside one segment (one dropped beam on a dark object)
    jump_abs_m=0.12,        # range step between neighbours that still counts as the same surface ...
    jump_rel=0.04,          # ... plus this fraction of the range
    min_points=5,           # clump size near the car ...
    min_points_far=2,       # ... and far away (an Evader 0.3 m wide at 10 m is ~3 beams)
    min_width_m=0.12,       # smallest object to keep; sets need(r) between the two limits above
    min_fill=0.75,          # valid returns / beams spanned (sparse "dotted lines" fail)
    keep_points=12,         # clumps this big skip the persistence test
    persist=True,
    persist_beams=6,        # how far (beams) a clump may shift between scans and still be "the same"
    persist_tol_m=0.25,
    persist_tol_rel=0.03,
    beam_sign=1,            # +1 upside-down LiDAR (this car), -1 upright
)


def _segments(ranges, rmin, rmax, max_gap, jump_abs, jump_rel):
    """[(first_beam, last_beam, [beam indices])] in beam order; the last segment is joined to the first across the
    wrap when they connect (360 deg scans)."""
    n = len(ranges)
    valid = [i for i, r in enumerate(ranges) if math.isfinite(r) and rmin < r < rmax]
    segs = []
    for i in valid:
        if segs:
            last = segs[-1][-1]
            r0, r1 = ranges[last], ranges[i]
            if i - last - 1 <= max_gap and abs(r1 - r0) <= jump_abs + jump_rel * max(r0, r1):
                segs[-1].append(i)
                continue
        segs.append([i])
    if len(segs) > 1:
        a, b = segs[0], segs[-1]
        gap = a[0] + n - b[-1] - 1
        r0, r1 = ranges[b[-1]], ranges[a[0]]
        if gap <= max_gap and abs(r1 - r0) <= jump_abs + jump_rel * max(r0, r1):
            segs[0] = b + a
            segs.pop()
    return segs


class ScanFilter:
    def __init__(self, **params):
        self.p = dict(DEFAULTS)
        self.set(**params)
        self.prev = []           # previous scan's clumps: (first, last, mean range) with first/last unwrapped
        self.prev_yaw = None
        self.n = 0

    def set(self, **params):
        bad = set(params) - set(DEFAULTS)
        if bad:
            raise KeyError(f'unknown scan filter parameter(s): {sorted(bad)}')
        self.p.update(params)

    def need(self, r, inc):
        p = self.p
        want = math.ceil(p['min_width_m'] / max(r * inc, 1e-6))
        return int(max(p['min_points_far'], min(p['min_points'], want)))

    def _persists(self, first, last, r, n, turn):
        p = self.p
        tol = p['persist_tol_m'] + p['persist_tol_rel'] * r
        for f, l, pr in self.prev:
            for shift in (turn, turn - n, turn + n):     # the car's turn, and across the wrap
                if f + shift - p['persist_beams'] <= last and first <= l + shift + p['persist_beams'] and abs(pr - r) <= tol:
                    return True
        return False

    def filter(self, ranges, angle_increment, range_min=0.0, range_max=float('inf'), yaw=None):
        """ranges -> (filtered list, stats dict). Removed returns become inf. yaw = car heading (rad) or None."""
        p = self.p
        ranges = list(ranges)
        n = len(ranges)
        if not p['enabled'] or n == 0:
            return ranges, dict(raw=n, kept=n, removed=0, segments=0, clumps=0, dropped_flicker=0)
        inc = abs(angle_increment) or 2 * math.pi / n
        turn = 0
        if yaw is not None and self.prev_yaw is not None:
            d = math.atan2(math.sin(yaw - self.prev_yaw), math.cos(yaw - self.prev_yaw))
            turn = int(round(p['beam_sign'] * d / inc))
        self.prev_yaw = yaw
        segs = _segments(ranges, range_min, range_max, p['max_gap_beams'], p['jump_abs_m'], p['jump_rel'])
        keep, clumps, flicker = set(), [], 0
        self.last_dropped = []   # (first beam, last beam, mean range, points) of clumps dropped as flicker
        for s in segs:
            first, last = s[0], s[-1]
            if last < first:              # wrapped segment: unwrap so last > first
                last += n
            span = last - first + 1
            r = sum(ranges[i] for i in s) / len(s)
            if len(s) < self.need(r, inc) or len(s) / span < p['min_fill']:
                continue
            clumps.append((first, last, r))
            if p['persist'] and len(s) < p['keep_points'] and not self._persists(first, last, r, n, turn):
                flicker += 1
                self.last_dropped.append((first, last, r, len(s)))
                continue
            keep.update(s)
        self.prev = clumps
        self.n += 1
        raw = sum(1 for r in ranges if math.isfinite(r) and range_min < r < range_max)
        out = [r if i in keep else float('inf') for i, r in enumerate(ranges)]
        return out, dict(raw=raw, kept=len(keep), removed=raw - len(keep), segments=len(segs), clumps=len(clumps),
                         dropped_flicker=flicker)
