"""Event 2 lane + turnaround-tape detector (no ROS): one upright 640x360 camera frame -> /race/lane fields.

Method (johnny/config/camera_geometry.json): every pixel below the horizon is mapped once to the ground plane
(flat ground, camera height h, pitch from the horizon row and focal length). Per frame: dark pixels (darker than
their row's median) -> ground points; search the lane direction psi that makes them pile up into sharp lateral
peaks; take the strongest peak left and right of the car as the two lane lines; a dark band ACROSS the lane between
them is the tape. The known lane width (1.524 m) rescales distances, which absorbs pitch/focal errors
(car squat under acceleration moves the horizon).

Frame used here: X forward (direction of travel of THIS camera), Y right. Outputs follow INTERFACES.md:
lateral_offset_m + = car LEFT of lane centre, heading_err_rad + = car pointing LEFT of the lane, tape distance
from the camera along the lane. The rear camera on the reverse leg is just another forward camera here.
"""
import json
import math
from pathlib import Path

import numpy as np

try:
    import cv2
except ImportError:  # offline tests without OpenCV
    cv2 = None

LANE_WIDTH_M = 1.524


class CameraModel:
    """Pixel -> ground lookup for one camera (upright image)."""

    def __init__(self, width, height, focal_px, horizon_row, camera_height_m, margin_px=12, col_step=2,
                 focal_x_px=None, yaw_deg=0.):
        # focal_px = vertical focal length; focal_x_px = horizontal (J19 2026-12-02: 440 vs 499 px, the N60's
        # 1280x720 pixels are not square); None = square pixels
        # every row is kept (the tape is only ~1-2 px tall at 2 m); every col_step-th column (lines are >= 7 px wide)
        self.col_step = col_step
        self.horizon_row = horizon_row
        self.w, self.h, self.f = width, height, float(focal_px)
        self.fx = float(focal_x_px or focal_px)
        self.cam_h = camera_height_m
        self.pitch = math.atan2(height / 2.0 - horizon_row, self.f)  # + = looking down
        self.yaw_deg = yaw_deg  # + = camera points right of the direction of travel
        self._yaw_cos = math.cos(math.radians(yaw_deg))
        self._yaw_sin = math.sin(math.radians(yaw_deg))
        self.v0 = int(max(0, math.ceil(horizon_row + margin_px)))  # first row used
        v, u = np.mgrid[self.v0:height, 0:width:col_step].astype(np.float64)
        X, Y = self.pixel_to_ground(u, v)
        self.X = X.astype(np.float32)    # m forward of the camera, along the direction of travel
        self.Y = Y.astype(np.float32)    # m right of the camera, relative to the direction of travel

    def pixel_to_ground(self, u, v):
        """Project pixel-center coordinates onto the ground in travel axes."""
        xr = (u + 0.5 - self.w / 2.0) / self.fx
        yr = (v + 0.5 - self.h / 2.0) / self.f
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        down = yr * cp + sp
        fwd = cp - yr * sp
        s = np.where(down > 1e-6, self.cam_h / np.maximum(down, 1e-6), np.inf)
        if self.yaw_deg:
            fwd, xr = self._yaw_cos * fwd - self._yaw_sin * xr, self._yaw_sin * fwd + self._yaw_cos * xr
        return s * fwd, s * xr

    @classmethod
    def from_config(cls, config_dir, camera, focal_px=None, horizon_row=None, focal_x_px=None):
        g = json.loads((Path(config_dir).expanduser() / 'camera_geometry.json').read_text(encoding='utf-8'))
        return cls.from_geometry(g, camera, focal_px, horizon_row, focal_x_px)

    @classmethod
    def from_geometry(cls, g, camera, focal_px=None, horizon_row=None, focal_x_px=None):
        cam = g[camera]
        return cls(g['image_width_px'], g['image_height_px'], focal_px or cam.get('focal_y_px', g['focal_length_px']),
                   cam['horizon_row_px'] if horizon_row is None else horizon_row,
                   cam.get('camera_height_m', g['camera_height_m']),
                   focal_x_px=focal_x_px or cam.get('focal_x_px', focal_px or g.get('focal_x_px')),
                   yaw_deg=cam.get('yaw_deg', 0.))

    def ground_to_pixel(self, X, Y, horizon_row=None):
        """Inverse map (for tests and drawing). X, Y arrays in m -> u, v pixels."""
        pitch = self.pitch if horizon_row is None else math.atan2(self.h / 2 - horizon_row, self.f)
        cp, sp = math.cos(pitch), math.sin(pitch)
        if self.yaw_deg:
            X, Y = self._yaw_cos * X + self._yaw_sin * Y, -self._yaw_sin * X + self._yaw_cos * Y
        # camera frame: z along the optical axis, y down
        zc = X * cp + self.cam_h * sp
        yc = self.cam_h * cp - X * sp
        return self.w / 2.0 + self.fx * Y / zc - 0.5, self.h / 2.0 + self.f * yc / zc - 0.5


class LaneDetector:
    def __init__(self, cam, lane_width=LANE_WIDTH_M, max_range=4.0, max_points=3000, dark_ratio=0.7,
                 dark_delta=20, max_psi=0.27, seed=0, tile_seams=False):
        self.cam, self.lane_w, self.max_range = cam, lane_width, max_range
        self.max_points, self.dark_ratio, self.dark_delta, self.max_psi = max_points, dark_ratio, dark_delta, max_psi
        self.scale = 1.0          # true / measured lane width, smoothed
        self.rng = np.random.default_rng(seed)
        self.bin = 0.02
        self.edges = np.arange(-2.6, 2.6 + 1e-9, self.bin)
        self.last = None          # debug data for draw()
        self.tile_seams = tile_seams
        if tile_seams:
            if cv2 is None:
                raise RuntimeError('Tile seam detection requires OpenCV')
            if max_range <= .75:
                raise ValueError('Tile seam detection requires max_range above 0.75 m')
            # Sample at fixed ground spacing so the filter spans the same
            # physical width at every distance, even when a seam is subpixel.
            self._seam_x, self._seam_y = np.meshgrid(
                np.arange(0.50, max_range, 0.035, dtype=np.float32),
                np.arange(-2.2, 2.2, 0.02, dtype=np.float32), indexing='ij')
            u, v = cam.ground_to_pixel(self._seam_x, self._seam_y)
            self._seam_maps = cv2.convertMaps(u.astype(np.float32), v.astype(np.float32), cv2.CV_16SC2)
            self._seam_valid = (u >= 1) & (u <= cam.w-2) & (v >= cam.v0) & (v <= cam.h-2)
            visible = self._seam_valid
            self._seam_valid = visible[:, 3:-3] & visible[:, :-6] & visible[:, 6:]

    def _seam_points(self, gray):
        ground = cv2.remap(gray, *self._seam_maps, cv2.INTER_LINEAR).astype(np.float32)
        # A seam must be locally darker than concrete on both sides. This
        # rejects one-sided shadows and bright/dark transitions between tiles.
        valley = np.minimum(ground[:, :-6], ground[:, 6:]) - ground[:, 3:-3]
        keep = self._seam_valid & (valley >= 4.)
        X, Y, weight = self._seam_x[:, 3:-3][keep], self._seam_y[:, 3:-3][keep], valley[keep]
        if len(X) > self.max_points:
            selected = np.argpartition(weight, -self.max_points)[-self.max_points:]
            X, Y, weight = X[selected], Y[selected], weight[selected]
        return X, Y, weight

    # ---- steps -------------------------------------------------------------------------------------------------
    def ground_points(self, gray):
        roi = gray[self.cam.v0:, ::self.cam.col_step].astype(np.int16)
        # background brightness per row: 75th percentile, then the max over +-30 rows, so a tape band that fills
        # whole rows (near the camera) is still darker than its background
        p75 = np.percentile(roi, 75, axis=1)
        r = 30
        padded = np.pad(p75, r, mode='edge')
        bg = np.lib.stride_tricks.sliding_window_view(padded, 2 * r + 1).max(axis=1)[:, None]
        mask = (roi < bg * self.dark_ratio) & (roi < bg - self.dark_delta)
        vv, uu = np.nonzero(mask)
        X, Y = self.cam.X[vv, uu], self.cam.Y[vv, uu]
        keep = (X > 0.25) & (X < self.max_range) & (np.abs(Y) < 2.5)
        X, Y = X[keep], Y[keep]
        if len(X) > self.max_points:
            i = self.rng.choice(len(X), self.max_points, replace=False)
            X, Y = X[i], Y[i]
        # far pixels cover more ground: weight ~ distance, so far line parts are not drowned by near ones
        return X.astype(np.float64), Y.astype(np.float64), np.clip(X, 0.3, self.max_range).astype(np.float64)

    def _hists(self, X, Y, wt, psis):
        nb = len(self.edges) - 1
        yp = -np.outer(np.sin(psis), X) + np.outer(np.cos(psis), Y)
        idx = np.floor((yp - self.edges[0]) / self.bin).astype(np.int64)
        ok = (idx >= 0) & (idx < nb)
        flat = (idx + nb * np.arange(len(psis))[:, None])[ok]
        h = np.bincount(flat, weights=np.broadcast_to(wt, yp.shape)[ok], minlength=nb * len(psis))
        h = h.reshape(len(psis), nb)
        return (h[:, :-2] + h[:, 1:-1] + h[:, 2:]) / 3.0  # 6 cm smoothing; bin k+1 centre

    def _score(self, h, balanced=False):
        """Lane evidence per direction: the best PAIR of line peaks one lane width apart (+-10 cm), left and right
        of the car, each above its side's median. Floor seams, cross tape and clutter rarely form such a pair
        (J19 floor mock-up 2026-12-02: plain sharpness and single-side peaks both picked plank seams)."""
        c = self.edges[1:-2] + self.bin / 2
        W = self.lane_w / self.scale
        hb = h - np.median(h, axis=1, keepdims=True)
        tol = int(round(0.10 / self.bin))
        pad = np.pad(hb, ((0, 0), (tol, tol)), mode='constant', constant_values=-1e9)
        dil = np.max(np.stack([pad[:, i:i + hb.shape[1]] for i in range(2 * tol + 1)]), axis=0)  # max within +-tol
        shift = int(round(W / self.bin))
        left = np.flatnonzero((c < -0.04) & (c > -1.25 * W))
        left = left[left + shift < hb.shape[1]]
        right_ok = c[left + shift] > 0.04
        left = left[right_ok]
        if len(left) == 0:
            return hb.max(axis=1)
        a, b = hb[:, left], dil[:, left + shift]
        if balanced:
            return np.minimum(a, b).max(axis=1)
        return (a + b).max(axis=1)

    def find_heading(self, X, Y, wt, balanced=False):
        coarse = np.arange(-self.max_psi, self.max_psi + 1e-9, 0.03)
        best = coarse[np.argmax(self._score(self._hists(X, Y, wt, coarse), balanced))]
        fine = np.arange(best - 0.03, best + 0.03 + 1e-9, 0.005)
        sc = self._score(self._hists(X, Y, wt, fine), balanced)
        k = int(np.argmax(sc))
        psi = fine[k]
        if 0 < k < len(fine) - 1:  # parabolic refinement
            d = sc[k - 1] - 2 * sc[k] + sc[k + 1]
            if d < 0:
                psi += 0.005 * 0.5 * (sc[k - 1] - sc[k + 1]) / d
        return float(psi)

    def detect(self, img):
        """img: upright HxW (gray) or HxWx3 (BGR) uint8. Returns the /race/lane fields (without stamp/camera)."""
        if img.ndim == 2:
            gray = img
        elif cv2 is not None:
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        else:
            gray = (0.114 * img[..., 0] + 0.587 * img[..., 1] + 0.299 * img[..., 2]).astype(np.uint8)
        if self.tile_seams:
            road = gray[self.cam.v0:min(self.cam.h, int(self.cam.horizon_row) + 165)]
            # Clipped concrete has lost the weak contrast this mode relies on.
            # Fail closed before a bright cluttered view supplies a false pair
            # or sends an unbounded number of texture votes through Hough.
            if np.mean(road >= 252) > .02:
                self.last = None
                return {'lateral_offset_m': 0., 'heading_err_rad': 0., 'lane_width_m': self.lane_w,
                        'confidence': 0., 'tape_distance_m': None}
        if self.tile_seams and (lines := self._thin_image_seams(gray)) is not None:
            self._tile_tape(gray, lines)
            return lines
        X, Y, wt = self.ground_points(gray)
        out = self._detect_points(X, Y, wt, (X, Y))
        if not self.tile_seams:
            return out
        if self.last and self.last['left'] is not None and self.last['right'] is not None and out['confidence'] >= 0.7:
            self._tile_tape(gray, out)
            return out
        dark_debug = self.last
        Xs, Ys, weights = self._seam_points(gray)
        seam = self._detect_points(Xs, Ys, weights, (X, Y), require_pair=True)
        if seam['confidence'] >= 0.5:
            self._tile_tape(gray, seam)
            return seam
        self.last = dark_debug
        if dark_debug:
            self._tile_tape(gray, out)
        return out

    def _tile_tape(self, gray, result):
        """Require a dark band against nearby pavement across most of the lane."""
        d = self.last
        along = np.arange(.30, self.max_range, .018, dtype=np.float32)[:, None]
        across = (d['centre'] + np.linspace(-.40, .40, 27, dtype=np.float32) * self.lane_w)[None, :]
        c, s = math.cos(d['psi']), math.sin(d['psi'])
        scale = d.get('projection_scale', self.scale)
        def sample(distance):
            x, y = (distance*c - across*s)/scale, (distance*s + across*c)/scale
            u, v = self.cam.ground_to_pixel(x, y, d.get('horizon_row'))
            pixels = cv2.remap(gray, u.astype(np.float32), v.astype(np.float32),
                               cv2.INTER_LINEAR).astype(np.float32)
            return pixels, (u >= 1) & (u < self.cam.w-1) & (v >= self.cam.v0) & (v < self.cam.h-1)
        middle, visible = sample(along)
        near, near_visible = sample(along - .07)
        far, far_visible = sample(along + .07)
        background = np.minimum(near, far)
        dark = (middle < .68 * background) & (background - middle >= 18)
        band = (dark & visible & near_visible & far_visible).sum(axis=1) >= 19
        first = np.flatnonzero(band)
        tape = float(along[first[0], 0]) if first.size else None
        result['tape_distance_m'] = tape
        d['tape'] = tape

    def _thin_image_seams(self, gray):
        """Find a projected pair before a subpixel seam can vanish in the ground grid."""
        cam = self.cam
        last_row = min(cam.h, int(cam.horizon_row) + 165)
        road = gray[cam.v0:last_row].astype(np.float32)
        smooth = cv2.GaussianBlur(road, (1, 5), .95)
        ridge = np.zeros_like(smooth)
        for k in (2, 3, 5):
            local = .5 * (smooth[:, :-2*k] + smooth[:, 2*k:]) - smooth[:, k:-k]
            np.maximum(ridge[:, k:-k], local, out=ridge[:, k:-k])
        # Retain the weak ridge core: a higher cutoff fragments the real
        # night seams and sends otherwise usable frames to the slow fallback.
        mask = (ridge >= 3.0).astype(np.uint8)
        # One-degree voting keeps the faint ridge pixels without spending
        # most of the Pi frame budget on half-degree Hough bins. Returned
        # segment endpoints still provide the continuous slope below.
        segments = cv2.HoughLinesP(mask, 1., np.pi / 180, 20, minLineLength=32, maxLineGap=13)
        if segments is None:
            return None

        mount_yaw = math.radians(cam.yaw_deg)
        # Yawed calibrations use the pinhole model's half-pixel coordinates.
        # Keep the original image fit for the common zero-yaw calibration.
        pixel_center_shift = .5 if mount_yaw else 0.
        centre_u = cam.w / 2 - pixel_center_shift
        horizon_v = cam.horizon_row - pixel_center_shift
        vanishing_heading_limit = math.atan(115 / cam.fx)
        vanishing_ray_scale = math.cos(cam.pitch) / cam.fx
        left, right = [], []
        for u1, v1, u2, v2 in segments.reshape(-1, 4):
            if abs(v2-v1) < 10:
                continue
            slope = (u2-u1) / (v2-v1)
            if not .55 <= abs(slope) <= 6.:
                continue
            at_horizon = u1 + slope * (horizon_v - cam.v0 - v1)
            if mount_yaw:
                heading = mount_yaw + math.atan((at_horizon - centre_u) * vanishing_ray_scale)
                if abs(heading) > vanishing_heading_limit:
                    continue
            elif abs(at_horizon - centre_u) > 115:
                continue
            length = math.hypot(u2-u1, v2-v1)
            (left if slope < 0 else right).append((slope, at_horizon, length))

        best = None
        for l in sorted(left, key=lambda s: -s[2])[:8]:
            for r in sorted(right, key=lambda s: -s[2])[:8]:
                separation = r[0] - l[0]
                delta_horizon = (l[1] - r[1]) / separation
                vanishing_x = l[1] + delta_horizon * l[0]
                pitch = math.atan2(cam.h / 2 - cam.horizon_row - delta_horizon, cam.f)
                vanishing_ray = (vanishing_x - centre_u) / cam.fx
                camera_heading = math.atan(vanishing_ray * math.cos(pitch) if mount_yaw else vanishing_ray)
                heading = mount_yaw + camera_heading
                # The spacing of the projected edge slopes corresponds to
                # the lateral distance between the two ground-plane lines.
                metres_per_slope = cam.cam_h * cam.f * math.cos(camera_heading) / (cam.fx * math.cos(pitch))
                raw_width = separation * metres_per_slope
                if (abs(delta_horizon) > 28 or abs(heading) > self.max_psi - .03 or
                        not .80 * self.lane_w <= raw_width <= 1.18 * self.lane_w):
                    continue
                rank = min(l[2], r[2]) + .35 * max(l[2], r[2]) - abs(delta_horizon)
                if best is None or rank > best[0]:
                    best = rank, l, r, heading, raw_width, delta_horizon, camera_heading, pitch
        if best is None or min(best[1][2], best[2][2]) < 60:
            return None

        _, l, r, psi, raw_width, delta_horizon, camera_heading, pitch = best
        # Use the known tile width as the metric scale for this recovery path.
        # The independent projection width is kept in debug for calibration.
        # Pitch adds the same image slope to both edges when the lane is oblique to the camera.
        slope_bias = -math.tan(camera_heading) * math.sin(pitch) * cam.fx / cam.f if mount_yaw else 0.
        boundary_left = float(self.lane_w * (l[0] - slope_bias) / (r[0] - l[0]))
        boundary_right = boundary_left + self.lane_w
        centre = (boundary_left + boundary_right) / 2
        self.last = {'psi': psi, 'left': boundary_left, 'right': boundary_right, 'centre': centre,
                     'tape': None, 'n': len(segments), 'raw_width_m': raw_width,
                     'horizon_row': float(cam.horizon_row + delta_horizon),
                     'projection_scale': float(self.lane_w / raw_width),
                     'image_lines': ((float(l[0]), float(l[1])), (float(r[0]), float(r[1]))),
                     'line_support_px': min(l[2], r[2])}
        return {'lateral_offset_m': centre, 'heading_err_rad': psi, 'lane_width_m': self.lane_w,
                'confidence': .70, 'tape_distance_m': None}

    def _detect_points(self, X, Y, wt, tape_points, require_pair=False):
        out = {'lateral_offset_m': 0.0, 'heading_err_rad': 0.0, 'lane_width_m': self.lane_w, 'confidence': 0.0,
               'tape_distance_m': None}
        self.last = None
        if len(X) < 30:
            return out
        psi = self.find_heading(X, Y, wt, balanced=require_pair)
        if abs(psi) > self.max_psi - 0.03:  # best fit at the search limit = no real lane in view
            return out
        c, s = math.cos(psi), math.sin(psi)
        yp, xp = -X * s + Y * c, X * c + Y * s
        h = self._hists(X, Y, wt, np.array([psi]))[0]
        centres = self.edges[1:-2] + self.bin / 2
        total = wt.sum()
        need = 0.04 * total  # a line needs >= 4 % of all dark weight and >= 0.6 m of visible length (below)

        def peak(lo, hi):
            m = (centres > lo) & (centres < hi)
            if not m.any():
                return None
            k = np.flatnonzero(m)[np.argmax(h[m])]
            near = np.abs(yp - centres[k]) < 0.06
            if not near.any() or wt[near].sum() < need or np.ptp(xp[near]) < 0.6:
                return None
            if require_pair:
                # Count supported longitudinal sections. A transverse seam
                # or isolated dark speckles cannot supply this evidence.
                counts = np.bincount(np.maximum(0, np.floor(xp[near] / 0.20).astype(int)))
                populated = counts >= 4
                if len(counts) < 5 or not np.any(np.convolve(populated, np.ones(5, dtype=int), 'valid') == 5):
                    return None
            return float(np.average(yp[near], weights=wt[near])), float(wt[near].sum())

        W = self.lane_w / self.scale  # expected width in raw (unscaled) ground units
        left = peak(-1.25 * W, -0.04)
        right = peak(0.04, 1.25 * W)
        conf = 0.0
        if left and right:
            width = right[0] - left[0]
            agree = abs(width - W) / W
            if agree > (0.10 if require_pair else 0.30):
                left, right = (left, None) if left[1] >= right[1] else (None, right)
            else:
                self.scale = float(np.clip(0.8 * self.scale + 0.2 * self.lane_w / width, 0.7, 1.4))
                conf = float(np.clip(1.0 - 2.0 * agree, 0.5, 1.0))
                centre = (left[0] + right[0]) / 2
                out['lane_width_m'] = width * self.scale
        if conf == 0.0 and (left or right) and not require_pair:
            centre = left[0] + W / 2 if left else right[0] - W / 2
            conf = 0.55  # one line + known width: usable, but say so
        if conf == 0.0:
            return out
        k = self.scale
        out['lateral_offset_m'] = centre * k       # centre to the right of the car = car left of centre (+)
        out['heading_err_rad'] = psi
        out['confidence'] = conf
        # tape: a dark band across the lane interior, between the lines (8 cm clear of each)
        lo = (left[0] if left else centre - W / 2) + 0.08
        hi = (right[0] if right else centre + W / 2) - 0.08
        # Only the original strong-dark evidence is eligible for tape. Pale
        # seams crossing the lane do not become braking markers.
        tx, ty = tape_points
        tape_y = -tx * s + ty * c
        inner = (tape_y > lo) & (tape_y < hi)
        tape = None
        if inner.sum() > 20:
            xs, ys = tx[inner] * c + ty[inner] * s, tape_y[inner]
            for x0 in np.arange(0.3, self.max_range, 0.04):
                band = (xs >= x0) & (xs < x0 + 0.08)
                if band.sum() < 15:
                    continue
                slots = np.unique(np.floor((ys[band] - lo) / 0.05))
                if len(slots) * 0.05 >= 0.5 * (hi - lo):
                    tape = float(xs[band].min())
                    break
        out['tape_distance_m'] = None if tape is None else tape * k
        self.last = {'psi': psi, 'left': left and left[0], 'right': right and right[0], 'centre': centre,
                     'tape': tape, 'n': len(X)}
        return out

    def draw(self, img):
        """Overlay the last detection on a BGR copy (lines green, centre blue, tape red)."""
        import cv2
        out = img.copy() if img.ndim == 3 else cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        cv2.line(out, (0, self.cam.v0), (self.cam.w - 1, self.cam.v0), (128, 128, 128), 1)
        d = self.last
        if not d:
            return out
        c, s = math.cos(d['psi']), math.sin(d['psi'])
        xs = np.linspace(0.3, self.max_range, 40)

        def poly(lat, colour):
            scale = d.get('projection_scale', 1.)
            X, Y = (xs * c - lat * s) / scale, (xs * s + lat * c) / scale
            u, v = self.cam.ground_to_pixel(X, Y, d.get('horizon_row'))
            pts = np.stack([u, v], 1).astype(np.int32)
            cv2.polylines(out, [pts], False, colour, 2)

        for lat, col in ((d['left'], (0, 255, 0)), (d['right'], (0, 255, 0)), (d['centre'], (255, 128, 0))):
            if lat is not None:
                poly(lat, col)
        if d['tape'] is not None:
            lats = np.linspace(d['centre'] - 0.7, d['centre'] + 0.7, 20)
            scale = d.get('projection_scale', 1.)
            X, Y = (d['tape'] * c - lats * s) / scale, (d['tape'] * s + lats * c) / scale
            u, v = self.cam.ground_to_pixel(X, Y, d.get('horizon_row'))
            cv2.polylines(out, [np.stack([u, v], 1).astype(np.int32)], False, (0, 0, 255), 2)
        return out
