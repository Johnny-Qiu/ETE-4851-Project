"""CPU YOLO inference and calibrated polar measurements for ``OpponentFusion``."""

import json
import math
from dataclasses import dataclass, replace
from pathlib import Path


@dataclass(frozen=True)
class RobotBox:
    """Detection bounds in original image pixel-edge coordinates (Ultralytics xyxy)."""

    xyxy: tuple[float, float, float, float]
    label: str
    confidence: float


class YoloOpponentDetector:
    def __init__(self, weights, *, confidence=0.25, imgsz=640):
        path = Path(weights).expanduser()
        if not weights or not path.exists():
            raise ValueError(f'YOLO weights do not exist: {path}')
        if not 0 < confidence <= 1 or imgsz <= 0:
            raise ValueError('YOLO confidence must be in (0, 1] and imgsz must be positive')
        # Keep Ultralytics and its CPU backend optional for existing perception nodes.
        from ultralytics import YOLO

        self.model = YOLO(str(path.resolve()), task='detect')
        self.confidence = confidence
        self.imgsz = imgsz

    def infer(self, bgr_image):
        """Return all model boxes for one upright BGR frame, before geometry checks."""
        result, = self.model.predict(bgr_image, device='cpu', conf=self.confidence, imgsz=self.imgsz, verbose=False)
        boxes = result.boxes
        if boxes is None:
            return ()
        return tuple(
            RobotBox(tuple(bounds), result.names[int(cls)], conf)
            for bounds, cls, conf in zip(boxes.xyxy.tolist(), boxes.cls.tolist(), boxes.conf.tolist())
        )


@dataclass(frozen=True)
class CameraProjection:
    width: int
    height: int
    fx: float
    fy: float
    horizon_row: float
    height_m: float
    lens_x: float
    cam_yaw: float

    def __post_init__(self):
        values = (self.width, self.height, self.fx, self.fy, self.horizon_row, self.height_m,
                  self.lens_x, self.cam_yaw)
        if (any(value is None or not math.isfinite(value) for value in values)
                or min(self.width, self.height, self.fx, self.fy, self.height_m) <= 0):
            raise ValueError('Camera projection needs finite calibration and positive image dimensions, focal lengths and height')

    @property
    def pitch_down_deg(self):
        """Downward tilt of the optical axis (deg), as _polar derives it from the horizon row."""
        return math.degrees(math.atan2(self.height / 2 - self.horizon_row, self.fy))

    def with_mount(self, pitch_down_deg=None, height_m=None):
        """The same camera re-tilted / re-mounted (2026-12-10: Johnny re-tilts the rear camera before J33 refits it).
        Keeps the calibrated value for None, a non-finite value, a pitch outside (-60, 89) deg or a height <= 0."""
        changes = {}
        if pitch_down_deg is not None and math.isfinite(pitch_down_deg) and -60 < pitch_down_deg < 89:
            changes['horizon_row'] = self.height / 2 - self.fy * math.tan(math.radians(pitch_down_deg))
        if height_m is not None and math.isfinite(height_m) and height_m > 0:
            changes['height_m'] = height_m
        return replace(self, **changes) if changes else self

    @classmethod
    def from_config(cls, config_dir, camera):
        cfg = Path(config_dir).expanduser() / 'camera_geometry.json'
        return cls.from_geometry(json.loads(cfg.read_text(encoding='utf-8')), camera)

    @classmethod
    def from_geometry(cls, geometry, camera):
        cam = geometry[camera]
        fy = cam.get('focal_y_px', geometry['focal_length_px'])
        fx = cam.get('focal_x_px', geometry.get('focal_x_px', fy))
        nominal_yaw = {'front': 0.0, 'rear': math.pi}[camera]
        return cls(geometry['image_width_px'], geometry['image_height_px'], fx, fy, cam['horizon_row_px'],
                   cam.get('camera_height_m', geometry['camera_height_m']), cam['lens_x_m'],
                   nominal_yaw - math.radians(cam.get('yaw_deg', 0.0)))

    def _polar(self, u, v, plane_height):
        """Ray-plane intersection at height above the ground in level lens axes."""
        pitch = math.atan2(self.height / 2 - self.horizon_row, self.fy)
        cp, sp = math.cos(pitch), math.sin(pitch)
        right = (u - self.width / 2) / self.fx
        row = (v - self.height / 2) / self.fy
        down = row * cp + sp
        forward = cp - row * sp
        height_delta = self.height_m - plane_height
        if abs(down) <= 1e-9 or forward <= 0 or height_delta * down <= 0:
            return None
        return math.atan2(-right, forward), height_delta / down * math.hypot(forward, right)

    def measure(self, box, t, *, pixel_sigma=2.0, target_height_m=None):
        """Return a fusion detection or ``None`` when the measurement is ill-conditioned.

        The default uses a visible box bottom on level ground. A measured target
        height opts into using the visible top, including for targets behind low
        cover. The detector alone cannot tell whether a box edge is occluded.
        The supplied pixel standard deviation describes uncertainty in the box
        edges. Calibration, terrain and target-height errors are additional.
        """
        if not math.isfinite(pixel_sigma) or pixel_sigma <= 0:
            raise ValueError('pixel_sigma must be finite and positive')
        if target_height_m is not None and (not math.isfinite(target_height_m) or target_height_m <= 0):
            raise ValueError('target_height_m must be finite and positive')
        x1, y1, x2, y2 = box.xyxy
        if not (0 < x1 < x2 < self.width and 0 <= y1 < y2 <= self.height):
            return None
        u = (x1 + x2) / 2.0
        v = y2 if target_height_m is None else y1
        if not 0 < v < self.height:
            return None
        plane_height = 0.0 if target_height_m is None else target_height_m
        centre = self._polar(u, v, plane_height)
        right = self._polar(u + pixel_sigma, v, plane_height)
        left = self._polar(u - pixel_sigma, v, plane_height)
        bottom = self._polar(u, v + pixel_sigma, plane_height)
        top = self._polar(u, v - pixel_sigma, plane_height)
        if any(point is None for point in (centre, right, left, bottom, top)):
            return None
        sigma_b, sigma_r = (math.hypot(r - l, b - a) / 2 for r, l, b, a in zip(right, left, bottom, top))
        bearing, range_m = centre
        return dict(t=t, bearing=bearing, range_m=range_m, sigma_r=sigma_r, sigma_b=sigma_b,
                    lens_x=self.lens_x, cam_yaw=self.cam_yaw, label=box.label, confidence=box.confidence,
                    xyxy=box.xyxy, range_method='ground' if target_height_m is None else 'target_height')
