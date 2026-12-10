"""Seeded Friday Event 3 scenarios and their matching static costmaps."""
import json
import math
from pathlib import Path
import random


ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT / 'ros2_ws/src/robot_navigation/config'
OPPONENT_LIDAR_RANGE_M = 12.
STRONG_HUNTER_MEMORY = dict(memory_s=8., memory_lead_s=1.5)
STRONG_LEGACY = dict(speed_mps=1.35, sensing_fov_deg=180., **STRONG_HUNTER_MEMORY)
# Match2d strong_hybrid uses a 30 cm square differential-drive body and forward sensors.
# Mount heights are unmeasured. These planes model the low LiDAR below the 8 in cover
# and the high stereo camera above it, using the existing 17 cm and 30 cm fixture planes.
STRONG_HYBRID = dict(
    length_m=.30, width_m=.30, speed_mps=1.35,
    sensing_fov_deg=180., sensing_height_m=.15,
    camera_range_m=8., camera_fov_deg=90., camera_height_m=.28,
)


def friday_scenario(role: str, seed: int, opponent_height_m: float, opponent_kind: str = 'typical') -> dict:
    """Mirror match2d's layout draw and Hunter heading, independently of the opponent height."""
    if role not in ('evader', 'hunter'):
        raise ValueError(f'Invalid Friday Event 3 role: {role}')
    if opponent_height_m not in (.17, .30):
        raise ValueError('Friday opponent height must be 0.17 or 0.30 m')
    if opponent_kind not in ('typical', 'strong', 'strong_hybrid', 'strong_legacy'):
        raise ValueError(f'Invalid Friday Event 3 opponent: {opponent_kind}')
    if opponent_kind == 'strong_legacy' and role != 'evader':
        raise ValueError('The strong_legacy opponent is a scripted Hunter for our Evader')
    blocks = json.loads((CONFIG / 'event_blocks.json').read_text())
    posts = json.loads((CONFIG / 'event_posts.json').read_text())
    layout = random.Random(f'coin/{seed}').choice(('ccw', 'cw'))
    dimensions = blocks['block_size_m']
    covers = [
        dict(x=b['x'], y=b['y'], yaw=b['yaw_rad'], length_m=dimensions['length'],
             width_m=dimensions['width'], height_m=dimensions['height'])
        for b in blocks['layouts'][layout]
    ]
    hunter_yaw = random.Random(seed * 101 + 3).uniform(-math.pi, math.pi)
    evader_yaw = random.Random(f'evader-start/{seed}').uniform(-math.pi, math.pi)
    rng = random.Random(f'friday-opponent/{seed}')
    post = rng.choice(posts)
    sx, sy = post['outward']
    hide_distance = rng.uniform(1.1, 2.9)
    hide = [post['center'][0] + hide_distance * sx, post['center'][1] + hide_distance * sy]
    opponent_role = 'hunter' if role == 'evader' else 'evader'
    # Our stationary Hunter occupies the origin during deployment, so the
    # fixture Evader enters on the selected quadrant's approach from 0.85 m out.
    start = [0., 0.] if opponent_role == 'hunter' else [.85 * sx, .85 * sy]
    patrol = [[r * math.cos(hunter_yaw + i * math.pi / 2),
               r * math.sin(hunter_yaw + i * math.pi / 2)]
              for r in (4.5, 8., 11.5) for i in range(4)]
    obstacles = [[c[k] for k in ('x', 'y', 'yaw', 'length_m', 'width_m', 'height_m')] for c in covers]
    sensor_obstacles = list(obstacles)
    for p in posts:
        nx, ny = p['outward']
        ox, oy = p['opening']
        depth, width = p['pocket_depth_m'], p['pocket_width_m']
        back = p['depth_m'] - depth
        arm = (p['width_m'] - width) / 2
        height = dimensions['height']
        obstacles.append([*p['center'], p['yaw'], p['depth_m'], p['width_m'], height])
        sensor_obstacles.append([ox - nx * (depth + back / 2), oy - ny * (depth + back / 2),
                                 p['yaw'], back, p['width_m'], height])
        for side in (-1, 1):
            offset = side * (width / 2 + arm / 2)
            sensor_obstacles.append([ox - nx * depth / 2 - ny * offset,
                                     oy - ny * depth / 2 + nx * offset, p['yaw'], depth, arm, height])
    opponent = dict(
        id=f'scripted_{opponent_role}', policy='typical_diff', role=opponent_role,
        points=[start], parked_yaw=hunter_yaw if opponent_role == 'hunter' else evader_yaw,
        spawn_at_s=60. if opponent_role == 'hunter' else 0., move_at_s=63. if opponent_role == 'hunter' else 0.,
        length_m=.4, width_m=.25, height_m=opponent_height_m, speed_mps=1., yaw_rate_rps=2.5,
        sensing_range_m=OPPONENT_LIDAR_RANGE_M, sensing_height_m=opponent_height_m - .02,
        obstacles=obstacles, sensor_obstacles=sensor_obstacles, patrol=patrol, hide=hide,
        escape=[-4. * sx, -4. * sy], field_limit_m=14.74,
    )
    if opponent_kind == 'strong_legacy':
        opponent.update(STRONG_LEGACY)
    elif opponent_kind in ('strong', 'strong_hybrid'):
        opponent.update(STRONG_HYBRID)
        if opponent_role == 'hunter':
            opponent.update(STRONG_HUNTER_MEMORY)
    return dict(name=f'friday_{role}_seed{seed}_opp{round(100 * opponent_height_m):02d}'
                     + (f'_{opponent_kind}' if opponent_kind != 'typical' else ''),
                role=role, seed=seed, block_layout=layout, friday=True, rules='event3_friday',
                start_pose=[0., 0., evader_yaw if role == 'evader' else hunter_yaw],
                maximum_wall_s=205., covers=covers, opponent=opponent)


def write_friday_geofence_map(base_yaml: Path, output: Path, scenario: dict) -> Path:
    """Rasterize the four physical boxes onto a copy of the U-post geofence map."""
    from PIL import Image, ImageDraw
    import yaml

    base_yaml, output = Path(base_yaml), Path(output)
    parameters = yaml.safe_load(base_yaml.read_text())
    resolution = parameters['resolution']
    origin_x, origin_y, origin_yaw = parameters['origin']
    if origin_yaw != 0 or parameters['negate'] != 0:
        raise ValueError('Expected the unrotated Events geofence with dark occupied pixels')
    with Image.open(base_yaml.parent / parameters['image']) as source:
        image = source.convert('L')
    draw = ImageDraw.Draw(image)
    for cover in scenario['covers']:
        c, s = math.cos(cover['yaw']), math.sin(cover['yaw'])
        length, width = cover['length_m'] / 2, cover['width_m'] / 2
        polygon = []
        for a, b in ((length, width), (-length, width), (-length, -width), (length, -width)):
            x, y = cover['x'] + c * a - s * b, cover['y'] + s * a + c * b
            polygon.append(((x - origin_x) / resolution, image.height - 1 - (y - origin_y) / resolution))
        draw.polygon(polygon, fill=0)
    output.mkdir(parents=True, exist_ok=True)
    map_yaml = output / 'friday_geofence.yaml'
    parameters['image'] = 'friday_geofence.pgm'
    image.save(output / parameters['image'])
    map_yaml.write_text(yaml.safe_dump(parameters, sort_keys=False))
    return map_yaml


def check_controller_options(controller: str, forward_only: bool) -> None:
    """event_match option rule: the simple follower (Event 3 and the Friday Event 4 Trader) has no forward-only policy."""
    if controller == 'simple' and forward_only:
        raise ValueError('The simple controller does not support the forward-only QA policy')
