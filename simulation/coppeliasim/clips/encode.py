"""Edit the whole-match frames: fast-forward deployment/search, real time from the flee, labels."""
import glob, json, os, sys
import cv2
frames_dir, result_file, scenario_file, out = sys.argv[1:5]
fps = 10.
r = json.load(open(result_file)); sc = json.load(open(scenario_file)); opp = sc['opponent']
states = [(t['elapsed_s'], t['state']) for t in r['transitions']]
beeps = r['referee']['beeps']; core = (r.get('referee') or {}).get('core', {})
end_t = r['referee']['elapsed_s']
deploy_len = sum(((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2) ** .5 for a, b in zip(opp['deploy_points'], opp['deploy_points'][1:]))
parked_at = opp['deploy_at_s'] + deploy_len / opp['deploy_speed_mps']
flee = r['referee'].get('opponent_move_at_s') or opp['move_at_s']
files = sorted(glob.glob(os.path.join(frames_dir, 'f_*.jpg')), key=lambda f: float(os.path.basename(f)[2:-4]))
def speed(t):
    return 6 if t < 60 else 3 if t < flee - 1 else 1
font = cv2.FONT_HERSHEY_SIMPLEX
def text(img, s, org, scale=.85, colour=(255, 255, 255)):
    cv2.putText(img, s, org, font, scale, (0, 0, 0), 5, cv2.LINE_AA); cv2.putText(img, s, org, font, scale, colour, 2, cv2.LINE_AA)
h, w = cv2.imread(files[0]).shape[:2]
vw = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'mp4v'), fps, (w, h)); n = 0; last_kept = -1e9
for f in files:
    t = float(os.path.basename(f)[2:-4])
    if t > end_t + 3: break
    k = speed(t)
    if t - last_kept < k / fps - 1e-6: continue
    last_kept = t; img = cv2.imread(f)
    hs = [s for tt, s in states if tt <= t]; hunter = 'waiting at the centre (hunt starts 1:00)' if t < 60 else (hs[-1] if hs else 'START')
    hunter = {'START': 'waiting at the centre', 'SEARCH': 'SEARCH - checking zone IV first', 'INTERCEPT': 'INTERCEPT - Evader spotted, cutting it off',
              'SHOOT': 'SHOOT', 'SHOT_WAIT': 'SHOT - waiting for the referee', 'DONE': 'DONE'}.get(hunter, hunter)
    evader = ('deploying' if t < parked_at else 'hiding in the post_3 pocket (hidden from LiDAR by the 8 in walls)' if t < flee
              else 'spotted the Hunter within 4.5 m - fleeing to its safe zone (zone II)')
    m, s = divmod(t, 60)
    text(img, 'Event 3 Search & Destroy - our Hunter vs scripted Evader   %d:%04.1f' % (m, s), (20, 38))
    text(img, 'Hunter: ' + hunter, (20, 76), .75); text(img, 'Evader: ' + evader, (20, 108), .75)
    if k > 1: text(img, '>> %dx' % k, (w - 120, 38), 1.0, (120, 220, 255))
    for b in beeps:
        if b['elapsed_s'] <= t <= b['elapsed_s'] + 3:
            text(img, 'BEEP! shot at %.2f m - %s' % (b['gap_m'], 'VALID HIT, Hunter wins' if b['valid'] else 'miss'),
                 (20, 160), 1.1, (80, 255, 80) if b['valid'] else (80, 80, 255))
    if core.get('result') == 'evader_extracted' and t >= end_t - .5:
        text(img, 'Evader reached its safe zone', (20, 160), 1.1, (80, 80, 255))
    text(img, 'CoppeliaSim sim time | oracle positions, 10 m range, blocked by posts | Evader scripted: flees when Hunter within 4.5 m', (20, h - 18), .55)
    vw.write(img); n += 1; last_img = img
for _ in range(int(15 * fps)): vw.write(last_img); n += 1  # hold the result 15 s
vw.release(); print(out, n, 'frames', '%.1f s' % (n / fps))
