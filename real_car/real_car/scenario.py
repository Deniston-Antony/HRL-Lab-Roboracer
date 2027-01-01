"""Test scenarios for the simulator: a copy of a map with boxes drawn in.

Only the simulator gets the copy. All other nodes keep the normal map, so a box is an unknown obstacle
for them, like on the real track.

    ros2 run real_car scenario lab_ws26 5:-0.2 15:-0.2      boxes at s:d on the raceline [m] (or s:d:size, default 0.3)
    -> ~/ws/data/scenarios/lab_ws26_boxes.yaml              watch it: ./rc.sh race sim_map:=<this file>
"""
import csv
import os
import sys

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from PIL import Image, ImageDraw

from obstacle_perception.track import Track


def map_dir(name):
    return os.path.join(get_package_share_directory('core'), 'maps', name)


def load_raceline(map_name, raceline='min_curve'):
    """Columns of plans/<raceline>.csv as arrays, and the Track (s, d <-> x, y)."""
    path = f'{map_dir(map_name)}/plans/{raceline}.csv'
    if not os.path.exists(path):
        sys.exit(f'No raceline {raceline} for the map {map_name}: {path} does not exist')
    with open(path) as f:
        rows = list(csv.DictReader(f))
    line = {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}
    return line, Track(line['x_m'], line['y_m'], line['d_left'], line['d_right'])


def draw_boxes(map_name, track, boxes, out):
    """Write out.png and out.yaml = the map with boxes [(s, d, size), ...]. Returns the yaml path."""
    with open(f'{map_dir(map_name)}/{map_name}.yaml') as f:
        meta = yaml.safe_load(f)
    img = Image.open(f"{map_dir(map_name)}/{meta['image']}").convert('L')
    draw = ImageDraw.Draw(img)
    for s, d, size in boxes:
        (x,), (y,) = track.to_cartesian(s, d)
        yaw, h = track.heading(s)[0], size / 2
        corners = [(x + np.cos(yaw) * u - np.sin(yaw) * v, y + np.sin(yaw) * u + np.cos(yaw) * v)
                   for u, v in ((h, h), (h, -h), (-h, -h), (-h, h))]
        # image row 0 is the top of the map, the origin is the bottom left corner
        draw.polygon([((cx - meta['origin'][0]) / meta['resolution'],
                       img.height - (cy - meta['origin'][1]) / meta['resolution']) for cx, cy in corners], fill=0)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    img.save(f'{out}.png')
    with open(f'{out}.yaml', 'w') as f:
        yaml.safe_dump({**meta, 'image': os.path.basename(out) + '.png'}, f)
    return f'{out}.yaml'


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    name = sys.argv[1]
    try:
        boxes = [tuple((list(map(float, b.split(':'))) + [0.3])[:3]) for b in sys.argv[2:]]
    except ValueError:
        sys.exit('A box is s:d or s:d:size in metres, e.g. 5:-0.2')
    track = load_raceline(name)[1]
    for s, d, size in boxes:
        (left,), (right,) = track.bounds(s)
        print(f'box at s = {s} m, d = {d} m: {left - d - size / 2:.2f} m free on the left, {right + d - size / 2:.2f} m on the right')
    print('->', draw_boxes(name, track, boxes, os.path.expanduser(f'~/ws/data/scenarios/{name}_boxes')))


if __name__ == '__main__':
    main()
