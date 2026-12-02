"""Turn a map of an open room with one obstacle in the middle into a ring track around it.

map_converter.py needs a closed track: a free corridor between an inner wall and an
outer wall. The practice room only has the island (a duct hose on the floor), with
no outer track wall. This script keeps only the free space within RING_WIDTH meters
of the island, paints everything else as wall, and saves the result as a new map
that map_converter.py can read.

usage (from the Raceline-Optimization folder):
    python3 make_island_track.py real_map2                 # writes maps/real_map2_ring.pgm/.yaml
    python3 make_island_track.py real_map2 --ring_width 1.2
then:
    python3 map_converter.py real_map2_ring
    python3 main_globaltraj_f110.py --map_name real_map2_ring     (in the docker container)
"""
import argparse
import os

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage

parser = argparse.ArgumentParser()
parser.add_argument('map_name', help='map in maps/ (without extension)')
parser.add_argument('--ring_width', type=float, default=1.3,
                    help='how far from the island the track reaches, in meters (default 1.3)')
parser.add_argument('--out', default=None, help='output map name (default <map_name>_ring)')
args = parser.parse_args()

here = os.path.dirname(os.path.abspath(__file__))
maps = os.path.join(here, 'maps')
out_name = args.out or args.map_name + '_ring'

with open(os.path.join(maps, args.map_name + '.yaml')) as f:
    meta = yaml.safe_load(f)
res = meta['resolution']
img_path = os.path.join(maps, meta['image'])
img = np.array(Image.open(img_path))            # row 0 = top of the map
h, w = img.shape

free = img > 210             # white (same threshold as map_converter.py)

# Everything that is not free and is connected to the map border is the room walls
# plus the unknown area outside. What is left are obstacles standing inside the room
# (each one is its walls plus the unknown cells inside it). The biggest is the island.
labels, n = ndimage.label(~free, structure=np.ones((3, 3)))
border = np.unique(np.concatenate([labels[0], labels[-1], labels[:, 0], labels[:, -1]]))
sizes = ndimage.sum(np.ones_like(labels), labels, index=range(n + 1))
sizes[border] = 0
sizes[0] = 0
best = int(np.argmax(sizes))
if sizes[best] < 20:
    raise SystemExit('Could not find an island (an obstacle that does not touch the room walls).')

island = ndimage.binary_fill_holes(labels == best)
ys, xs = np.nonzero(island)
print(f'island: {island.sum()} px, '
      f'x {meta["origin"][0] + xs.min() * res:.2f}..{meta["origin"][0] + xs.max() * res:.2f} m, '
      f'y {meta["origin"][1] + (h - 1 - ys.max()) * res:.2f}..{meta["origin"][1] + (h - 1 - ys.min()) * res:.2f} m')

# Track = free cells within ring_width of the island, connected to the island.
dist = ndimage.distance_transform_edt(~island) * res
track = free & (dist <= args.ring_width) & ~island
lab, _ = ndimage.label(track)
touching = np.unique(lab[ndimage.binary_dilation(island, iterations=2) & track])
track = np.isin(lab, touching[touching > 0])

# Make sure it is a closed ring: the track must surround the island.
if ndimage.binary_fill_holes(track)[island].mean() < 0.95:
    raise SystemExit('The track does not go all the way around the island. '
                     'Increase --ring_width or check the map for walls close to the island.')

print(f'track: {track.sum()} px')

out = np.zeros_like(img)          # everything is wall ...
out[track] = 254                  # ... except the track
Image.fromarray(out).save(os.path.join(maps, out_name + '.pgm'))
meta_out = dict(meta, image=out_name + '.pgm')
with open(os.path.join(maps, out_name + '.yaml'), 'w') as f:
    yaml.safe_dump(meta_out, f, sort_keys=False)
print(f'saved maps/{out_name}.pgm and maps/{out_name}.yaml')
