#!/usr/bin/env python
# coding: utf-8

# # Map Converter
# This is a Jupyter Notebook to Convert a `.png` or `.pgm` + `.yaml` of a map into a `.csv` that can be fed into the TUMFTM functions.
# 
# High Level Steps:
# 1. Get the Euclidean Distance Transform of the map
# 2. Apply skeletonization to the map to extract centerlines
# 3. Run DFS to extract the centerline xy coordinates in order
# 4. Apply the transformations to go from pixel to meter coordinate frame
# 
# 
# Map Conditions:
# - Map edges should be well defined, inside should be white, walls are black and outside is grey

# In[169]:


import numpy as np
from skimage.morphology import skeletonize
import matplotlib.pyplot as plt
import yaml
import scipy
from scipy.ndimage import distance_transform_edt as edt
from PIL import Image
import os


# In[170]:


# 지도 이름: python3 map_converter.py <이름> 으로 바꿀 수 있습니다 (기본 my_map). 노트북에서 실행할 때 붙는 인자는 무시.
import sys
MAP_NAME = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("-") else "my_map"
# 중심선 점 간격(픽셀). python3 map_converter.py <이름> <간격>. 기본 40px(0.05m 지도에서 2m)는 시뮬레이션 트랙 기준.
# 작은 트랙(가운데 장애물 둘레 연습 트랙 등)은 10 정도로 줄여야 점이 충분히 나옵니다.
POINT_STEP = int(sys.argv[2]) if len(sys.argv) > 2 and sys.argv[2].isdigit() else 40

TRACK_WIDTH_MARGIN = 0.15 # Extra Safety margin, in meters


# In[171]:


# Modified from https://github.com/CL2-UWaterloo/Head-to-Head-Autonomous-Racing/blob/main/gym/f110_gym/envs/laser_models.py
# load map image

if os.path.exists(f"maps/{MAP_NAME}.png"):
    map_img_path = f"maps/{MAP_NAME}.png"
elif os.path.exists(f"maps/{MAP_NAME}.pgm"):
    map_img_path = f"maps/{MAP_NAME}.pgm"
else:
    raise Exception("Map not found!")

map_yaml_path = f"maps/{MAP_NAME}.yaml"
raw_map_img = np.array(Image.open(map_img_path).transpose(Image.FLIP_TOP_BOTTOM))
raw_map_img = raw_map_img.astype(np.float64)

plt.figure(figsize=(10, 10))
plt.imshow(raw_map_img, cmap='gray', origin='lower')


# In[172]:


# grayscale -> binary. Converts grey to black
map_img = raw_map_img.copy()
map_img[map_img <= 210.] = 0
map_img[map_img > 210.] = 1

# [LIMO] 트랙 안의 작은 검은 점(매핑 중 지나간 사람 다리, 라이다 잡음)을 지운다. 점마다 중심선이 그 둘레로
# 고리를 만들어서, 점 몇 개만 있어도 '고리 모양이 아닙니다' / '건너뜁니다'로 실패했다(12-14, 30x20 m 트랙 시험).
# 가장 긴 변이 SPECK_MAX_M 보다 작고 다른 벽과 떨어진 덩어리만 지운다. 연습실 가운데 섬(수 m)은 남는다.
SPECK_MAX_M = 0.4
with open(f"maps/{MAP_NAME}.yaml") as _f:
    _res = float(yaml.safe_load(_f)['resolution'])
_labels, _n = scipy.ndimage.label(map_img == 0, structure=np.ones((3, 3)))
_removed = 0
for _i, _sl in enumerate(scipy.ndimage.find_objects(_labels), start=1):
    if max(_sl[0].stop - _sl[0].start, _sl[1].stop - _sl[1].start) * _res < SPECK_MAX_M:
        map_img[_sl][_labels[_sl] == _i] = 1
        _removed += 1
print(f'트랙 안의 작은 점 {_removed}개 지움 ({SPECK_MAX_M} m 미만)')

map_height = map_img.shape[0]
# map_width = map_img.shape[1]
map_img
plt.figure(figsize=(10, 10))
plt.imshow(map_img, cmap='gray', origin='lower')


# In[173]:


plt.figure(figsize=(10, 10))
# Calculate Euclidean Distance Transform (tells us distance to nearest wall)
dist_transform = scipy.ndimage.distance_transform_edt(map_img)
# [LIMO] 한 바퀴만 매핑하면 벽이 군데군데 끊겨서 빈 공간이 볼록 튀어나오고, 그 때문에 중심선에 곁가지가 생긴다.
# 중심선을 찾을 때만 벽을 2칸(10cm) 두껍게 해서 작은 틈을 메운다. 트랙 폭(벽까지 거리)은 원래 지도(dist_transform)로 계산.
map_closed = 1 - scipy.ndimage.binary_dilation(map_img == 0, iterations=2)
dist_closed = scipy.ndimage.distance_transform_edt(map_closed)
plt.imshow(dist_transform, cmap='gray', origin='lower')


# In[174]:


# Threshold the distance transform to create a binary image
THRESHOLD = 0.45 # You should play around with this number. Is you say hairy lines generated, either clean the map so it is more curvy or increase this number
# [LIMO] 기준 폭: 예전에는 지도에서 가장 넓은 곳(dist_closed.max())이라, 출발 구역처럼 한 곳만 넓으면
# 문턱값이 좁은 구간의 폭보다 커져서 중심선이 끊겼다(12-14 시험: 1.6 m 트랙에 4 m 구간 하나 -> 실패).
# 가장 넓은 곳이 트랙의 보통 폭(빈 공간 뼈대 위 거리의 중앙값)의 1.8배를 넘을 때만 보통 폭을 기준으로 쓴다.
# 그 밖의 지도(연습실 링 1.15배, 시뮬레이션 my_map 1.41배)는 예전과 똑같이 처리해서 같은 경로가 나온다.
_med = np.median(dist_closed[skeletonize(dist_closed > 0)])
_ref = _med if dist_closed.max() > 1.8 * _med else dist_closed.max()
# [LIMO] 문턱값 상한 0.3 m: 넓은 곳(4 m)과 좁은 곳(2 m)이 섞인 트랙은 45% 문턱값이 좁은 곳 가운데보다 커져서
# 고리가 끊겼다(12-14, 22x8 m 가짜 트랙 A/B/C). 0.3 m 이면 폭 0.8 m 넘는 통로는 항상 남고(기말 최소 폭 1 m),
# 0.8 m 보다 좁은 섬 틈새는 계속 막힌다. 연습실 링(0.28 m)은 상한에 안 걸려서 경로가 그대로다.
_thr = min(THRESHOLD * _ref, 0.30 / _res)
print(f'중심선 문턱값 {_thr * _res:.2f} m (가장 넓은 곳 {dist_closed.max() * _res:.2f} m, 보통 {_med * _res:.2f} m)')
centers = dist_closed > _thr
plt.figure(figsize=(10, 10))
plt.imshow(centers, origin='lower', cmap='gray')


# In[175]:


plt.figure(figsize=(10, 10))
centerline = skeletonize(centers)

# [LIMO] 중심선 곁가지 제거: 끝점(이웃 점이 1개 이하)을 반복해서 깎으면 트랙 한 바퀴 고리만 남는다.
# 곁가지가 남아 있으면 아래 DFS 가 가지 끝에서 멀리 떨어진 점으로 건너뛰어 'normals are crossed' 오류가 난다.
def prune_spurs(skel):
    skel = skel.copy().astype(bool)
    kernel = np.ones((3, 3))
    kernel[1, 1] = 0
    while True:
        nb = scipy.ndimage.convolve(skel.astype(int), kernel, mode='constant')
        ends = skel & (nb <= 1)
        if not ends.any():
            return skel
        skel[ends] = False

centerline = prune_spurs(centerline)
if not centerline.any():
    raise Exception('중심선이 고리 모양이 아닙니다. 지도에서 트랙 벽이 크게 끊긴 곳이 없는지 확인하고 다시 매핑하세요.')
plt.imshow(centerline, origin='lower', cmap='gray')


# In[176]:


# The centerline has the track width encoded
plt.figure(figsize=(10, 10))
centerline_dist = np.where(centerline, dist_transform, 0)
plt.imshow(centerline_dist, origin='lower', cmap='gray')


# In[177]:


LEFT_START_Y = map_height // 2 - 120


# In[178]:


NON_EDGE = 0.0
# Use DFS to extract the outer edge
# LEFT_START_Y 가 음수면 numpy 가 아래에서부터 세어 탐색은 되지만, 저장되는 y 좌표가 맵 높이만큼 음수로 밀린다
# (예전 global_path_publisher 의 offset_y = 8.05 가 바로 이 값 = 161px * 0.05m). 양수 행 번호로 바꿔서 해결
left_start_y = LEFT_START_Y % map_height
# [LIMO] 시작 행에 중심선이 없으면 가장 가까운 행 사용 (없으면 아래 while 문이 지도 밖으로 나가 오류)
if not centerline[left_start_y].any():
    _rows = np.where(centerline.any(axis=1))[0]
    left_start_y = int(_rows[np.argmin(np.abs(_rows - left_start_y))])
left_start_x = 0
while (centerline_dist[left_start_y][left_start_x] == NON_EDGE): 
	left_start_x += 1

print(f"Starting position for left edge: {left_start_x} {left_start_y}")


# In[179]:


# Run DFS
import sys
sys.setrecursionlimit(20000)

visited = {}
centerline_points = []
track_widths = []
# DIRECTIONS = [(0, 1), (1, 0), (0, -1), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1)]
# If you want the other direction first
DIRECTIONS = [(0, -1), (-1, 0),  (0, 1), (1, 0), (-1, 1), (-1, -1), (1, 1), (1, -1) ]

starting_point = (left_start_x, left_start_y)

def dfs(point):
	if (point in visited): return
	visited[point] = True
	centerline_points.append(np.array(point))
	track_widths.append(np.array([centerline_dist[point[1]][point[0]], centerline_dist[point[1]][point[0]]]))

	for direction in DIRECTIONS:
		if (centerline_dist[point[1] + direction[1]][point[0] + direction[0]] != NON_EDGE and (point[0] + direction[0], point[1] + direction[1]) not in visited):
			dfs((point[0] + direction[0], point[1] + direction[1]))

dfs(starting_point)

# [LIMO] DFS 가 고리를 한 바퀴 다 돈 뒤, 갈림길에 남은 몇 픽셀을 끝에 붙이는 경우가 있다(12-14, 기말 예제 지도:
# 900점 고리 + 1점). 앞부분이 닫힌 고리(끝이 시작점 3px 안)이고 전체의 95% 이상이면 남은 점만 버린다.
_P = np.array(centerline_points)
_gaps = np.where(np.hypot(*np.diff(_P, axis=0).T) > 3)[0]
if len(_gaps):
    _end = _gaps[0] + 1
    if np.hypot(*(_P[_end - 1] - _P[0])) <= 3 and _end >= 0.95 * len(_P):
        print(f'중심선 고리 {_end}점 뒤에 붙은 갈림길 점 {len(_P) - _end}개 버림')
        centerline_points = centerline_points[:_end]
        track_widths = track_widths[:_end]

# [LIMO] 중심선 점들이 끊김 없이 이어졌는지 확인 (크게 건너뛰면 경로 최적화에서 normals crossed 오류가 남)
_jump = np.hypot(*np.diff(np.array(centerline_points), axis=0).T).max()
print(f'중심선 점 {len(centerline_points)}개, 연속한 두 점 사이 최대 간격 {_jump:.1f}px')
if len(centerline_points) < 100:
    raise Exception(f'중심선이 {len(centerline_points)}점뿐입니다. 지도가 닫힌 트랙(고리) 모양이 아닙니다. '
                    '벽 없는 연습실이면 make_island_track.py 로 가운데 장애물 둘레 트랙을 먼저 만드세요.')
if _jump > 5:
    raise Exception(f'중심선이 {_jump:.0f}px 건너뜁니다. 지도에 벽 틈이 많으니 천천히 다시 매핑하세요.')

# [LIMO] 중심선 방향 고정: 항상 시계 방향(CW)으로 맞춘다. DFS 는 시작점 주변 픽셀 모양에 따라 방향이 바뀌는데,
# pure_pursuit 들의 path_direction = -1 은 시계 방향 기준이라 방향이 바뀌면 로봇이 출발하자마자 반대로 돌려고 한다.
_p = np.array(centerline_points, dtype=float)
_area = 0.5 * np.sum(_p[:, 0] * np.roll(_p[:, 1], -1) - np.roll(_p[:, 0], -1) * _p[:, 1])
if _area > 0:
    centerline_points = centerline_points[:1] + centerline_points[:0:-1]
    track_widths = track_widths[:1] + track_widths[:0:-1]
    print('중심선 방향을 시계 방향으로 뒤집음')


# In[180]:


fig, (ax1,ax2,ax3, ax4) = plt.subplots(1, 4, figsize=(20,5))
ax1.axis('off')
ax2.axis('off')
ax3.axis('off')
ax4.axis('off')

centerline_img = np.zeros(map_img.shape)
for x,y in centerline_points[:len(centerline_points)//10]:
	centerline_img[y][x] = 255
ax1.imshow(centerline_img, cmap='Greys', vmax=1, origin='lower')
ax1.set_title("First 10% points")

centerline_img = np.zeros(map_img.shape)
for x,y in centerline_points[:len(centerline_points)//4]:
	centerline_img[y][x] = 255
ax2.imshow(centerline_img, cmap='Greys', vmax=1, origin='lower')
ax2.set_title("First 25% points")

centerline_img = np.zeros(map_img.shape)
for x,y in centerline_points[:int(len(centerline_points)/1.4)]:
	centerline_img[y][x] = 255
ax3.imshow(centerline_img, cmap='Greys', vmax=1, origin='lower')
ax3.set_title("First 50% points")

centerline_img = np.zeros(map_img.shape)
for x,y in centerline_points:
	centerline_img[y][x] = 1000
ax4.imshow(centerline_img, cmap='Greys', vmax=1, origin='lower')
ax4.set_title("All points")
fig.tight_layout()


# # Conversion
# Convert into Pandas, and go from pixels to meters, and then shift by the origin.

# In[181]:


track_widths


# In[182]:


track_widths_np = np.array(track_widths)
waypoints = np.array(centerline_points)
print(f"Track widths shape: {track_widths_np.shape}, waypoints shape: {waypoints.shape}")


# In[183]:


# Merge track with waypoints
data = np.concatenate((waypoints, track_widths_np), axis=1)
data.shape


# In[184]:


# load map yaml
with open(map_yaml_path, 'r') as yaml_stream:
    try:
        map_metadata = yaml.safe_load(yaml_stream)
        map_resolution = map_metadata['resolution']
        origin = map_metadata['origin']
    except yaml.YAMLError as ex:
        print(ex)

# calculate map parameters
orig_x = origin[0]
orig_y = origin[1]
# ??? Should be 0
orig_s = np.sin(origin[2])
orig_c = np.cos(origin[2])

# get the distance transform
transformed_data = data
transformed_data *= map_resolution
transformed_data += np.array([orig_x, orig_y, 0, 0])

# Safety margin
transformed_data -= np.array([0, 0, TRACK_WIDTH_MARGIN, TRACK_WIDTH_MARGIN])

# [LIMO] 한쪽 폭 상한 1.2 m: 넓은 구간(한쪽 2 m)과 급한 커브가 붙어 있으면 최적화 전처리에서 폭 방향 법선끼리 겹쳐
# 점 간격을 어떻게 바꿔도 'spline normals are crossed'가 났다(12-14, 아령 모양 가짜 트랙). LIMO 는 그 넓이를 다 쓸 필요가 없다.
# 연습실 링(한쪽 0.6 m)과 시뮬레이션 트랙(1.05 m)은 상한에 안 걸린다.
MAX_HALF_WIDTH = 1.2
transformed_data[:, 2:] = np.minimum(transformed_data[:, 2:], MAX_HALF_WIDTH)


# In[185]:


# Uncomment this if you get the following error: raise IOError("At least two spline normals are crossed, check input or increase smoothing factor!")
transformed_data = transformed_data[::POINT_STEP]
print(f'경로 입력 점 {len(transformed_data)}개 (간격 {POINT_STEP}px)')


# In[186]:


with open(f"inputs/tracks/{MAP_NAME}.csv", 'wb') as fh:
    np.savetxt(fh, transformed_data, fmt='%0.4f', delimiter=',', header='x_m,y_m,w_tr_right_m,w_tr_left_m')


# Next up, check out `sanity_check.ipynb` to make sure that the centerline generated lines up with the map.

# 
