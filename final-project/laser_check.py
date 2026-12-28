# laser_check.py - 레이저 점이 공 중심에서 얼마나 떨어져 맞는지 (laser_spot.csv + 실행 로그)
#   사용: py -3 laser_check.py run.csv run_spot.csv
import csv, sys
import numpy as np

CAM_W, CAM_H = 640, 360

log = list(csv.DictReader(open(sys.argv[1])))
t = np.array([float(x['t']) for x in log])
cx = np.array([float(x['cx']) for x in log])
cy = np.array([float(x['cy']) for x in log])
sp = np.genfromtxt(sys.argv[2], delimiter=',', names=True, ndmin=1)
if sp.size == 0:
    sys.exit('레이저 점 측정 없음')
# 레이저 점 기록 시각에 가장 가까운 로그 행의 공 중심 (로그 t 는 기록 직후 시각이라 거의 같음)
i = np.clip(np.searchsorted(t, sp['t']), 0, len(t) - 1)
dx = sp['off_x'] + CAM_W / 2 - cx[i]
dy = sp['off_y'] + CAM_H / 2 - cy[i]
ok = cx[i] >= 0
dx, dy, r = dx[ok], dy[ok], sp['r'][ok]
e = np.hypot(dx, dy)
print(f'표본 {ok.sum()}, 공 반지름 중앙값 {np.median(r):.1f}px')
print(f'레이저 점 - 공 중심: x {np.median(dx):+.1f}, y {np.median(dy):+.1f}px, 거리 중앙값 {np.median(e):.1f}px '
      f'(반지름의 {100 * np.median(e / r):.0f}%), p90 {np.percentile(e, 90):.1f}px')
