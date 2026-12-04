"""설명 페이지용 그림 만들기 (시스템 python): 검출 단계 그림, 사진 축소, 추적 궤적 그래프 데이터"""
import json, math, sys
from pathlib import Path
CELL = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CELL))
import cv2, numpy as np
import cell_config as C, vision, scara_kin as K

OUT = CELL / "docs" / "artifact" / "img"
OUT.mkdir(parents=True, exist_ok=True)
ARC = CELL / "test_logs" / "20261203_archive_before_recording"
RUN = sorted((CELL / "test_logs").glob("*_ros_d455_after_stampfix_rerun"))[-1]

def jpg(src, dst, width=1200, crop=None, q=84):
    im = cv2.imread(str(src))
    if crop: x0, y0, x1, y1 = crop; im = im[y0:y1, x0:x1]
    if im.shape[1] > width:
        im = cv2.resize(im, (width, int(im.shape[0] * width / im.shape[1])), interpolation=cv2.INTER_AREA)
    cv2.imwrite(str(OUT / dst), im, [cv2.IMWRITE_JPEG_QUALITY, q])

# 1) 사진
jpg(RUN / "scene" / "scene_t030.0.png", "scene.jpg")
jpg(RUN / "scene" / "container_full_1_t019.4.png", "container_full.jpg")
jpg(ARC / "T11_track_cam_D455_60s_roi" / "snap" / "d455_crop.png", "d455.jpg", width=640)
jpg(ARC / "T08_vision_D455_seed5" / "vis" / "det_0.png", "det4.jpg", width=600, crop=(470, 60, 790, 700))
jpg(RUN / "vision" / "vision_00500_t053.69.png", "vision_run.jpg", width=1000)

# 2) 검출 단계 (T08 shot_0 의 yaw 90 보드)
img = cv2.cvtColor(cv2.imread(str(ARC / "T08_vision_D455_seed5" / "vis" / "shot_0.png")), cv2.COLOR_BGR2RGB)
cam = vision.CameraModel.from_calib()
plane = C.BELT_TOP_Z + 0.0016
hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV); h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
green = ((h >= C.VIS_HUE[0]) & (h <= C.VIS_HUE[1]) & (s >= C.VIS_SAT_MIN) & (v >= C.VIS_VAL_MIN)).astype(np.uint8) * 255
green = cv2.morphologyEx(green, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
silver = ((s <= C.VIS_SILVER_SAT_MAX) & (v >= C.VIS_SILVER_VAL_MIN)).astype(np.uint8)
n, lab, st, ce = cv2.connectedComponentsWithStats(green)
dets = vision.detect(img, plane, cam)
target = min(dets, key=lambda d: abs(math.degrees(d["yaw"]) - 90))      # 아래(-X)를 보는 보드
cx, cy = target["px"]
k = 1 + int(np.argmin([math.hypot(ce[j][0] - cx, ce[j][1] - cy) if st[j][4] > 300 else 1e9 for j in range(1, n)]))   # 중심이 흰 칩이라 화소로 찾으면 배경이 걸린다
pts = cv2.findNonZero((lab == k).astype(np.uint8))
(rcx, rcy), (rw, rh), ang = cv2.minAreaRect(pts)
a = math.radians(ang)
ax = np.array([math.cos(a), math.sin(a)]) if rw >= rh else np.array([-math.sin(a), math.cos(a)])
mmpx = cam.mm_per_pixel(plane)
long_px, wid_px = max(rw, rh), min(rw, rh)
R = 70; x0, y0 = int(rcx - R), int(rcy - R); S = 5
def crop(im): return cv2.resize(im[y0:y0 + 2 * R, x0:x0 + 2 * R], (2 * R * S, 2 * R * S), interpolation=cv2.INTER_NEAREST)
def P(p): return (int((p[0] - x0) * S), int((p[1] - y0) * S))
c1 = crop(img).copy()
c2 = cv2.cvtColor(crop(green), cv2.COLOR_GRAY2RGB)
c2[np.all(c2 == 0, axis=2)] = (40, 44, 48); c2[np.all(c2 == 255, axis=2)] = (92, 195, 140)
c3 = crop(img).copy()
box = cv2.boxPoints(((rcx, rcy), (rw, rh), ang))
cv2.polylines(c3, [np.array([P(b) for b in box], np.int32)], True, (255, 210, 0), 3)
for sgn in (1, -1):
    cv2.arrowedLine(c3, P((rcx, rcy)), P((rcx + ax[0] * sgn * long_px * 0.45, rcy + ax[1] * sgn * long_px * 0.45)), (255, 210, 0), 3, tipLength=0.12)
c4 = crop(img).copy()
counts = []
for sgn in (1.0, -1.0):
    c0 = np.array([rcx, rcy]) + ax * sgn * (long_px / 2 + C.VIS_USB_PROBE_MM / 2 / mmpx)
    pb = cv2.boxPoints(((float(c0[0]), float(c0[1])), (C.VIS_USB_PROBE_MM / mmpx, wid_px * 0.6), math.degrees(math.atan2(ax[1], ax[0]))))
    pm = np.zeros(green.shape, np.uint8); cv2.fillConvexPoly(pm, pb.astype(np.int32), 1)
    cnt = int((pm & silver).sum()); counts.append(cnt)
    cv2.polylines(c4, [np.array([P(b) for b in pb], np.int32)], True, (0, 170, 255), 3)
sgn = 1.0 if counts[0] > counts[1] else -1.0
cv2.arrowedLine(c4, P((rcx, rcy)), P((rcx + ax[0] * sgn * long_px * 0.45, rcy + ax[1] * sgn * long_px * 0.45)), (230, 40, 30), 5, tipLength=0.15)
for i, im in enumerate([c1, c2, c3, c4]):
    cv2.imwrite(str(OUT / f"step{i + 1}.jpg"), cv2.cvtColor(im, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 88])

# 3) 추적 궤적 (피커 노드와 같은 계산): 보드 yaw 90 deg, y = 벨트 중심, t=0 에 x = -0.34 m
v = C.BELT_SPEED; PCB_Z = C.BELT_TOP_Z + C.PCB_BOTTOM_BELOW_ORIGIN
T_DOWN, T_HOLD, T_UP = 0.14, 0.08, 0.12
rel0 = K.ideal_rel(); y0b = (C.BELT_Y[0] + C.BELT_Y[1]) / 2; yaw = math.radians(90)
def board(t): return np.array([-0.28 + v * t, y0b, PCB_Z, yaw])
def up(p, dz=C.TRAVEL_CLEAR): p = np.array(p, float); p[2] += dz; return p
q_s = K.ik(up(K.tcp_for_board(np.array([C.PICK_WINDOW_X[0] + 0.02, y0b, PCB_Z, math.radians(-30)]), rel0)), np.array([0.6, 1.0, 0, 0]))
t_s = 0.0
x_now = board(t_s)[0]
t_enter = t_s + max(0.0, (C.PICK_WINDOW_X[0] - x_now) / v)
T = 0.4
for _ in range(6):
    t_i = max(t_s + T, t_enter)
    q_i = K.ik(up(K.tcp_for_board(board(t_i), rel0)), q_s)
    T_need = K.min_jerk_duration(q_s, q_i) * 1.15 + 0.03
    if t_i - t_s >= T_need - 1e-3: break
    T = T_need
q_h = K.ik(up(K.tcp_for_board(board(t_i + 0.01), rel0)), q_i); qd_i = (q_h - q_i) / 0.01
f = K.quintic(q_s, np.zeros(4), q_i, qd_i, t_i - t_s)
def smooth(x): x = min(max(x, 0), 1); return 10 * x**3 - 15 * x**4 + 6 * x**5
def dz(tau):
    if tau <= T_DOWN: return C.TRAVEL_CLEAR * (1 - smooth(tau / T_DOWN))
    if tau <= T_DOWN + T_HOLD: return 0.0
    return C.TRAVEL_CLEAR * smooth((tau - T_DOWN - T_HOLD) / T_UP)
rows = []; prev = q_i
for t in np.arange(0, t_i + T_DOWN + T_HOLD + T_UP + 1e-9, 0.005):
    if t <= t_i: q = f(t)[0]
    else:
        tau = t - t_i; q = K.ik(up(K.tcp_for_board(board(t), rel0), dz(tau)), prev); prev = q
    tcp = K.fk(q); grasp = K.tcp_for_board(board(t), rel0)
    rows.append(dict(t=round(float(t), 3), tcp_x=float(tcp[0]), tcp_z=float(tcp[2]), grasp_x=float(grasp[0]), grasp_z=float(grasp[2]),
                     j4=float(math.degrees(q[3]))))
# 속도 (수치 미분)
for i in range(len(rows)):
    a_, b_ = rows[max(i - 1, 0)], rows[min(i + 1, len(rows) - 1)]
    rows[i]["tcp_vx"] = (b_["tcp_x"] - a_["tcp_x"]) / max(b_["t"] - a_["t"], 1e-9)
meta = dict(t_i=float(t_i), T_DOWN=T_DOWN, T_HOLD=T_HOLD, T_UP=T_UP, v=v, clear=C.TRAVEL_CLEAR,
            window=list(C.PICK_WINDOW_X), board_x0=-0.28)
(OUT.parent / "track_profile.json").write_text(json.dumps(dict(meta=meta, rows=rows)))
print("t_i", round(t_i, 3), "rows", len(rows), "usb probe counts", counts, "target yaw", round(math.degrees(target["yaw"]), 1))
