"""[미니 SMT 셀] 카메라 판독 (4 차, 2026-12-04)

사용자: "카메라가 위치하고, 그 카메라의 위치 정보를 바탕으로 스카라 a 는 이동 및 판독하고, 스카라 b 는 컨베이어와 엔코더 값,
그리고 각 pcb 판의 위치 정보를 바탕으로 픽앤 플레이스" (스카라 번들의 D455 + vision.py + 추적기와 같게)

    CamReader      씬의 USD 카메라 -> replicator rgb 영상 + 핀홀 모델 (USD 카메라의 월드 자세와 초점 / 조리개에서 계산. 보정 파일 대신)
    detect_panel   스카라 A: 픽업 스테이션 사진에서 패널 (초록 덩어리) 의 중심 / 방향 / 크기 -> 유닛 자리는 패널 도면 (3 x 2, 23 x 59 mm)
    unit_seen      스카라 A: 유닛 자리 (월드) 에 초록 기판이 있는가 (집은 뒤 / 남은 것 확인)
    detect_boards  스카라 B: 번들 vision.detect 그대로 (초록 + USB / RF 실드로 방향). 관심 구역은 우리 셀 값으로 바꿔 쓴다
"""

import importlib.util
import math
import sys
import time
from pathlib import Path

import numpy as np

import cell_config_v4 as cfg

smt, smt_d = cfg.smt, cfg.smt_d
MM = 0.001
SCARA_CELL = Path.home() / "scara_cell"


def _load_bundle_vision():
    """번들 vision.py 는 `import cell_config as C` (번들 설정) 를 쓴다. 우리 폴더에도 cell_config.py 가 있어 잠깐 바꿔 끼우고 읽는다"""
    spec = importlib.util.spec_from_file_location("scara_cell_config_v", SCARA_CELL / "cell_config.py")
    C = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(C)
    saved = sys.modules.get("cell_config")
    sys.modules["cell_config"] = C
    try:
        vs = importlib.util.spec_from_file_location("scara_vision", SCARA_CELL / "vision.py")
        V = importlib.util.module_from_spec(vs)
        vs.loader.exec_module(V)
    finally:
        if saved is not None:
            sys.modules["cell_config"] = saved
        else:
            sys.modules.pop("cell_config", None)
    return V, C


V, VC = _load_bundle_vision()
# 우리 컨베이어의 관심 구역 (월드 m). 번들 값 (번들 셀 좌표) 을 덮어쓴다
VC.VIS_ROI_X = (cfg.smt_world(smt.SB_CAM_ROI_X[0], 0)[0], cfg.smt_world(smt.SB_CAM_ROI_X[1], 0)[0])
VC.VIS_CENTER_TO_ORIGIN = (0.00039, 0.00081)   # 우리 보드: 초록 중심 -> 원점 (보드 좌표, m). 2026-12-04 시험 검출 56 건의 평균 차이 (0.39, 0.81 mm)
VC.VIS_ROI_Y = (cfg.smt_world(0, smt.CONVEYOR["y"][0] + 5.0)[1], cfg.smt_world(0, smt.CONVEYOR["y"][1] - 5.0)[1])


class CamReader:
    def __init__(self, stage, cam_prim, res, focal_mm, aperture_mm, name, subframes=1, idle_off=False):
        import omni.replicator.core as rep
        import omni.usd
        self.rep, self.name, self.res = rep, name, tuple(res)
        self.rp = rep.create.render_product(cam_prim, self.res)
        self.ann = rep.AnnotatorRegistry.get_annotator("rgb")
        self.ann.attach(self.rp)
        m = omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(cam_prim))
        R_usd = np.array([[m[0][0], m[1][0], m[2][0]], [m[0][1], m[1][1], m[2][1]], [m[0][2], m[1][2], m[2][2]]])   # 열 = 카메라 x, y, z 축 (월드)
        t = np.array(m.ExtractTranslation())
        W, H = self.res
        fx = focal_mm / aperture_mm * W
        self.model = V.CameraModel(fx, fx, W / 2.0, H / 2.0, R_usd @ np.diag([1.0, -1.0, -1.0]), t)
        self.shots, self.ms = 0, []
        self.subframes, self.idle_off = int(subframes), bool(idle_off)
        if self.idle_off:
            self.enable(False)                                     # 가끔만 찍는 카메라 (스카라 A): 평소에는 렌더하지 않는다

    def enable(self, on):
        try:
            self.rp.hydra_texture.set_updates_enabled(bool(on))
        except Exception:  # noqa: BLE001
            pass

    def capture(self):
        t0 = time.time()
        if self.idle_off:
            self.enable(True)
        self.rep.orchestrator.step(rt_subframes=self.subframes, pause_timeline=False, delta_time=0.0)
        img = np.asarray(self.ann.get_data())
        self.shots += 1
        self.ms.append((time.time() - t0) * 1000)
        if self.idle_off:
            self.enable(False)
        return None if img is None or img.ndim != 3 or img.shape[0] == 0 else img[:, :, :3].copy()

    def world_to_pixel(self, x, y, z):
        p = self.model.R.T @ (np.array([x, y, z]) - self.model.t)
        return self.model.fx * p[0] / p[2] + self.model.cx, self.model.fy * p[1] / p[2] + self.model.cy


SA_SAT_MIN = 80                            # 스카라 A 패널 판독: 채도 하한. 번들 값 10 (옅은 초록 보드) 이면 레일 / 배경 회색까지 들어와 덩어리가 104 mm 로 넓어졌다 (패널 초록 S 약 150)


def _green(img, sat_min=None):
    import cv2
    hsv = cv2.cvtColor(np.ascontiguousarray(img), cv2.COLOR_RGB2HSV)
    h, s, v = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    return ((h >= VC.VIS_HUE[0]) & (h <= VC.VIS_HUE[1]) & (s >= (SA_SAT_MIN if sat_min is None else sat_min)) & (v >= 60)).astype(np.uint8)


SA_CENTER_TO_ORIGIN = (0.0, 0.0)          # 초록 덩어리 중심에서 본 패널 원점 (패널 좌표, m). (채도 하한 10 일 때 보정값 1.07, -0.27 mm 는 덩어리가 배경과 이어진 탓이라 뺐다)
SA_WINDOW_MM = (58.0, 80.0)               # 스테이션 가운데에서 이 반폭 안만 본다 (패널 반 45.5 x 63 + 여유. 75 mm 이면 내리막 위 보드가 걸려 yaw 가 0.77 deg 틀렸다)


def detect_panel(img, cam, plane_z, near_xy):
    """픽업 스테이션 사진 -> 패널 자세 dict(x, y, yaw rad, w_mm, l_mm, px) 또는 None. near_xy 에 가장 가까운 큰 초록 덩어리"""
    import cv2
    g0 = _green(img)
    win = np.zeros_like(g0)
    u0, v0 = cam.world_to_pixel(near_xy[0] - SA_WINDOW_MM[0] * MM, near_xy[1] + SA_WINDOW_MM[1] * MM, plane_z)
    u1, v1 = cam.world_to_pixel(near_xy[0] + SA_WINDOW_MM[0] * MM, near_xy[1] - SA_WINDOW_MM[1] * MM, plane_z)
    win[max(0, int(min(v0, v1))):int(max(v0, v1)) + 1, max(0, int(min(u0, u1))):int(max(u0, u1)) + 1] = 1
    g = cv2.morphologyEx((g0 & win) * 255, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    n, labels, stats, cents = cv2.connectedComponentsWithStats(g)
    mmpp = cam.model.mm_per_pixel(plane_z)
    best = None
    for i in range(1, n):
        if stats[i][4] * mmpp ** 2 < 4000.0:                      # 패널 = 91 x 126 = 11466 mm2 (유닛을 몇 장 집었어도 프레임이 남는다)
            continue
        pts = cv2.findNonZero((labels == i).astype(np.uint8))
        (u, v), (rw, rh), ang = cv2.minAreaRect(pts)
        X, Y = cam.model.pixel_to_world(u, v, plane_z)
        d = math.hypot(X - near_xy[0], Y - near_xy[1])
        if best is None or d < best[0]:
            # 짧은 변 (91) 이 월드 x 에 가까운 방향 = yaw 0
            X2, Y2 = cam.model.pixel_to_world(u + math.cos(math.radians(ang)) * 20, v + math.sin(math.radians(ang)) * 20, plane_z)
            a = math.atan2(Y2 - Y, X2 - X)                        # 사각형 첫 변의 월드 방향
            a = (a + math.pi / 4) % (math.pi / 2) - math.pi / 4  # 90 deg 대칭: 0 근처로
            ox, oy = SA_CENTER_TO_ORIGIN
            X += math.cos(a) * ox - math.sin(a) * oy
            Y += math.sin(a) * ox + math.cos(a) * oy
            best = (d, dict(x=X, y=Y, yaw=a, w_mm=min(rw, rh) * mmpp, l_mm=max(rw, rh) * mmpp, px=(float(u), float(v))))
    return None if best is None else best[1]


def unit_offsets():
    """패널 원점 (가운데) 에서 본 유닛 중심 (m). 유닛 번호 = 행 * 3 + 열, 0 번 = (-x, -y)"""
    out = {}
    for r in range(smt_d.PN_ROWS):
        for c in range(smt_d.PN_COLS):
            out[r * smt_d.PN_COLS + c] = ((c - (smt_d.PN_COLS - 1) / 2) * smt_d.PN_COL_PITCH * MM, (r - (smt_d.PN_ROWS - 1) / 2) * smt_d.PN_ROW_PITCH * MM)
    return out


def unit_world(panel, i):
    ox, oy = unit_offsets()[i]
    c, s = math.cos(panel["yaw"]), math.sin(panel["yaw"])
    return panel["x"] + c * ox - s * oy, panel["y"] + s * ox + c * oy


def unit_seen(img, cam, xy, z):
    """유닛 자리 가운데 6 x 20 mm 안의 초록 비율 (0 ~ 1)"""
    g = _green(img)
    u, v = cam.world_to_pixel(xy[0], xy[1], z)
    mmpp = cam.model.mm_per_pixel(z)
    hw, hh = max(2, int(3.0 / mmpp)), max(2, int(10.0 / mmpp))
    patch = g[max(0, int(v) - hh):int(v) + hh, max(0, int(u) - hw):int(u) + hw]
    return float(patch.mean()) if patch.size else 0.0


def detect_boards(img, cam, plane_z, debug=None):
    """스카라 B: 번들 vision.detect (보드 원점 x, y, yaw, full ...)"""
    return V.detect(img, plane_z, cam.model, debug=debug)
