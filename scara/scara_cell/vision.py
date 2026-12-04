"""컨베이어 위 카메라: RealSense D455 (Isaac Sim 에셋) 장착 + PCB 위치/방향 검출 (OpenCV)

카메라 자세와 내부 파라미터는 씬을 만들 때 cam_calib.json 으로 저장하고, 검출은 그 값으로 화소 -> 월드 평면 좌표를 계산한다
(실제 장비의 카메라 보정 파일과 같은 역할. 카메라를 기울이거나 돌려도 그대로 맞는다).
"""
import json
import math

import numpy as np

import cell_config as C

def build_camera(stage):
    """D455 를 벨트 위에 수직 하향으로 고정하고 컬러 카메라 prim 경로를 돌려준다. 보정값(cam_calib.json)도 쓴다"""
    from pxr import Gf, UsdGeom, UsdPhysics
    root = UsdGeom.Xform.Define(stage, "/World/D455")
    root.AddTranslateOp().Set(Gf.Vec3d(*C.CAM_MOUNT_POS))
    h = math.radians(C.CAM_MOUNT_PITCH_DEG) / 2           # 에셋은 +x 를 본다 -> y 축으로 +90 deg 돌려 아래(-z)를 보게
    root.AddOrientOp().Set(Gf.Quatf(math.cos(h), 0.0, math.sin(h), 0.0))
    root.GetPrim().GetReferences().AddReference(C.RS_D455_URL)
    body = stage.GetPrimAtPath("/World/D455/RSD455")
    if body and body.HasAPI(UsdPhysics.RigidBodyAPI):        # 에셋은 질량 있는 강체 -> 떨어지지 않게 고정
        UsdPhysics.RigidBodyAPI(body).CreateKinematicEnabledAttr(True)
    cam_path = "/World/D455/RSD455/" + C.RS_COLOR_CAMERA
    cam_prim = stage.GetPrimAtPath(cam_path)
    if not cam_prim:
        raise RuntimeError(f"D455 에셋을 못 읽었다 (인터넷 연결 확인): {C.RS_D455_URL}")
    # 기둥과 팔 (그림만): 카메라 몸체는 렌즈 면에서 위로 약 26 mm
    from cell_scene import box, STEEL
    x, y, z = C.CAM_MOUNT_POS
    box(stage, "/World/VisionRig/arm", (x, y - 0.12, z + 0.035), (0.03, 0.24, 0.015), STEEL, collide=False)
    post_h = z + 0.035 - C.FLOOR_Z
    box(stage, "/World/VisionRig/post", (x, y - 0.24, C.FLOOR_Z + post_h / 2), (0.03, 0.03, post_h), STEEL, collide=False)
    write_calib(cam_prim)
    return cam_path


def write_calib(cam_prim):
    from pxr import Gf, UsdGeom
    cam = UsdGeom.Camera(cam_prim)
    m = UsdGeom.XformCache().GetLocalToWorldTransform(cam_prim)
    W, H = C.CAM_RES
    fx = cam.GetFocalLengthAttr().Get() / cam.GetHorizontalApertureAttr().Get() * W
    R = np.column_stack([np.array(m.TransformDir(Gf.Vec3d(*e))) for e in np.eye(3)])   # 월드 <- 카메라 (USD: -z 를 본다, +y 위)
    R = R / np.linalg.norm(R, axis=0)
    calib = dict(model="RealSense D455 color (OV9782)", W=W, H=H, fx=fx, fy=fx, cx=W / 2, cy=H / 2,
                 R_world_cam=R.tolist(), t_world_cam=list(m.ExtractTranslation()),
                 hfov_deg=math.degrees(2 * math.atan(W / 2 / fx)))
    C.CAM_CALIB.write_text(json.dumps(calib, indent=1))
    return calib


class CameraModel:
    """핀홀 카메라: ROS 광학 좌표 (x 오른쪽, y 아래, z 앞) 기준. 화소 -> 높이 plane_z 평면 교점"""

    def __init__(self, fx, fy, cx, cy, R_world_opt, t_world):
        self.fx, self.fy, self.cx, self.cy = float(fx), float(fy), float(cx), float(cy)
        self.R = np.asarray(R_world_opt, float)
        self.t = np.asarray(t_world, float)

    @classmethod
    def from_calib(cls, path=None):
        """씬이 쓴 cam_calib.json (USD 카메라 좌표: x 오른쪽, y 위, -z 앞) -> 광학 좌표로"""
        k = json.loads((path or C.CAM_CALIB).read_text())
        R = np.array(k["R_world_cam"]) @ np.diag([1.0, -1.0, -1.0])
        return cls(k["fx"], k["fy"], k["cx"], k["cy"], R, k["t_world_cam"])

    @classmethod
    def from_ros(cls, K, quat_xyzw, trans):
        """camera_info.k (9 개) + TF world <- camera_color_optical_frame"""
        x, y, z, w = quat_xyzw
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        return cls(K[0], K[4], K[2], K[5], R, trans)

    def pixel_to_world(self, u, v, plane_z):
        d = self.R @ np.array([(u - self.cx) / self.fx, (v - self.cy) / self.fy, 1.0])
        lam = (plane_z - self.t[2]) / d[2]
        p = self.t + lam * d
        return float(p[0]), float(p[1])

    def mm_per_pixel(self, plane_z):
        return abs(self.t[2] - plane_z) / self.fx * 1000


def detect(rgb, plane_z, cam, debug=None):
    """rgb (H, W, 3) uint8, cam: CameraModel -> [dict(x, y, yaw, px, area, full, cue)]  (월드 좌표, 보드 원점)

    1) 초록 기판 영역을 HSV 로 찾는다  2) 최소 외접 사각형으로 중심과 긴 축
    3) 긴 축의 어느 끝이 USB(+y) 쪽인지: 기판 안의 밝은 은색(RF 실드)이 있는 쪽이 -y
    """
    import cv2
    img = np.ascontiguousarray(rgb[:, :, :3])
    hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV)
    h, s, v = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    green = ((h >= C.VIS_HUE[0]) & (h <= C.VIS_HUE[1]) & (s >= C.VIS_SAT_MIN) & (v >= C.VIS_VAL_MIN)).astype(np.uint8) * 255
    green = cv2.morphologyEx(green, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    n, labels, stats, cents = cv2.connectedComponentsWithStats(green)
    silver = ((s <= C.VIS_SILVER_SAT_MAX) & (v >= C.VIS_SILVER_VAL_MIN)).astype(np.uint8)
    out = []
    mm_per_px = cam.mm_per_pixel(plane_z)
    area_min = (C.VIS_AREA_MIN_MM2 / mm_per_px ** 2)
    Hh, Ww = green.shape
    for i in range(1, n):
        x0, y0, bw, bh, area = stats[i]
        if area < area_min:
            continue
        full = x0 > 2 and y0 > 2 and x0 + bw < Ww - 2 and y0 + bh < Hh - 2      # 화면 끝에 걸렸으면 불완전
        mask = (labels == i).astype(np.uint8)
        pts = cv2.findNonZero(mask)
        (rcx, rcy), (rw, rh), ang = cv2.minAreaRect(pts)
        # 긴 축 방향 (영상 좌표 단위 벡터)
        a = math.radians(ang)
        ax = np.array([math.cos(a), math.sin(a)]) if rw >= rh else np.array([-math.sin(a), math.cos(a)])
        # 사각형 안의 은색 화소 (기판 안쪽만: 볼록 껍질로 채운 영역)
        hull = cv2.convexHull(pts)
        fill = np.zeros_like(mask)
        cv2.fillConvexPoly(fill, hull, 1)
        # 방향 단서 1: USB 커넥터는 보드 +y 끝 바깥으로 튀어나와 있다 -> 양 끝 바로 바깥의 흰 화소 수 비교
        long_px, wid_px = max(rw, rh), min(rw, rh)
        usb = []
        for sgn in (1.0, -1.0):
            c0 = np.array([rcx, rcy]) + ax * sgn * (long_px / 2 + C.VIS_USB_PROBE_MM / 2 / mm_per_px)
            probe = cv2.boxPoints(((float(c0[0]), float(c0[1])), (C.VIS_USB_PROBE_MM / mm_per_px, wid_px * 0.6),
                                   math.degrees(math.atan2(ax[1], ax[0])))).astype(np.int32)
            pm = np.zeros_like(mask)
            cv2.fillConvexPoly(pm, probe, 1)
            usb.append(int((pm & silver).sum()))
        sgn_usb = 1.0 if usb[0] > usb[1] else -1.0
        decided = abs(usb[0] - usb[1]) * mm_per_px ** 2 >= C.VIS_USB_MIN_MM2
        # 방향 단서 2: RF 실드 (10 x 12 mm 사각 은색, 보드 -y 쪽) - 크기와 모양이 맞는 덩어리 중 가장 그럴듯한 것
        m2, lab2, st2, ce2 = cv2.connectedComponentsWithStats(fill & silver)
        best = None
        for k in range(1, m2):
            a_mm2 = st2[k, cv2.CC_STAT_AREA] * mm_per_px ** 2
            if not (C.VIS_SHIELD_MIN_MM2 <= a_mm2 <= 220.0):
                continue
            ys, xs = np.nonzero(lab2 == k)
            (_, _), (bw2, bh2), _ = cv2.minAreaRect(np.column_stack([xs, ys]).astype(np.float32))
            dims = sorted([bw2 * mm_per_px, bh2 * mm_per_px])
            fillr = a_mm2 / max(dims[0] * dims[1], 1e-6)
            score = abs(dims[0] - 10.0) + abs(dims[1] - 12.0) + 20.0 * max(0.0, 0.8 - fillr)
            if best is None or score < best[0]:
                best = (score, ce2[k] - np.array([rcx, rcy]))
        if decided:
            ax = ax * sgn_usb
            cue = "usb"
        elif best is not None and best[0] < 8.0:
            ax = -ax if float(np.dot(best[1], ax)) > 0 else ax    # 실드가 있는 쪽이 -y
            cue = "shield"
        else:
            continue                                               # 방향을 못 정하면 버린다 (다음 사진에서 다시)
        # 월드: 중심과 +y 쪽 점을 평면에 투영해서 방향을 구한다.  보드 +y = (-sin yaw, cos yaw)
        X, Y = cam.pixel_to_world(rcx, rcy, plane_z)
        X2, Y2 = cam.pixel_to_world(rcx + ax[0] * 20, rcy + ax[1] * 20, plane_z)
        yaw = math.atan2(-(X2 - X), Y2 - Y)
        if not (C.VIS_ROI_X[0] <= X <= C.VIS_ROI_X[1] and C.VIS_ROI_Y[0] <= Y <= C.VIS_ROI_Y[1]):
            continue                                               # 관심 구역 밖 (벨트 밖 / 벨트 시작 전 / 로봇 쪽)
        # 초록 영역 중심 -> 에셋 원점 보정 (보드 좌표)
        ox, oy = C.VIS_CENTER_TO_ORIGIN
        X += -(math.cos(yaw) * ox - math.sin(yaw) * oy)
        Y += -(math.sin(yaw) * ox + math.cos(yaw) * oy)
        out.append(dict(x=X, y=Y, yaw=yaw, px=(float(rcx), float(rcy)), area=int(area), full=bool(full), cue=cue,
                        len_mm=max(rw, rh) * mm_per_px, wid_mm=min(rw, rh) * mm_per_px))
        if debug is not None:
            box = cv2.boxPoints(((rcx, rcy), (rw, rh), ang)).astype(np.int32)
            cv2.polylines(debug, [box], True, (255, 255, 0) if full else (120, 120, 120), 2)
            tip = (int(rcx + ax[0] * 30), int(rcy + ax[1] * 30))
            cv2.arrowedLine(debug, (int(rcx), int(rcy)), tip, (255, 0, 0), 2, tipLength=0.3)
    return out
