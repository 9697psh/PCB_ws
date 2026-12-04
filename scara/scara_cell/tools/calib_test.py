"""카메라 보정 + 컨베이어 보정 시험 (Epson RC+ Conveyor Tracking 의 Vision 보정 순서를 시뮬레이션으로 따라 한다)

실행: ~/isaacsim/python.sh tools/calib_test.py --out test_logs/<시각>_camera_calibration
순서
  0) 카메라를 설계 위치에서 일부러 조금 틀어 단다 (실제 설치 오차 흉내). 설계값 보정 파일과 실제(정답) 보정 파일을 따로 쓴다
  1) 카메라 단독 보정: 벨트 위에 원형 표적 판(5 x 3 점, 간격 100 x 50 mm)을 놓고 찍어 화소 -> 판 mm 변환(호모그래피)을 구한다
     + 내부값(camera_info)으로 PnP -> 카메라 기울기. 잔차(Epson 의 Error) 계산
  2) 컨베이어 보정: 표적 2 개를 시야에 대각선으로 놓고 찍는다 (엔코더 e0) -> 벨트를 움직여(엔코더 e1) 로봇으로 두 점을 찍는다(티칭)
     -> 표적 1 을 상류 위치(e_u)와 하류 위치(e_d)에서 다시 찍어 벨트 방향과 엔코더 축척을 구한다 -> 판 -> 로봇 변환
  3) 검증: 보드 12 장을 시야 곳곳에 놓고 (a) 설계값 (b) 보정값 (c) 정답 카메라로 위치를 구해 정답과 비교
  4) 같은 보드를 시야를 따라 옮기며 찍어 큐 위치(벨트 좌표 s)가 얼마나 어긋나는지 (Epson 중복 거부 거리)
  표적 높이 두 가지로 1)~3) 을 한다: 판 윗면이 벨트 위 0.3 mm (보드 윗면과 다름) / 1.6 mm (보드 윗면과 같음)
"""
import argparse, json, math, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True)
ap.add_argument("--seed", type=int, default=3)
ap.add_argument("--teach-noise-mm", type=float, default=0.1, help="티칭 오차 (사람이 조그로 맞추는 오차, 표준편차 mm)")
ap.add_argument("--mount-err", type=float, nargs=6, default=[0.003, -0.002, 0.004, 1.0, 0.0, 1.5],
                help="카메라 설치 오차: dx dy dz (m), 앞뒤 기울기, 좌우 기울기, 돌아감 (deg)")
args, _ = ap.parse_known_args()
OUT = Path(args.out).resolve(); OUT.mkdir(parents=True, exist_ok=True)
sys.stdout.reconfigure(line_buffering=True)

from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
import numpy as np, cv2, omni.usd
from PIL import Image, ImageDraw, ImageFont
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
from isaacsim.core.utils.types import ArticulationAction
import omni.replicator.core as rep
from pxr import Gf, UsdGeom
import cell_config as C
C.BELT_SPEED = 0.0                                   # 보정 중에는 벨트를 멈추고, '벨트 이동'은 물체를 엔코더 값만큼 옮겨서 한다
C.CAM_CALIB = OUT / "calib_design.json"              # 셀의 cam_calib.json 은 건드리지 않는다
import cell_scene, vision, scara_kin as K

rng = np.random.default_rng(args.seed)
FONT = ImageFont.truetype("/usr/share/fonts/truetype/nanum/NanumGothic.ttf", 16)
log = {}
def say(*a):
    print("[calib]", *a, flush=True)

# ---------------- 장면 ----------------
world = World(stage_units_in_meters=1.0, physics_dt=C.PHYSICS_DT, rendering_dt=C.PHYSICS_DT)
stage = omni.usd.get_context().get_stage()
world.scene.add_default_ground_plane(z_position=C.FLOOR_Z)
cell_scene.build_all(stage)                          # 설계 위치 카메라 -> calib_design.json
cam_path = C.VISION_CAM_PRIM
# 0) 설치 오차: D455 Xform 을 옮기고 돌린다
dx, dy, dz, pitch_e, roll_e, yaw_e = args.mount_err
d455 = UsdGeom.Xformable(stage.GetPrimAtPath("/World/D455"))
ops = d455.GetOrderedXformOps()
x0, y0, z0 = C.CAM_MOUNT_POS
ops[0].Set(Gf.Vec3d(x0 + dx, y0 + dy, z0 + dz))
q = (Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw_e) * Gf.Rotation(Gf.Vec3d(1, 0, 0), roll_e) * Gf.Rotation(Gf.Vec3d(0, 1, 0), C.CAM_MOUNT_PITCH_DEG + pitch_e)).GetQuat()
ops[1].Set(Gf.Quatf(float(q.GetReal()), *[float(v) for v in q.GetImaginary()]))
C.CAM_CALIB = OUT / "calib_truth.json"
vision.write_calib(stage.GetPrimAtPath(cam_path))
CAM_DESIGN = vision.CameraModel.from_calib(OUT / "calib_design.json")
CAM_TRUTH = vision.CameraModel.from_calib(OUT / "calib_truth.json")
K_mat = np.array([[CAM_TRUTH.fx, 0, CAM_TRUTH.cx], [0, CAM_TRUTH.fy, CAM_TRUTH.cy], [0, 0, 1.0]])   # 내부값 = camera_info (D455 공장 보정값에 해당)
log["mount_error"] = dict(dx_mm=dx * 1000, dy_mm=dy * 1000, dz_mm=dz * 1000, pitch_deg=pitch_e, roll_deg=roll_e, yaw_deg=yaw_e)
say("설치 오차", log["mount_error"])

BELT_TOP = C.BELT_TOP_Z
YC = (C.BELT_Y[0] + C.BELT_Y[1]) / 2
DOTS = [(-0.78 + 0.10 * i, YC - 0.05 + 0.05 * j) for j in range(3) for i in range(5)]     # 표적 판 점 (판을 놓은 실제 위치. 보정은 이 값을 모른다)
PLATE = np.array([[0.10 * i, 0.05 * j] for j in range(3) for i in range(5)])            # 판 좌표 (판 위에 새겨진 간격만 안다)
DISC_R = 0.006
discs = []
def make_discs(n, h):
    for k in range(n):
        p = f"/World/Calib/d{len(discs)}"
        c = cell_scene.cylinder(stage, p, (0, 0, -1.0), DISC_R, h, (0.97, 0.97, 0.97))
        discs.append(dict(path=p, op=c.GetOrderedXformOps()[0], h=h))
UsdGeom.Scope.Define(stage, "/World/Calib")

def place(d, x, y):
    d["op"].Set(Gf.Vec3d(x, y, BELT_TOP + d["h"] / 2 + 0.0001))
def hide(d):
    d["op"].Set(Gf.Vec3d(5.0, 5.0, -1.0))

# 카메라 + 장면 사진기
rp = rep.create.render_product(cam_path, C.CAM_RES)
ann = rep.AnnotatorRegistry.get_annotator("rgb"); ann.attach(rp)
ov = rep.create.camera(position=(0.45, -0.95, 0.55), look_at=(-0.30, -0.18, 0.02), focal_length=20.0)
ann_ov = rep.AnnotatorRegistry.get_annotator("rgb"); ann_ov.attach(rep.create.render_product(ov, (1280, 800)))
def shot(a=ann, sub=8):
    rep.orchestrator.step(rt_subframes=sub, pause_timeline=False, delta_time=0.0)
    return np.ascontiguousarray(np.asarray(a.get_data())[:, :, :3])

# 로봇 (티칭용)
robot = world.scene.add(SingleArticulation("/World/scara", name="scara"))
world.reset()
idx = np.array([robot.get_dof_index(n) for n in K.NAMES])
q_cmd = np.array(robot.get_joint_positions())[idx]
def q_meas():
    return np.array(robot.get_joint_positions())[idx]
def move_to(q_goal, T=0.7):
    global q_cmd
    q0 = q_cmd.copy(); n = int(T / C.PHYSICS_DT)
    for i in range(1, n + 1):
        s = i / n; s = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
        q_cmd = q0 + (q_goal - q0) * s
        robot.apply_action(ArticulationAction(joint_positions=q_cmd, joint_indices=idx))
        world.step(render=False)
    for _ in range(int(0.4 / C.PHYSICS_DT)):           # 멈출 때까지
        world.step(render=False)
def teach(x, y, top_z, label, photo=None):
    """로봇 TCP 를 표적 위 0.3 mm 로 (조그 티칭처럼) 옮기고, 측정 관절값의 FK 를 티칭 점으로 기록"""
    pose = np.array([x, y, top_z + 0.0003, 0.0])
    q_up = K.ik(pose + np.array([0, 0, 0.03, 0]), q_cmd); q_dn = K.ik(pose, q_up)
    if q_up is None or q_dn is None:
        raise RuntimeError(f"티칭 IK 실패 {label} ({x:.3f}, {y:.3f})")
    move_to(q_up); move_to(q_dn)
    p = K.fk(q_meas())
    p[:2] += rng.normal(0, args.teach_noise_mm * 1e-3, 2)      # 사람이 눈으로 맞추는 조그 티칭 오차
    if photo:
        Image.fromarray(shot(ann_ov, 16)).save(OUT / photo)
    move_to(q_up, T=0.4)
    say(f"티칭 {label}: 로봇 좌표 ({p[0] * 1000:.2f}, {p[1] * 1000:.2f}) mm, 표적 실제 ({x * 1000:.2f}, {y * 1000:.2f}) mm")
    return p[:2]

def find_discs(img, n_expect):
    hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV)
    m = ((hsv[:, :, 1] < 40) & (hsv[:, :, 2] > 200)).astype(np.uint8)
    k, lab, st, ce = cv2.connectedComponentsWithStats(m)
    cand = []
    for i in range(1, k):
        a, w_, h_ = st[i, cv2.CC_STAT_AREA], st[i, cv2.CC_STAT_WIDTH], st[i, cv2.CC_STAT_HEIGHT]
        if not 80 < a < 3000 or not 0.8 < w_ / h_ < 1.25 or not 0.70 < a / (w_ * h_) < 0.86:   # 원만 (사각형 실드·USB 제외)
            continue
        wx, wy = CAM_DESIGN.pixel_to_world(*ce[i], BELT_TOP)     # 벨트 위 시야 안의 흰 점만 (로봇·트레이 제외)
        if -0.86 < wx < -0.30 and C.BELT_Y[0] - 0.01 < wy < C.BELT_Y[1] + 0.01:
            cand.append((st[i, cv2.CC_STAT_AREA], ce[i]))
    cand.sort(key=lambda a: -a[0])
    pts = np.array([c for _, c in cand[:n_expect]], float)
    if len(pts) != n_expect:
        raise RuntimeError(f"표적 {n_expect} 개를 기대했는데 {len(pts)} 개 찾음")
    return pts

class ChainCam:
    """보정 결과로 만든 화소 -> 로봇 좌표 변환 (vision.detect 가 쓰는 CameraModel 과 같은 겉모양)"""
    def __init__(self, H, R2, t2, e_img=0.0, k=1.0, d=(1.0, 0.0)):
        self.H, self.R2, self.t2, self.e_img, self.k, self.d = H, R2, t2, e_img, k, np.array(d)
        self.shift = 0.0                                # 지금 엔코더 - 촬영 엔코더 (검증 사진은 0)
        J = np.array([[H[0, 0], H[0, 1]], [H[1, 0], H[1, 1]]]) / H[2, 2]
        self.mmpp = float(np.sqrt(abs(np.linalg.det(J)))) * 1000
    def pixel_to_world(self, u, v, plane_z=None):
        pl = cv2.perspectiveTransform(np.array([[[u, v]]], float), self.H)[0, 0]
        r = self.R2 @ pl + self.t2 + self.k * self.d * self.shift
        return float(r[0]), float(r[1])
    def mm_per_pixel(self, plane_z=None):
        return self.mmpp

def board_truth(r):
    pos, qq = r.get_world_pose(); w, qx, qy, qz = [float(v) for v in qq]
    return np.array([pos[0], pos[1], math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))])

def annotate(img, pts, labels, path, extra=None, color=(255, 60, 30)):
    im = Image.fromarray(img.copy()); dr = ImageDraw.Draw(im)
    for (u, v), lab in zip(pts, labels):
        dr.ellipse([u - 9, v - 9, u + 9, v + 9], outline=color, width=3)
        dr.text((u + 11, v - 22), lab, fill=color, font=FONT)
    if extra:
        dr.rectangle([0, 0, im.width, 28], fill=(0, 0, 0)); dr.text((8, 5), extra, fill=(255, 255, 255), font=FONT)
    im.save(OUT / path)

# PCB 12 장 (검증용, 처음엔 치워 둔다)
PCB_PATHS = [f"/World/PCBs/v{i}" for i in range(12)]
for i, p in enumerate(PCB_PATHS):
    cell_scene.add_pcb(stage, p, (5.0 + 0.1 * i, 5.0, C.FLOOR_Z + 0.01), 0.0)
make_discs(15, 0.0003); make_discs(15, 0.0016)
world.reset()
idx = np.array([robot.get_dof_index(n) for n in K.NAMES]); q_cmd = np.array(robot.get_joint_positions())[idx]
pcbs = [SingleRigidPrim(p) for p in PCB_PATHS]
for r in pcbs:
    r.initialize()
for d in discs:
    hide(d)
for _ in range(10):
    world.step(render=False)

PCB_Z = BELT_TOP + C.PCB_BOTTOM_BELOW_ORIGIN
BOARD_TOP = PCB_Z + 0.0011                           # 비전이 쓰는 평면 높이 (보드 윗면)
results = {}
for variant, h in (("plate_0p3mm", 0.0003), ("plate_1p6mm", 0.0016)):
    say(f"===== 표적 높이 {h * 1000:.1f} mm ({variant}) =====")
    ds = [d for d in discs if abs(d["h"] - h) < 1e-9]
    top = BELT_TOP + h
    # ---- 1) 카메라 단독 보정 ----
    for d, (x, y) in zip(ds, DOTS):
        place(d, x, y)
    img = shot()
    px = find_discs(img, 15)
    # 판 좌표와 짝짓기: 화소를 판 방향으로 정렬 (사진 위쪽 = +x? -> 실제 배치에 맞춰 정렬 순서를 정한다: 투영으로 대략 위치를 구해 가장 가까운 점)
    approx = np.array([CAM_DESIGN.pixel_to_world(u, v, top) for u, v in px])     # 설계값으로 대충 위치 -> 점 번호만 정한다
    order = [int(np.argmin(np.hypot(*(approx - np.array(dt)).T))) for dt in DOTS]
    px = px[order]
    H, _ = cv2.findHomography(px, PLATE, 0)
    res = cv2.perspectiveTransform(px.reshape(-1, 1, 2), H).reshape(-1, 2) - PLATE
    rms = float(np.sqrt(np.mean(np.sum(res ** 2, axis=1)))) * 1000
    obj = np.c_[PLATE, np.zeros(len(PLATE))]
    ok, rvec, tvec = cv2.solvePnP(obj, px, K_mat, None)
    Rpc, _ = cv2.Rodrigues(rvec)
    tilt = math.degrees(math.acos(abs(Rpc[2, 2])))
    rp_err = cv2.projectPoints(obj, rvec, tvec, K_mat, None)[0].reshape(-1, 2) - px
    chain_tmp = ChainCam(H, np.eye(2), np.zeros(2))
    step1 = dict(mm_per_px=round(chain_tmp.mmpp, 4), homography_rms_mm=round(rms, 4), homography_max_mm=round(float(np.max(np.hypot(*res.T))) * 1000, 4),
                 pnp_reproj_rms_px=round(float(np.sqrt(np.mean(np.sum(rp_err ** 2, axis=1)))), 4), camera_tilt_deg=round(tilt, 3),
                 camera_height_above_plate_mm=round(abs(float((Rpc.T @ tvec)[2, 0])) * 1000, 2))
    say("1) 카메라 단독 보정", step1)
    annotate(img, px, [f"{i}" for i in range(15)], f"{variant}_1_plate.png", f"1) 표적 판 {h * 1000:.1f} mm: 점 15 개 검출, mm/화소 {step1['mm_per_px']:.3f}, 잔차 RMS {rms:.3f} mm, 카메라 기울기 {tilt:.2f}°")
    np.save(OUT / f"{variant}_plate_px.npy", px)
    for d in ds:
        hide(d)
    # ---- 2) 컨베이어 보정 (Epson Vision 보정 순서) ----
    P = [(-0.74, YC - 0.035), (-0.50, YC + 0.035)]     # 표적 2 개, 시야에 대각선 (2 번이 하류)
    for d, (x, y) in zip(ds[:2], P):
        place(d, x, y)
    img = shot()
    pp = find_discs(img, 2)
    pp = pp[np.argsort([CAM_DESIGN.pixel_to_world(u, v, top)[0] for u, v in pp])]   # x 작은 쪽 = 1 번 (상류)
    c_pl = cv2.perspectiveTransform(pp.reshape(-1, 1, 2), H).reshape(-1, 2)
    annotate(img, pp, ["표적 1", "표적 2"], f"{variant}_2_two_parts.png", "2) 표적 2 개를 대각선으로 놓고 촬영 + 엔코더 래치 (e0 = 0)")
    e0 = 0.0
    e1 = 0.56                                          # 벨트를 0.56 m 움직여 로봇이 닿는 곳으로 (엔코더 값 = 이동 거리, 단위 m)
    for d, (x, y) in zip(ds[:2], P):
        place(d, x + e1, y)
    r_pts = [teach(x + e1, y, top, f"표적 {i + 1} (e1)", photo=f"{variant}_2_teach_{i + 1}.png" if i == 0 else None) for i, (x, y) in enumerate(P)]
    # 상류·하류 위치 티칭 (표적 1)
    e_u, e_d = 0.52, 0.84                              # 두 위치는 될수록 멀리 (Epson 권장)
    hide(ds[1]); place(ds[0], P[0][0] + e_u, P[0][1]); r_u = teach(P[0][0] + e_u, P[0][1], top, "상류 위치 (e_u)", photo=f"{variant}_2_teach_up.png")
    place(ds[0], P[0][0] + e_d, P[0][1]); r_d = teach(P[0][0] + e_d, P[0][1], top, "하류 위치 (e_d)", photo=f"{variant}_2_teach_down.png")
    hide(ds[0])
    dv = np.array(r_d) - np.array(r_u)
    k_scale = float(np.linalg.norm(dv) / (e_d - e_u)); dhat = dv / np.linalg.norm(dv)
    # 판 -> 로봇 (회전 + 이동): r_i - k d (e1 - e0) = R c_i + t
    rr = [np.array(r) - k_scale * dhat * (e1 - e0) for r in r_pts]
    a_pl = math.atan2(*(c_pl[1] - c_pl[0])[::-1]); a_rb = math.atan2(*(rr[1] - rr[0])[::-1])
    th = a_rb - a_pl; R2 = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    t2 = (rr[0] + rr[1]) / 2 - R2 @ (c_pl[0] + c_pl[1]) / 2
    len_err = (np.linalg.norm(rr[1] - rr[0]) - np.linalg.norm(c_pl[1] - c_pl[0])) * 1000
    step2 = dict(conveyor_dir=[round(float(v), 6) for v in dhat], conveyor_dir_deg=round(math.degrees(math.atan2(dhat[1], dhat[0])), 4),
                 encoder_scale=round(k_scale, 6), plate_to_robot_rot_deg=round(math.degrees(th), 4), plate_to_robot_t_mm=[round(float(v) * 1000, 3) for v in t2],
                 two_point_length_mismatch_mm=round(float(len_err), 4), taught=dict(r1=[round(v * 1000, 3) for v in r_pts[0]], r2=[round(v * 1000, 3) for v in r_pts[1]],
                 up=[round(v * 1000, 3) for v in r_u], down=[round(v * 1000, 3) for v in r_d]))
    say("2) 컨베이어 보정", step2)
    chain = ChainCam(H, R2, t2, e_img=e0, k=k_scale, d=dhat)
    # ---- 3) 검증: 보드 12 장 (3 번 x 4 장) ----
    errs = {"design": [], "calibrated": [], "truth": []}; rows = []
    XS = np.linspace(-0.79, -0.40, 4)
    for s_i in range(3):
        for j, r in enumerate(pcbs[s_i * 4:(s_i + 1) * 4]):
            yaw = -math.pi / 2 + math.radians(rng.uniform(-10, 10))
            pos = np.array([XS[j] + rng.uniform(-0.02, 0.02), YC + rng.uniform(-0.04, 0.04), PCB_Z + 0.0003])
            r.set_world_pose(position=pos, orientation=np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]))
            r.set_linear_velocity(np.zeros(3)); r.set_angular_velocity(np.zeros(3))
        for _ in range(40):
            world.step(render=False)
        img = shot()
        live = pcbs[s_i * 4:(s_i + 1) * 4]
        truth = [board_truth(r) for r in live]
        dets = {}
        for name, cam in (("design", CAM_DESIGN), ("calibrated", chain), ("truth", CAM_TRUTH)):
            dl = [d for d in vision.detect(img, BOARD_TOP, cam) if d["full"]]
            dets[name] = dl
            for tb in truth:
                best = min(dl, key=lambda d: math.hypot(d["x"] - tb[0], d["y"] - tb[1])) if dl else None
                if best is None or math.hypot(best["x"] - tb[0], best["y"] - tb[1]) > 0.025:
                    errs.setdefault(name + "_missed", []).append(dict(x=float(tb[0]), y=float(tb[1])))
                    continue
                e = np.array([best["x"] - tb[0], best["y"] - tb[1]])
                errs[name].append(dict(x=float(tb[0]), y=float(tb[1]), ex_mm=float(e[0] * 1000), ey_mm=float(e[1] * 1000), px=best["px"]))
        if s_i == 0:
            annotate(img, [d["px"] for d in dets["calibrated"]], [f"{d['x'] * 1000:.0f}, {d['y'] * 1000:.0f}" for d in dets["calibrated"]],
                     f"{variant}_3_verify.png", "3) 검증: 보정값으로 구한 보드 위치 (로봇 좌표 mm)", color=(255, 220, 0))
        for r in live:
            r.set_world_pose(position=np.array([5.0, 5.0 + 0.1 * pcbs.index(r), C.FLOOR_Z + 0.01]), orientation=np.array([1.0, 0, 0, 0]))
        for _ in range(10):
            world.step(render=False)
    summ = {k: dict(n=len(v)) for k, v in errs.items() if k.endswith("_missed")}
    summ.update({k: dict(n=len(v), mean_mm=round(float(np.mean([math.hypot(a["ex_mm"], a["ey_mm"]) for a in v])), 3),
                    max_mm=round(float(np.max([math.hypot(a["ex_mm"], a["ey_mm"]) for a in v])), 3)) for k, v in errs.items() if v and not k.endswith("_missed")})
    say("3) 검증", summ)
    results[variant] = dict(plate_top_above_belt_mm=h * 1000, step1=step1, step2=step2, verify=summ, verify_points=errs)
    for d in ds:
        hide(d)

# ---- 4) 큐 위치 어긋남: 보드 1 장을 시야 따라 옮기며 (벨트 이동 = 엔코더) ----
v = results["plate_1p6mm"]
H = cv2.findHomography(np.load(OUT / "plate_1p6mm_plate_px.npy"), PLATE, 0)[0]
s2 = v["step2"]
th = math.radians(s2["plate_to_robot_rot_deg"]); R2 = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
chain = ChainCam(H, R2, np.array(s2["plate_to_robot_t_mm"]) / 1000, k=s2["encoder_scale"], d=s2["conveyor_dir"])
r = pcbs[0]; yaw = -math.pi / 2 + math.radians(6.0)
drift = []
x_start = -0.80
for k_i, e in enumerate(np.arange(0.0, 0.43, 0.03)):
    r.set_world_pose(position=np.array([x_start + e, YC + 0.01, PCB_Z + 0.0003]), orientation=np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]))
    r.set_linear_velocity(np.zeros(3)); r.set_angular_velocity(np.zeros(3))
    for _ in range(30):
        world.step(render=False)
    img = shot(sub=4)
    dl = [d for d in vision.detect(img, BOARD_TOP, chain) if d["full"]]
    tb = board_truth(r)
    if dl:
        d = min(dl, key=lambda d: math.hypot(d["x"] - tb[0], d["y"] - tb[1]))
        s = d["x"] - e                                 # 큐 위치 (벨트 좌표) = 검출 x - 엔코더
        drift.append(dict(e=round(float(e), 3), x_true=round(float(tb[0]), 4), x_det=round(d["x"], 5), y_det=round(d["y"], 5), s_mm=round(s * 1000, 3)))
s_all = np.array([d["s_mm"] for d in drift])
log["queue_drift"] = dict(points=drift, s_first_mm=float(s_all[0]), s_mean_mm=round(float(np.mean(s_all)), 3), spread_mm=round(float(np.ptp(s_all)), 3),
                          first_minus_mean_mm=round(float(s_all[0] - np.mean(s_all)), 3))
say("4) 큐 위치 어긋남", {k: v for k, v in log["queue_drift"].items() if k != "points"})
log["variants"] = results
log["design_vs_truth_note"] = "design = 설계 위치 카메라 보정 파일 (설치 오차를 모름), truth = 실제(틀어진) 카메라의 정답 보정, calibrated = 이번 보정 결과"
(OUT / "calib_result.json").write_text(json.dumps(log, ensure_ascii=False, indent=1, default=float))
Image.fromarray(shot(ann_ov, 16)).save(OUT / "scene_overview.png")
say("끝:", OUT)
app.close()
