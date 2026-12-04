"""[미니 SMT 백엔드] 새 에셋 STEP 만들기 (CadQuery)

치수: cad/smt_dims.py (mm). 여기는 모양만 만든다.
출력: assets/SMT_asset/<이름>.step        에셋 하나당 STEP 하나 (부품마다 이름과 색이 붙은 어셈블리)
      assets/SMT_asset/smt_frames.json    씬을 조립할 때 필요한 기준 좌표 (포켓 / 슬롯 / 탭 / 피듀셜 ..., mm)
      assets/SMT_asset/preview/*.step     확인용 조립품 (패널 + Pico 6 장, Tripler + Pico 3 장)
      assets/SMT_asset/preview/*.npz      미리보기 그림용 메시 (render_smt_previews.py 가 그린다)

실행 (CadQuery 가상환경. Isaac Python 이 아니다):
    cd ~/Desktop/pcb_ws/isaac/v4/cad
    ../../../.venv_cad/bin/python make_smt_steps.py            # 전부
    ../../../.venv_cad/bin/python make_smt_steps.py tripler    # 이름에 tripler 가 들어간 것만
다음: python3 render_smt_previews.py (그림), ../../../.venv_cad/bin/python check_smt_steps.py (간섭 검사)
"""

import json
import math
import sys
from pathlib import Path

import cadquery as cq
import numpy as np

import smt_dims as d

CAD_DIR = Path(__file__).resolve().parent
CELL_DIR = CAD_DIR.parent
OUT = CELL_DIR / "assets" / "SMT_asset"
PREVIEW = OUT / "preview"
PICO_STEP_DIR = CELL_DIR / "assets" / "PicoW_asset"
EDITED = OUT / "edited"                                          # 사람이 FreeCAD / Fusion 으로 고친 형상. 있으면 이것을 먼저 쓴다


def edited_shape(file_name):
    """edited/<file_name>.step 의 형상 (원점은 그 파일 그대로). 없으면 None"""
    path = EDITED / f"{file_name}.step"
    if not path.is_file():
        return None
    return cq.Compound.makeCompound(cq.importers.importStep(str(path)).vals())

# 색 (r, g, b)
C = {
    "pcb_green": (0.05, 0.38, 0.16),
    "pcb_black": (0.04, 0.04, 0.05),
    "plastic": (0.06, 0.06, 0.07),
    "pin": (0.85, 0.70, 0.30),
    "gold": (0.90, 0.72, 0.25),
    "silk": (0.95, 0.95, 0.95),
    "alu": (0.72, 0.74, 0.77),
    "alu_dark": (0.42, 0.45, 0.49),
    "steel": (0.55, 0.57, 0.60),
    "belt": (0.08, 0.08, 0.08),
    "urethane": (0.85, 0.55, 0.10),
    "panel_gray": (0.80, 0.82, 0.84),
    "frame_blue": (0.20, 0.38, 0.62),
    "window": (0.10, 0.14, 0.18),
    "red": (0.85, 0.10, 0.08),
    "amber": (0.95, 0.65, 0.05),
    "green": (0.10, 0.80, 0.25),
    "table_top": (0.86, 0.87, 0.88),
}


def log(msg):
    print(f"[make_smt_steps] {msg}", flush=True)


# ============================================================
# 기본 도형 (모두 mm, 전역 좌표로 바로 만든다)
# ============================================================
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cyl(dia, z0, z1, x=0.0, y=0.0):
    return cq.Workplane("XY").circle(dia / 2).extrude(z1 - z0).translate((x, y, z0))


def cone(d0, d1, z0, z1, x=0.0, y=0.0):
    solid = cq.Solid.makeCone(d0 / 2, d1 / 2, z1 - z0, cq.Vector(x, y, z0), cq.Vector(0, 0, 1))
    return cq.Workplane("XY").add(solid)


def ring(d_out, d_in, z0, z1, x=0.0, y=0.0):
    return cq.Workplane("XY").circle(d_out / 2).circle(d_in / 2).extrude(z1 - z0).translate((x, y, z0))


def pins(points, side, z0, z1):
    """정사각 핀 여러 개 (한 덩어리)"""
    return cq.Workplane("XY").pushPoints(points).rect(side, side).extrude(z1 - z0).translate((0, 0, z0))


def square_holes(points, side, z0, z1):
    return pins(points, side, z0, z1)


def tapered_pocket(x0, x1, y0, y1, z_bottom, grow):
    """위로 갈수록 grow 만큼 넓어지는 포켓 자르개 (z_bottom 에서 정확한 크기, z = 0 에서 grow 만큼 큼)"""
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    top = 0.2                                                    # 윗면 조금 위까지 (깨끗하게 잘리게)
    g = grow * (top - z_bottom) / (0 - z_bottom)
    return (cq.Workplane("XY").workplane(offset=z_bottom).center(cx, cy).rect(x1 - x0, y1 - y0)
            .workplane(offset=top - z_bottom).rect(x1 - x0 + 2 * g, y1 - y0 + 2 * g).loft())


def frame_rect(cx, cy, w, h, line, z0, z1):
    """사각 테두리 (실크 표시)"""
    outer = box(cx - w / 2 - line, cx + w / 2 + line, cy - h / 2 - line, cy + h / 2 + line, z0, z1)
    return outer.cut(box(cx - w / 2, cx + w / 2, cy - h / 2, cy + h / 2, z0 - 1, z1 + 1))


def triangle(cx, cy, size, z0, z1, direction=+1):
    """y 방향을 가리키는 삼각형 (방향 표시)"""
    s = size
    pts = [(cx - s / 2, cy - direction * s / 2), (cx + s / 2, cy - direction * s / 2), (cx, cy + direction * s / 2)]
    return cq.Workplane("XY").polyline(pts).close().extrude(z1 - z0).translate((0, 0, z0))


# ============================================================
# 에셋 하나 = 이름 붙은 부품들의 어셈블리
# ============================================================
class Part:
    def __init__(self, name):
        self.name = name
        self.assy = cq.Assembly(name=name)
        self.items = []                                          # (이름, 모양, 색, 위치) 미리보기 / 검사용

    def add(self, shape, name, color, loc=None):
        loc = loc or cq.Location()
        self.assy.add(shape, name=name, color=cq.Color(*color), loc=loc)
        self.items.append((name, shape, color, loc))
        return self

    def add_part(self, other, name, loc):
        """다른 에셋을 통째로 (미리보기 조립품용)"""
        self.assy.add(other.assy, name=name, loc=loc)
        for n, s, c, l in other.items:
            self.items.append((f"{name}/{n}", s, c, loc * l))
        return self

    def save(self, folder=OUT):
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / f"{self.name}.step"
        self.assy.export(str(path), "STEP")
        return path

    def mesh(self, tol=0.15):
        """미리보기용 삼각형 메시 [(정점 N x 3, 삼각형 M x 3, 색)]"""
        out = []
        for _, shape, color, loc in self.items:
            objs = shape.vals() if isinstance(shape, cq.Workplane) else [shape]
            for o in objs:
                if not isinstance(o, cq.Shape):
                    continue
                verts, tris = o.moved(loc).tessellate(tol, 0.3)
                if tris:
                    out.append((np.array([v.toTuple() for v in verts]), np.array(tris), color))
        return out


# ============================================================
# 1. Pico W 수 핀헤더 (Pico STEP 좌표 그대로)
# ============================================================
def make_picow_header():
    p = Part("picow_header")
    w = d.MH_SPACER_W
    y0 = d.PICO_ORIGIN[1] - d.FH_LEN / 2
    for k, x in enumerate(d.PIN_ROW_X):
        p.add(box(x - w / 2, x + w / 2, y0, y0 + d.FH_LEN, -d.PICO_T - d.MH_SPACER_H, -d.PICO_T), f"spacer_{k}", C["plastic"])
        pts = [(x, d.PIN_Y0 + i * d.PIN_PITCH) for i in range(d.PIN_COUNT)]
        p.add(pins(pts, d.MH_PIN, d.PICO_BOTTOM_WITH_HEADER, d.MH_PIN_ABOVE), f"pins_{k}", C["pin"])
    return p


# ============================================================
# 2. Tripler (임시 3 슬롯). 원점 = 가운데 슬롯 중심, 보드 윗면
# ============================================================
def make_tripler():
    p = Part("tripler")
    board = box(d.TR_X[0], d.TR_X[1], d.TR_Y[0], d.TR_Y[1], -d.TR_T, 0)
    for hx, hy in d.tr_holes():
        board = board.cut(cyl(d.TR_HOLE_D, -d.TR_T - 1, 1, hx, hy))
    p.add(board, "board", C["pcb_black"])
    for k, (hx, hy) in enumerate(d.tr_holes()):
        p.add(ring(d.TR_HOLE_RING_D, d.TR_HOLE_D, 0, 0.04, hx, hy), f"hole_ring_{k}", C["gold"])

    hole_y = [-d.FH_LEN / 2 + d.PIN_PITCH / 2 + i * d.PIN_PITCH for i in range(d.PIN_COUNT)]
    for s in range(d.TR_SLOT_COUNT):
        sx = d.tr_slot_x(s)
        for k, dx in enumerate((-8.89, 8.89)):
            x = sx + dx
            strip = box(x - d.FH_W / 2, x + d.FH_W / 2, -d.FH_LEN / 2, d.FH_LEN / 2, 0, d.FH_H)
            strip = strip.cut(square_holes([(x, y) for y in hole_y], d.FH_HOLE, d.FH_H - d.FH_HOLE_DEPTH, d.FH_H + 1))
            p.add(strip, f"socket_{s}_{k}", C["plastic"])
            p.add(pins([(x, y) for y in hole_y], d.MH_PIN, -d.TR_T - d.FH_TAIL, -d.TR_T), f"tails_{s}_{k}", C["pin"])
        # 실크: 슬롯 테두리 + USB 방향 삼각형
        p.add(frame_rect(sx, 0.675, d.PICO_W + 0.6, d.PICO_L + d.PICO_USB_OVERHANG + 0.6, 0.3, 0, 0.02),
              f"silk_slot_{s}", C["silk"])
        p.add(triangle(sx, d.TR_Y[1] - 2.2, 2.4, 0, 0.02), f"silk_arrow_{s}", C["silk"])
    # 핀 이름 칸 (글자 대신 짧은 흰 줄)
    marks = None
    for y in hole_y:
        m = box(d.TR_LABEL_X[0], d.TR_LABEL_X[0] + 5.0, y - 0.35, y + 0.35, 0, 0.02)
        marks = m if marks is None else marks.union(m)
    p.add(marks, "silk_labels", C["silk"])
    return p


# ============================================================
# 3. 2 x 3 패널 (프레임 + 탭 + 피듀셜). 유닛(Pico)은 기존 보드 USD 를 씬에서 얹는다
# ============================================================
def make_panel():
    p = Part("panel_2x3")
    X, Y = d.PN_SIZE
    frame = box(-X / 2, X / 2, -Y / 2, Y / 2, -d.PICO_T, 0)
    for r in range(d.PN_ROWS):
        for c in range(d.PN_COLS):
            x, y = d.pn_unit_center(r, c)
            hx, hy = d.PICO_W / 2 + d.PN_SLOT, d.PICO_L / 2 + d.PN_SLOT
            frame = frame.cut(box(x - hx, x + hx, y - hy, y + hy, -2, 1))
    for tx, ty in d.PN_TOOLING:
        frame = frame.cut(cyl(d.PN_TOOLING_D, -2, 1, tx, ty))
    p.add(frame, "frame", C["pcb_green"])
    for name, _, tx, ty in d.pn_tabs():
        p.add(box(tx - d.PN_TAB_W / 2, tx + d.PN_TAB_W / 2, ty - d.PN_SLOT / 2, ty + d.PN_SLOT / 2, -d.PICO_T, 0),
              name, C["pcb_green"])
    for k, (fx, fy) in enumerate(d.PN_FIDUCIALS):
        p.add(cyl(d.PN_FIDUCIAL_D, 0, 0.035, fx, fy), f"fiducial_{k}", C["gold"])
        p.add(ring(d.PN_FIDUCIAL_CLEAR_D, d.PN_FIDUCIAL_D, 0, 0.01, fx, fy), f"fiducial_clear_{k}", C["pcb_black"])
    lx, ly, lw, lh = d.PN_LABEL
    p.add(box(lx - lw / 2, lx + lw / 2, ly - lh / 2, ly + lh / 2, 0, 0.02), "label", C["silk"])
    return p


# ============================================================
# 4. 디패널 픽업 스테이션: 지지 지그 / 리프트 실린더 / 클램프 / 스토퍼
# ============================================================
def make_depanel_nest():
    p = Part("depanel_nest")
    X, Y, T = d.NJ_SIZE
    plate = box(-X / 2, X / 2, -Y / 2, Y / 2, -T, 0)
    for r in range(d.PN_ROWS):
        for c in range(d.PN_COLS):
            x, y = d.pn_unit_center(r, c)
            for dx in (-8.89, 8.89):
                w = d.NJ_CHANNEL_W
                plate = plate.cut(box(x + dx - w / 2, x + dx + w / 2, y - d.NJ_CHANNEL_LEN / 2, y + d.NJ_CHANNEL_LEN / 2,
                                      -d.NJ_CHANNEL_DEPTH, 1))
    p.add(plate, "plate", C["alu"])
    for k, (tx, ty) in enumerate(d.PN_TOOLING):
        pin = cyl(d.NJ_PIN_D, -2, d.NJ_PIN_H - 0.8, tx, ty).union(cone(d.NJ_PIN_D, 1.2, d.NJ_PIN_H - 0.8, d.NJ_PIN_H, tx, ty))
        p.add(pin, f"locate_pin_{k}", C["steel"])
    return p


def make_lift_cylinder():
    p = Part("lift_cylinder")
    body_d, body_len, rod_d = d.LIFT_CYL
    p.add(box(-30, 30, -30, 30, -5, 0), "top_flange", C["alu"])
    p.add(cyl(rod_d, -45, -5), "rod", C["steel"])
    p.add(cyl(body_d, -45 - body_len, -45), "body", C["alu_dark"])
    p.add(box(-30, 30, -30, 30, -50 - body_len, -45 - body_len), "base_flange", C["alu"])
    return p


def make_clamp_jaw():
    """팝업형 끝면 클램프 (올라온 상태). 원점: 패널에 닿는 면 가운데 (패널 쪽 = +x).
    씬에서는 rod + jaw + pad 를 z 로 CLAMP_DROP 만큼 내렸다 올린다"""
    p = Part("clamp_jaw")
    t, l, h = d.CLAMP_JAW
    p.add(box(-t, -1.0, -l / 2, l / 2, -h / 2, h / 2), "jaw", C["steel"])
    p.add(box(-1.0, 0.0, -l / 2 + 3, l / 2 - 3, -h / 2 + 2, h / 2 - 2), "pad", C["urethane"])
    p.add(cyl(10.0, -60.0, -h / 2, -t / 2, 0), "rod", C["steel"])
    p.add(cyl(25.0, -140.0, -60.0, -t / 2, 0), "body", C["alu_dark"])
    return p


# ============================================================
# 4-1. 검사 박스 (천장 카메라 + 조명). 카메라는 씬에서 USD 카메라로 같은 자리에 만든다
# ============================================================
def add_camera(p, x, y, lens_z):
    """천장에 매달린 카메라 + 링 조명 (렌즈 끝이 lens_z)"""
    p.add(box(x - 20, x + 20, y - 20, y + 20, lens_z + 15, lens_z + 75), "camera_body", C["pcb_black"])
    p.add(cyl(20, lens_z, lens_z + 15, x, y), "lens", C["steel"])
    p.add(ring(70, 30, lens_z + 2, lens_z + 10, x, y), "ring_light", C["silk"])


def make_aoi_hood():
    """AOI 박스. 원점: 박스 한가운데의 패스 라인. 옆벽이 레일 가이드 위에 얹히고, 양 끝은 패널이 지나가게 열려 있다"""
    p = Part("aoi_hood")
    X, Y, H = d.AOI_HOOD
    t, base = d.CB_WALL, d.RL_GUIDE_H
    for side, s in (("L", 1), ("R", -1)):
        y0, y1 = (Y / 2 - t, Y / 2) if s > 0 else (-Y / 2, -Y / 2 + t)
        p.add(box(-X / 2, X / 2, y0, y1, base, H), f"side_{side}", C["panel_gray"])
    for end, ex in (("in", -X / 2), ("out", X / 2 - t)):
        p.add(box(ex, ex + t, -Y / 2 + t, Y / 2 - t, d.AOI_PASSAGE_Z, H), f"end_{end}", C["panel_gray"])
    p.add(box(-X / 2, X / 2, -Y / 2, Y / 2, H, H + t), "roof", C["panel_gray"])
    add_camera(p, 0, 0, d.CAM_HEIGHT)
    for k, bx in enumerate((-X / 2 + 25, X / 2 - 25)):
        p.add(box(bx - 8, bx + 8, -Y / 2 + 15, Y / 2 - 15, H - 12, H), f"bar_light_{k}", C["silk"])
    return p, {"origin": "박스 한가운데의 패스 라인", "camera_lens_z": d.CAM_HEIGHT, "passage_top_z": d.AOI_PASSAGE_Z}


def make_assembly_hood():
    """조립 검사 박스 (작업대 위). 원점: 바닥 한가운데 = 작업대 윗면. -x 면이 열려 있어 로봇 B 가 조립체를 넣는다"""
    p = Part("assembly_hood")
    X, Y, H = d.ASSY_HOOD
    t = d.CB_WALL
    p.add(box(-X / 2, X / 2, -Y / 2, -Y / 2 + t, 0, H), "side_R", C["panel_gray"])
    p.add(box(-X / 2, X / 2, Y / 2 - t, Y / 2, 0, H), "side_L", C["panel_gray"])
    p.add(box(X / 2 - t, X / 2, -Y / 2 + t, Y / 2 - t, 0, H), "back", C["panel_gray"])
    p.add(box(-X / 2, X / 2, -Y / 2, Y / 2, H, H + t), "roof", C["panel_gray"])
    p.add(box(-X / 2 + 25, X / 2 - 25, -Y / 2 + 25, Y / 2 - 25, 0, 2), "base_plate", C["pcb_black"])
    p.add(box(-X / 2 + 60, -X / 2 + 64, -40, 40, 2, 3), "place_mark", C["silk"])
    add_camera(p, 0, 0, d.CAM_HEIGHT)
    return p, {"origin": "바닥 한가운데 (작업대 윗면)", "camera_lens_z": d.CAM_HEIGHT, "open_side": "-x",
               "place_point": [0.0, 0.0, 2.0]}


# ============================================================
# 4-2. 환경 STEP 에만 쓰는 자리 표시: 로봇 받침대 + 도달 범위, AMR 차체
# ============================================================
def make_robot_placeholder():
    """원점: 받침대 바닥 한가운데. 받침대 위 원기둥 = 로봇 베이스, 얇은 고리 = 도달 범위 (받침대 윗면 높이에서 반지름 900)"""
    p = Part("robot_placeholder")
    w, h = d.ROBOT_PEDESTAL
    p.add(box(-w / 2, w / 2, -w / 2, w / 2, 0, h), "pedestal", C["alu_dark"])
    import smt_layout as _lay
    _f = _lay.PEDESTAL_FOOT / 2.0
    p.add(box(-_f, _f, -_f, _f, 0, 15), "pedestal_foot", C["alu_dark"])
    p.add(cyl(150, h, h + 140), "robot_base_stub", C["silk"])
    p.add(ring(2 * 900, 2 * 890, h, h + 2), "reach_ring_900", C["amber"])
    return p


def make_amr_placeholder():
    """iw_hub 자리. 원점: 차체 가운데 바닥, 앞 = +x"""
    p = Part("amr_placeholder")
    L, W, H = d.AMR_BODY
    p.add(box(-L / 2, L / 2, -W / 2, W / 2, 40, H - 20), "chassis", C["frame_blue"])
    p.add(box(-L / 2 + 30, L / 2 - 30, -W / 2 + 30, W / 2 - 30, H - 20, H), "lift", C["alu"])
    for k, (wx, wy) in enumerate([(sx * (L / 2 - 120), sy * (W / 2 - 40)) for sx in (-1, 1) for sy in (-1, 1)]):
        p.add(cyl(80, 0, 40, wx, wy), f"wheel_{k}", C["belt"])
    return p


def guide_bar(length, t, h, c):
    """코너 가이드 막대 하나. 안쪽 면이 x = 0 (트레이 쪽 = -x), 몸통은 +x 로, 길이는 y 방향.
    안쪽 위 모서리가 c 만큼 비스듬히 깎여 트레이가 내려오면서 자리로 들어간다"""
    prof = [(0, 0), (t, 0), (t, h), (c, h), (0, h - c)]
    return cq.Workplane("XZ").polyline(prof).close().extrude(length / 2, both=True)


def make_amr_tray_fixture():
    """AMR(iw_hub) 리프트 위 완제품 트레이 거치대. 원점: 판 윗면 한가운데 = 트레이 밑면.
    둥근 핀 + 다이아몬드 핀(밑면 구멍), 코너 가이드 4 곳(입구 모따기), 방향 키 블록, 스윙 클램프 2 개(턱을 위에서 누른다),
    트레이 감지 센서. 움직이는 부품: clamp_arm_0/1 (풀 때 위로 올라가며 90° 돈다)"""
    F, P = d.TRAY_FIXTURE, d.PRODUCT_TRAY
    p = Part("amr_tray_fixture")
    px, py, pt = F["plate"]
    p.add(box(-px / 2, px / 2, -py / 2, py / 2, -pt, 0), "plate", C["alu"])
    lift = d.AMR_BODY[2] - d.AMR_TRAY_SEAT_Z                      # 리프트 윗면 (원점 기준, -170)
    s, (sx, sy) = F["post"], F["post_xy"]
    for k, (x, y) in enumerate([(i * sx, j * sy) for i in (-1, 1) for j in (-1, 1)]):
        p.add(box(x - s / 2, x + s / 2, y - s / 2, y + s / 2, lift, -pt), f"post_{k}", C["alu_dark"])

    (ax, ay), (bx, by) = P["locate_holes"]
    line_deg = math.degrees(math.atan2(by - ay, bx - ax))
    for k, (x, y) in enumerate(P["locate_holes"]):
        pin = cyl(F["pin_d"], -1, F["pin_h"] - 1.5, x, y).union(cone(F["pin_d"], 4.0, F["pin_h"] - 1.5, F["pin_h"], x, y))
        if k == 1:                                               # 다이아몬드 핀: 두 핀을 잇는 방향으로만 얇게
            land = box(-1.6, 1.6, -6, 6, -2, F["pin_h"] + 1).rotate((0, 0, 0), (0, 0, 1), line_deg).translate((x, y, 0))
            pin = pin.intersect(land)
        p.add(pin, ("round_pin" if k == 0 else "diamond_pin"), C["steel"])

    X, Y = P["size"]
    gc = F["guide_clear"]
    t, h, L, c = F["guide"]
    k = 0
    for cx_s in (-1, 1):
        for cy_s in (-1, 1):
            # x 쪽 면을 막는 막대 (길이 y) + y 쪽 면을 막는 막대 (길이 x)
            bar_x = guide_bar(L, t, h, c).rotate((0, 0, 0), (0, 0, 1), 0 if cx_s > 0 else 180)
            p.add(bar_x.translate((cx_s * (X / 2 + gc), cy_s * (Y / 2 - L / 2), 0)), f"guide_{k}x", C["alu_dark"])
            bar_y = guide_bar(L, t, h, c).rotate((0, 0, 0), (0, 0, 1), 90 if cy_s > 0 else -90)
            p.add(bar_y.translate((cx_s * (X / 2 - L / 2), cy_s * (Y / 2 + gc), 0)), f"guide_{k}y", C["alu_dark"])
            k += 1
    # 방향 키: 트레이의 모따기 모서리(-x, +y)에 들어가는 삼각 블록. 트레이를 거꾸로 놓으면 여기에 걸린다
    kc = P["key_chamfer"]
    off = gc * math.sqrt(2)
    x0, y0 = -X / 2 - gc, Y / 2 + gc
    tri = [(x0, y0), (-X / 2 + kc - off - gc, y0), (x0, Y / 2 - kc + off + gc)]
    p.add(cq.Workplane("XY").polyline(tri).close().extrude(h - c), "key_block", C["red"])

    # 스윙 클램프 (닫힌 상태): 기둥 + 팔. 팔 밑면이 턱 윗면에 닿는다
    rim_top = P["body_h"] + P["rim_h"]                            # 트레이 밑면에서 턱 윗면까지 (34)
    for i, sgn in enumerate((-1, 1)):
        cy = sgn * F["clamp_y"]
        p.add(cyl(28, 0, rim_top - 4, 0, cy), f"clamp_body_{i}", C["frame_blue"])
        y0_, y1_ = sorted((cy, sgn * (Y / 2 - F["clamp_reach"])))  # 팔 끝이 턱 위로 6 mm 들어온다
        arm = box(-10, 10, y0_, y1_, rim_top, rim_top + 10).union(cyl(12, rim_top - 4, rim_top, 0, cy))
        p.add(arm, f"clamp_arm_{i}", C["steel"])
    # 트레이 감지 센서 (+x 면 가운데를 본다)
    sx0 = X / 2 + F["sensor_gap"]
    p.add(box(sx0, sx0 + 20, -10, 10, 4, 20), "tray_sensor", C["pcb_black"])
    p.add(cyl(5, 20, 23, sx0 + 14, 0), "sensor_led", C["green"])
    return p, {"origin": "판 윗면 한가운데 = 트레이 밑면", "tray_origin": [0.0, 0.0, P["body_h"]],
               "lift_top_z": lift, "pins": {"round": list(P["locate_holes"][0]), "diamond": list(P["locate_holes"][1])},
               "moving": {"clamp_arm_0": "z 올림 + 90° 회전", "clamp_arm_1": "z 올림 + 90° 회전"},
               "clamp_arm_bottom_z": rim_top, "sensor": "tray_sensor", "present_tol": F["present_tol"],
               "stack_pitch": d.PRODUCT_STACK_PITCH}


def make_stopper():
    p = Part("stopper")                                          # 원점: 핀 축과 패스 라인. 핀은 올라온 상태
    pin_d, pin_h = d.STOPPER
    p.add(cyl(16.0, -45, -15), "body", C["alu_dark"])
    p.add(cyl(pin_d, -15, pin_h - 11), "rod", C["steel"])
    return p


# ============================================================
# 5. 트레이 / 버퍼 / 지그 / 스크랩함
# ============================================================
def pico_pocket_cutters(ox, oy):
    """(ox, oy) 에 Pico 원점이 오는 포켓 자르개 (윗면 z = 0 기준)"""
    cl = d.NEST_CLEAR
    x0, x1 = ox - d.PICO_W / 2 - cl, ox + d.PICO_W / 2 + cl
    y0, y1 = oy - d.PICO_L / 2 - cl, oy + d.PICO_L / 2 + d.PICO_USB_OVERHANG + cl
    cut = tapered_pocket(x0, x1, y0, y1, -d.NEST_LEDGE, d.NEST_TAPER)
    for dx in (-8.89, 8.89):
        w = d.NEST_CH_W
        cut = cut.union(box(ox + dx - w / 2, ox + dx + w / 2, oy - d.FH_LEN / 2 - 0.6, oy + d.FH_LEN / 2 + 0.6,
                            -d.NEST_LEDGE - d.NEST_CH_DEPTH, -d.NEST_LEDGE + 0.01))
    return cut


def make_pico_tray(name):
    cols, rows, px, py, T, color = d.PICO_TRAYS[name]
    p = Part(name)
    W, H = cols * px + 2 * d.TRAY_MARGIN, rows * py + 2 * d.TRAY_MARGIN
    tray = box(-W / 2, W / 2, -H / 2, H / 2, -T, 0)
    seats = {}
    for r in range(rows):
        for c in range(cols):
            ox, oy = (c - (cols - 1) / 2) * px, (r - (rows - 1) / 2) * py
            tray = tray.cut(pico_pocket_cutters(ox, oy))
            seats[f"pocket_{r}_{c}"] = [ox, oy, -d.NEST_LEDGE + d.PICO_T / 2]
    import gripper_cfg as g

    shape = edited_shape(d.PICO_TRAY_EDITED)
    if shape is not None:                                        # v5: 핑거 홈을 판 형상 (모서리 표시도 들어 있다)
        bb = shape.BoundingBox()
        assert abs(bb.xlen - W) < 0.01 and abs(bb.ylen - H) < 0.01 and abs(bb.zmin + T) < 0.01, (name, bb.xlen, bb.ylen, bb.zmin)
        p.add(shape, "tray", color)
    else:
        p.add(tray, "tray", color)
        p.add(triangle(-W / 2 + 6, H / 2 - 6, 5, 0, 0.05), "corner_mark", C["silk"])   # 1 번 모서리 표시
    notch = {"length": g.NOTCH_LENGTH, "width": g.NOTCH_WIDTH, "inside": g.NOTCH_INSIDE, "depth": g.NOTCH_DEPTH,
             "pocket_half_w": g.POCKET_HALF_W, "note": "포켓 양옆 (x 방향) 의 핑거 홈. 포켓 중심 기준 y 는 가운데, 길이는 y 방향"}
    return p, {"size": [W, H, T], "pico_seats": seats, "ledge_z": -d.NEST_LEDGE, "finger_notch": notch,
               "edited": shape is not None}


def tripler_pocket_cutters(ox, oy, depth, clear):
    """Tripler 원점이 (ox, oy) 에 오는 포켓 + 납땜 꼬리 홈"""
    cut = box(ox + d.TR_X[0] - clear, ox + d.TR_X[1] + clear, oy + d.TR_Y[0] - clear, oy + d.TR_Y[1] + clear, -depth, 1)
    tx = d.tr_slot_x(d.TR_SLOT_COUNT - 1) + 8.89 + 2.0
    ty = d.FH_LEN / 2 + 2.0
    return cut.union(box(ox - tx, ox + tx, oy - ty, oy + ty, -depth - d.TR_TAIL_CAVITY, -depth + 0.01))


def make_tripler_tray(name):
    n, pitch, depth, T, color = d.TRIPLER_TRAYS[name]
    p = Part(name)
    cl, m = d.TR_POCKET_CLEAR, d.TRAY_MARGIN
    bx = (d.TR_X[0] + d.TR_X[1]) / 2                              # Tripler 보드 가운데 x (원점 기준)
    W = d.TR_X[1] - d.TR_X[0] + 2 * (cl + m)
    H = (n - 1) * pitch + d.TR_Y[1] - d.TR_Y[0] + 2 * (cl + m)
    tray = box(-W / 2, W / 2, -H / 2, H / 2, -T, 0)
    seats = {}
    for i in range(n):
        ox, oy = -bx, (i - (n - 1) / 2) * pitch
        tray = tray.cut(tripler_pocket_cutters(ox, oy, depth, cl))
        seats[f"pocket_{i}"] = [ox, oy, -depth + d.TR_T]
    info = {"size": [W, H, T], "tripler_seats": seats, "ledge_z": -depth}
    shape = edited_shape(name) if name == "tripler_nest_tray" else None
    if shape is not None:                                        # v5: 위치 결정 핀을 단 형상 (조립 지그를 대신한다)
        bb = shape.BoundingBox()
        assert abs(bb.xlen - W) < 0.01 and abs(bb.ylen - H) < 0.01 and abs(bb.zmin + T) < 0.01, (name, bb.xlen, bb.ylen, bb.zmin)
        p.add(shape, "tray", color)
    else:
        p.add(tray, "tray", color)
        p.add(triangle(-W / 2 + 6, H / 2 - 6, 5, 0, 0.05), "corner_mark", C["silk"])
    if name == "tripler_nest_tray":
        # 핀: 포켓 중심(= 놓인 Tripler 보드 한가운데) 기준. Tripler 원점은 가운데 슬롯이라 보드 한가운데에서 -bx 만큼 떨어져 있다
        info["pins"] = {f"{pin}_{i}": [dx, (i - (n - 1) / 2) * pitch + dy, -depth + d.NEST_PIN_ABOVE_LEDGE]
                        for i in range(n) for pin, (dx, dy) in d.NEST_PINS.items()}
        info["pin_d"] = d.NEST_PIN_D
        info["slots"] = {f"pocket_{i}/slot_{s}": [seats[f"pocket_{i}"][0] + d.tr_slot_x(s), seats[f"pocket_{i}"][1],
                                                  seats[f"pocket_{i}"][2] + d.FH_H]          # 소켓 윗면
                         for i in range(n) for s in range(d.TR_SLOT_COUNT)}
        info["edited"] = shape is not None
    return p, info


def datamatrix_cells(n=10, seed=7):
    """DataMatrix 처럼 보이는 칸 무늬 (n x n). 왼쪽 열 / 아래 행은 꽉 차고, 위 행 / 오른쪽 열은 번갈아"""
    cells = []
    v = seed
    for i in range(n):
        for j in range(n):
            if i == 0 or j == 0:
                on = True
            elif j == n - 1:
                on = i % 2 == 0
            elif i == n - 1:
                on = j % 2 == 0
            else:
                v = (v * 1103515245 + 12345) & 0x7FFFFFFF
                on = (v >> 16) & 1
            if on:
                cells.append((i, j))
    return cells


def make_product_tray():
    """AMR 위 완제품 트레이 (Tripler 조립체 4 개). 원점: 몸체 윗면 한가운데"""
    P = d.PRODUCT_TRAY
    p = Part("product_tray")
    X, Y = P["size"]
    H, rh, rw = P["body_h"], P["rim_h"], P["rim_w"]
    fh, fc = P["foot_h"], P["foot_clear"]
    fx, fy = X / 2 - rw - fc, Y / 2 - rw - fc
    body = box(-X / 2, X / 2, -Y / 2, Y / 2, -H + fh, 0)
    body = body.union(box(-fx, fx, -fy, fy, -H, -H + fh))                     # 아래 발 (쌓을 때 밑 트레이 턱 안에 들어간다)
    body = body.union(box(-X / 2, X / 2, -Y / 2, Y / 2, 0, rh).cut(box(-X / 2 + rw, X / 2 - rw, -Y / 2 + rw, Y / 2 - rw, -1, rh + 1)))
    kc = P["key_chamfer"]
    tri = [(-X / 2 - 1, Y / 2 + 1), (-X / 2 + kc, Y / 2 + 1), (-X / 2 - 1, Y / 2 - kc)]
    body = body.cut(cq.Workplane("XY").polyline(tri).close().extrude(H + rh + 2).translate((0, 0, -H - 1)))

    bx = (d.TR_X[0] + d.TR_X[1]) / 2
    bw, bh = (d.TR_X[1] - d.TR_X[0]) / 2, (d.TR_Y[1] - d.TR_Y[0]) / 2
    cl, dep = P["pocket_clear"], P["board_depth"]
    (nc, nr), (pxp, pyp) = P["pockets"], P["pitch"]
    seats = {}
    for r in range(nr):
        for c in range(nc):
            cx, cy = (c - (nc - 1) / 2) * pxp, (r - (nr - 1) / 2) * pyp            # 보드 가운데
            ox = cx - bx                                                         # Tripler 원점 x
            cut = tapered_pocket(cx - bw - cl, cx + bw + cl, cy - bh - cl, cy + bh + cl, -dep, P["pocket_taper"])
            tx = d.tr_slot_x(d.TR_SLOT_COUNT - 1) + 8.89 + 2.0
            ty = d.FH_LEN / 2 + 2.0
            cut = cut.union(box(ox - tx, ox + tx, cy - ty, cy + ty, -dep - d.TR_TAIL_CAVITY, -dep + 0.01))
            nx = cx + (1 if cx > 0 else -1) * (bw + cl)                          # 바깥 끝 손가락 홈
            cut = cut.union(cyl(P["notch_d"], -dep + 3, 1, nx, cy))
            body = body.cut(cut)
            seats[f"pocket_{r}_{c}"] = [ox, cy, -dep + d.TR_T]
    hd = P["hole_d"]
    (ax, ay), (bx2, by2) = P["locate_holes"]
    body = body.cut(cyl(hd, -H - 1, -H + P["hole_depth"], ax, ay))
    ang = math.degrees(math.atan2(by2 - ay, bx2 - ax))
    sl = P["slot_len"] - hd
    slot = box(-sl / 2, sl / 2, -hd / 2, hd / 2, -H - 1, -H + P["hole_depth"])
    slot = slot.union(cyl(hd, -H - 1, -H + P["hole_depth"], -sl / 2, 0)).union(cyl(hd, -H - 1, -H + P["hole_depth"], sl / 2, 0))
    body = body.cut(slot.rotate((0, 0, 0), (0, 0, 1), ang).translate((bx2, by2, 0)))
    for fx_, fy_ in P["fiducials"]:
        body = body.cut(cyl(3.0, rh - 0.3, rh + 1, fx_, fy_))
    p.add(body, "tray", P["color"])

    # 트레이 ID: 윗면 DataMatrix + 앞면(-y) 라벨, 턱 위 피듀셜 2 개
    qx, qy = P["code_xy"]
    qs = P["code_size"]
    p.add(box(qx - qs / 2 - 1.5, qx + qs / 2 + 1.5, qy - qs / 2 - 1.5, qy + qs / 2 + 1.5, 0, 0.04), "id_label", C["silk"])
    cell = qs / 10
    pts = [(qx - qs / 2 + (i + 0.5) * cell, qy - qs / 2 + (j + 0.5) * cell) for i, j in datamatrix_cells()]
    p.add(cq.Workplane("XY").pushPoints(pts).rect(cell, cell).extrude(0.03).translate((0, 0, 0.04)), "id_code", C["pcb_black"])
    p.add(box(-30, 30, -Y / 2 - 0.05, -Y / 2, -H + fh + 3, -3), "side_label", C["silk"])
    bars = [(-26 + 1.3 * i, w) for i, w in enumerate([0.6, 0.3, 0.9, 0.3, 0.6, 0.9, 0.3, 0.6, 0.3, 0.9, 0.6, 0.3,
                                                         0.9, 0.6, 0.3, 0.6, 0.9, 0.3, 0.6, 0.3, 0.9, 0.3, 0.6, 0.9,
                                                         0.3, 0.6, 0.9, 0.3, 0.6, 0.3, 0.9, 0.6, 0.3, 0.6, 0.9, 0.3,
                                                         0.6, 0.3, 0.9, 0.6])]
    bar = None
    for bxp, w in bars:
        one = box(bxp, bxp + w, -Y / 2 - 0.08, -Y / 2 - 0.05, -H + fh + 6, -6)
        bar = one if bar is None else bar.union(one)
    p.add(bar, "side_barcode", C["pcb_black"])
    for k, (fx_, fy_) in enumerate(P["fiducials"]):            # 턱에 0.3 mm 파인 자리 안 (쌓은 트레이에 안 닿게)
        p.add(cyl(2.0, rh - 0.3, rh - 0.26, fx_, fy_), f"fiducial_{k}", C["gold"])
    return p, {"origin": "몸체 윗면 한가운데 (둘레 턱은 z 0 ~ 8, 밑면 z -26)", "size": [X, Y, H + rh],
               "tripler_seats": seats, "stack_pitch": d.PRODUCT_STACK_PITCH,
               "locate_holes": {"round": list(P["locate_holes"][0]), "slot": list(P["locate_holes"][1])},
               "key_corner": "-x, +y (모따기)", "fiducials": [list(f) for f in P["fiducials"]],
               "id_code_xy": list(P["code_xy"])}


def make_tripler_jig():
    p = Part("tripler_jig")
    cl, m = 0.3, d.JIG_MARGIN
    bx = (d.TR_X[0] + d.TR_X[1]) / 2
    ox = -bx                                                     # 놓인 Tripler 의 원점 x
    W = d.TR_X[1] - d.TR_X[0] + 2 * (cl + m)
    H = d.TR_Y[1] - d.TR_Y[0] + 2 * (cl + m)
    plate = box(-W / 2, W / 2, -H / 2, H / 2, -d.JIG_T, 0)
    plate = plate.cut(tripler_pocket_cutters(ox, 0.0, d.JIG_POCKET_DEPTH, cl))
    p.add(plate, "plate", C["alu"])
    holes = d.tr_holes()
    (ax, ay), (bx2, by2) = holes[d.TR_LOCATE_HOLES[0]], holes[d.TR_LOCATE_HOLES[1]]
    line_deg = math.degrees(math.atan2(by2 - ay, bx2 - ax))
    for k, hi in enumerate(d.TR_LOCATE_HOLES):
        hx, hy = holes[hi]
        x = ox + hx
        z0 = -d.JIG_POCKET_DEPTH - 0.5
        pin = cyl(d.JIG_PIN_D, z0, d.JIG_PIN_TOP - 0.6, x, hy).union(cone(d.JIG_PIN_D, 1.2, d.JIG_PIN_TOP - 0.6, d.JIG_PIN_TOP, x, hy))
        if k == 1:                                               # 다이아몬드 핀: 두 핀을 잇는 방향으로만 얇게
            land = box(-0.5, 0.5, -3, 3, z0 - 1, d.JIG_PIN_TOP + 1).rotate((0, 0, 0), (0, 0, 1), line_deg).translate((x, hy, 0))
            pin = pin.intersect(land)
        p.add(pin, ("round_pin" if k == 0 else "diamond_pin"), C["steel"])
    p.add(triangle(ox, H / 2 - 5, 5, 0, 0.05), "usb_mark", C["silk"])
    return p, {"size": [W, H, d.JIG_T], "tripler_seat": [ox, 0.0, d.JIG_SEAT_Z]}


def make_scrap_bin():
    p = Part("scrap_bin")                                        # 원점: 바닥 한가운데
    x, y, h, t = d.SCRAP_BIN
    shell = box(-x / 2, x / 2, -y / 2, y / 2, 0, h).cut(box(-x / 2 + t, x / 2 - t, -y / 2 + t, y / 2 - t, t, h + 1))
    p.add(shell, "bin", C["alu_dark"])
    p.add(box(-40, 40, -y / 2 - 0.5, -y / 2, h - 45, h - 15), "label", C["red"])
    return p


# ============================================================
# 6. 에지 레일 / 셔틀
# ============================================================
def add_rails(p, length, legs=True, motor=True):
    """패스 라인(z = 0) 기준 레일 한 쌍. L = +y 쪽 레일, R = -y 쪽 레일 (+x 로 갈 때 왼쪽 / 오른쪽)"""
    hx = length / 2
    for side, s in (("L", 1), ("R", -1)):
        def ys(a, b):
            return (min(s * a, s * b), max(s * a, s * b))
        y0, y1 = ys(d.RL_BELT_IN - 1.0, d.RL_OUT)
        body = box(-hx + 6, hx - 6, y0, y1, d.RL_BODY_BOTTOM, -d.RL_BELT_T)
        g0, g1 = ys(d.RL_GUIDE_IN, d.RL_OUT)
        body = body.union(box(-hx + 6, hx - 6, g0, g1, -d.RL_BELT_T, d.RL_GUIDE_H))
        p.add(body, f"rail_{side}", C["alu"])
        b0, b1 = ys(d.RL_BELT_IN, d.RL_GUIDE_IN)
        p.add(box(-hx + 6, hx - 6, b0, b1, -d.RL_BELT_T, 0), f"belt_{side}", C["belt"])
        # 끝판: 모듈 길이 안쪽 6 mm. 패널이 지나가는 벨트 쪽(가이드 안쪽)은 벨트 아래까지만 (모듈 사이를 패널이 건넌다)
        for k, ex in enumerate((-hx, hx - 6)):
            cap = box(ex, ex + 6, g0, g1, d.RL_BODY_BOTTOM, d.RL_GUIDE_H)
            u0, u1 = ys(d.RL_BELT_IN - 1.0, d.RL_GUIDE_IN)
            cap = cap.union(box(ex, ex + 6, u0, u1, d.RL_BODY_BOTTOM, -d.RL_BELT_T))
            p.add(cap, f"end_cap_{side}{k}", C["alu_dark"])
    for k, cx in enumerate((-hx + 40, hx - 40)):
        p.add(box(cx - 15, cx + 15, -d.RL_OUT, d.RL_OUT, d.RL_BODY_BOTTOM, d.RL_BODY_BOTTOM + 15), f"cross_{k}", C["alu_dark"])
        if legs:
            for side, s in (("L", 1), ("R", -1)):
                ly = s * (d.RL_OUT - d.RL_LEG / 2)
                floor = -d.PASS_LINE_H
                p.add(box(cx - d.RL_LEG / 2, cx + d.RL_LEG / 2, ly - d.RL_LEG / 2, ly + d.RL_LEG / 2,
                          floor + 12, d.RL_BODY_BOTTOM), f"leg_{k}{side}", C["alu_dark"])
                p.add(cyl(50, floor, floor + 12, cx, ly), f"foot_{k}{side}", C["belt"])
    if motor:
        p.add(box(hx - 90, hx - 30, -d.RL_OUT - 55, -d.RL_OUT, -55, -10), "motor", C["frame_blue"])
    return p


def make_rail_module(name, length):
    p = Part(f"edge_rail_{name}")
    add_rails(p, length)
    return p, {"length": length}


def make_shuttle():
    car = Part("shuttle_carriage")                               # 원점: 캐리어 한가운데의 패스 라인
    L = d.SH_CARRIAGE_LEN
    add_rails(car, L, legs=False, motor=True)
    car.add(box(-L / 2, L / 2, -d.RL_OUT - 6, d.RL_OUT + 6, -75, d.RL_BODY_BOTTOM), "plate", C["alu_dark"])
    for k, (bx_, by_) in enumerate([(sx, sy) for sx in (-d.SH_RAIL_X, d.SH_RAIL_X) for sy in (-50, 50)]):
        car.add(box(bx_ - 16, bx_ + 16, by_ - 22, by_ + 22, -90, -75), f"bearing_{k}", C["steel"])

    base = Part("shuttle_base")                                  # 원점: 이동 범위 가운데의 패스 라인
    span = 2 * (d.RL_OUT + 6) + d.SH_TRAVEL + 40
    for k, gx in enumerate((-d.SH_RAIL_X, d.SH_RAIL_X)):
        base.add(box(gx - 10, gx + 10, -span / 2, span / 2, -105, -90), f"guide_{k}", C["steel"])
    base.add(box(-L / 2 + 10, L / 2 - 10, -span / 2, span / 2, -125, -105), "frame", C["alu"])
    for k, (lx, ly) in enumerate([(sx, sy) for sx in (-L / 2 + 30, L / 2 - 30) for sy in (-span / 2 + 25, span / 2 - 25)]):
        base.add(box(lx - 20, lx + 20, ly - 20, ly + 20, -d.PASS_LINE_H + 12, -125), f"leg_{k}", C["alu_dark"])
        base.add(cyl(50, -d.PASS_LINE_H, -d.PASS_LINE_H + 12, lx, ly), f"foot_{k}", C["belt"])
    base.add(box(-L / 2 - 30, -L / 2 + 10, -span / 2 + 20, -span / 2 + 80, -125, -90), "drive", C["frame_blue"])   # 상류 쪽 (절단 레인 다리를 피한다)
    return car, base, {"carriage_length": L, "travel": d.SH_TRAVEL, "base_span": span,
                       "carriage_y_at_ends": [-d.SH_TRAVEL / 2, d.SH_TRAVEL / 2]}


# ============================================================
# 7. 커팅 박스 (안은 비어 있다)
# ============================================================
def make_cutting_box():
    p = Part("cutting_box")                                      # 원점: 박스 한가운데의 패스 라인
    X, Y, H = d.CB_SIZE
    t, floor = d.CB_WALL, -d.PASS_LINE_H
    ow, oh, oz = d.CB_OPENING
    for side, s in (("L", 1), ("R", -1)):
        y0, y1 = (Y / 2 - t, Y / 2) if s > 0 else (-Y / 2, -Y / 2 + t)
        wall = box(-X / 2, X / 2, y0, y1, floor, H)
        if s > 0:                                                # 앞면(+y, 로봇 쪽) 창
            wall = wall.cut(box(-100, 100, y0 - 1, y1 + 1, 60, 220))
        p.add(wall, f"side_{side}", C["panel_gray"])
    for end, ex in (("in", -X / 2), ("out", X / 2 - t)):
        wall = box(ex, ex + t, -Y / 2 + t, Y / 2 - t, floor, H)
        wall = wall.cut(box(ex - 1, ex + t + 1, -ow / 2, ow / 2, oz, oz + oh))
        p.add(wall, f"end_{end}", C["panel_gray"])
    p.add(box(-X / 2, X / 2, -Y / 2, Y / 2, H, H + t), "roof", C["panel_gray"])
    p.add(box(-102, 102, Y / 2 - 1.5, Y / 2 + 1, 58, 222), "window", C["window"])
    p.add(box(-X / 2 - 2, X / 2 + 2, -Y / 2 - 2, Y / 2 + 2, floor, floor + 80), "plinth", C["alu_dark"])
    p.add(cyl(70, H + t, H + t + 70, -X / 2 + 70, 0), "exhaust", C["alu"])
    lx, ly = X / 2 - 40, Y / 2 - 40
    p.add(cyl(10, H + t, H + t + 60, lx, ly), "lamp_pole", C["alu_dark"])
    for k, (nm, col) in enumerate((("lamp_green", C["green"]), ("lamp_amber", C["amber"]), ("lamp_red", C["red"]))):
        z0 = H + t + 60 + k * 26
        p.add(cyl(30, z0, z0 + 25, lx, ly), nm, col)
    p.add(box(X / 2 - 90, X / 2 - 20, Y / 2, Y / 2 + 30, 0, 120), "control_panel", C["frame_blue"])
    return p, {"size": [X, Y, H], "opening": {"width": ow, "height": oh, "bottom_z": oz}}


# ============================================================
# 8. 장식: 매거진 로더, 작업대
# ============================================================
def make_magazine_loader():
    p = Part("magazine_loader")                                  # 원점: 매거진 출구 면 한가운데의 패스 라인 (+x 로 패널이 나간다)
    mg = d.MAGAZINE
    floor = -d.PASS_LINE_H
    pitch, n, k0 = mg["slot_pitch"], mg["slots"], mg["pass_slot"]
    z_bot, z_top = -k0 * pitch - 10, (n - k0) * pitch + 10
    inner = d.PN_SIZE[1] / 2 + 1.5
    depth = d.PN_SIZE[0] + 50                                    # 매거진 안쪽 깊이 (x)
    x0 = -depth - 5
    p.add(box(-280, 20, -140, 140, floor, z_bot - 120), "cabinet", C["panel_gray"])
    p.add(box(-280, 20, -140, 140, floor, floor + 60), "plinth", C["alu_dark"])
    p.add(box(x0 - 5, 0, -inner - 15, inner + 15, z_bot - 15, z_bot), "platform", C["alu_dark"])
    for side, s in (("L", 1), ("R", -1)):
        y0, y1 = (inner, inner + 6) if s > 0 else (-inner - 6, -inner)
        wall = box(x0, -5, y0, y1, z_bot, z_top)
        p.add(wall, f"magazine_wall_{side}", C["frame_blue"])
        ribs = None
        for i in range(n):
            z = (i - k0) * pitch
            r0, r1 = (inner - 2, inner) if s > 0 else (-inner, -inner + 2)
            rib = box(x0, -5, r0, r1, z - 2, z)
            ribs = rib if ribs is None else ribs.union(rib)
        p.add(ribs, f"magazine_ribs_{side}", C["frame_blue"])
    p.add(box(x0, -5, -inner - 6, inner + 6, z_top, z_top + 6), "magazine_top", C["frame_blue"])
    p.add(box(x0 - 6, x0, -inner - 6, inner + 6, z_bot, z_top), "magazine_back", C["frame_blue"])
    for i in mg["filled"]:
        z = (i - k0) * pitch
        p.add(box(x0 + 20, x0 + 20 + d.PN_SIZE[0], -d.PN_SIZE[1] / 2, d.PN_SIZE[1] / 2, z, z + d.PICO_T),
              f"stored_panel_{i}", C["pcb_green"])
    for k, py in enumerate((-inner - 40, inner + 20)):
        p.add(box(-275, -255, py, py + 20, z_bot - 120, z_top + 120), f"elevator_post_{k}", C["alu"])
    p.add(box(-275, -255, -inner - 40, inner + 40, z_top + 100, z_top + 120), "elevator_beam", C["alu"])
    p.add(box(-250, x0 - 6, -15, 15, 2, 22), "pusher_cylinder", C["alu_dark"])
    p.add(box(-130, 20, 140, 160, z_bot - 300, z_bot - 140), "operator_panel", C["frame_blue"])
    return p, {"pass_slot": k0, "slot_pitch": pitch, "slots": n}


def make_table(name):
    x, y, h = d.TABLES[name]
    p = Part(name)                                               # 원점: 윗면 한가운데
    p.add(box(-x / 2, x / 2, -y / 2, y / 2, -30, 0), "top", C["table_top"])
    for k, (lx, ly) in enumerate([(sx * (x / 2 - 40), sy * (y / 2 - 40)) for sx in (-1, 1) for sy in (-1, 1)]):
        p.add(box(lx - 25, lx + 25, ly - 25, ly + 25, -h + 15, -30), f"leg_{k}", C["alu_dark"])
        p.add(cyl(45, -h, -h + 15, lx, ly), f"foot_{k}", C["belt"])
    if d.TABLE_STRETCHER:                                        # v5 에서는 없다
        p.add(box(-x / 2 + 40, x / 2 - 40, -12, 12, -h + 150, -h + 180), "stretcher", C["alu_dark"])
    return p, {"size": [x, y], "top_height": h}


def make_amr_tray_block():
    """AMR 위 트레이 블록 (포켓 8). 사람이 Fusion 으로 만든 형상을 그대로 쓴다 (edited/amr_tray.step, cad/extract_v5_parts.py 가 떼어 낸다)
    원점: 블록 바닥 한가운데 (= AMR 리프트 윗면)"""
    import smt_layout as lay

    shape = edited_shape("amr_tray")
    p = Part("amr_tray")
    if shape is None:
        raise SystemExit("assets/SMT_asset/edited/amr_tray.step 이 없습니다: 먼저 extract_v5_parts.py 를 실행하세요")
    bb = shape.BoundingBox()
    assert all(abs(a - b) < 0.01 for a, b in zip((bb.xlen, bb.ylen, bb.zlen), d.AMR_BLOCK_SIZE_2ROW)), (bb.xlen, bb.ylen, bb.zlen)
    floor = d.AMR_POCKET_FLOOR_DZ                                 # 블록 바닥에서 포켓 바닥까지 (162)
    # v4 (2026-12-03): 두 줄 블록에서 로봇 쪽 줄 (y +120) 만 남긴다 (280 x 980, STEP 12-03 AMR_tray). 원점 = 남긴 줄 가운데의 바닥
    ry, hw = d.AMR_BLOCK_ROW_DY, d.AMR_BLOCK_SIZE[1] / 2
    keep = cq.Workplane("XY").box(d.AMR_BLOCK_SIZE[0] + 2.0, 2 * hw, d.AMR_BLOCK_SIZE[2] + 2.0, centered=(True, True, False)).translate((0, ry, -1.0)).val()
    shape = shape.intersect(keep).translate(cq.Vector(0, -ry, 0)).clean()
    bb = shape.BoundingBox()
    assert all(abs(a - b) < 0.01 for a, b in zip((bb.xlen, bb.ylen, bb.zlen), d.AMR_BLOCK_SIZE)), (bb.xlen, bb.ylen, bb.zlen)
    p.add(shape, "block", (0.72, 0.70, 0.62))
    slots = {}
    for c, dx in enumerate(lay.AMR_COLS):
        slots[f"c{c}"] = {"xy": [dx, 0.0], "pocket_floor_z": floor, "mount_top_z": floor + d.AMR_TRAY_MOUNT[2]}
    amrs = {n: {"lift_center": list(a["center"]), "yaw_deg": a["yaw"], "block_center": list(lay.amr_block(n)), "block_z": a["block_z"],
                "tray_asset": a["kind"], "kind": lay.AMR_KIND_NAME[a["kind"]], "zone": a["zone"],
                "slots": [s for s, r, *_ in lay.amr_slots() if lay.AMR_NAMES[r] == n]} for n, a in lay.AMRS.items()}
    return p, {"origin": "남긴 줄 가운데의 블록 바닥 (= 리프트 윗면에 얹힌 자리). 블록 긴 축 = +x = AMR 앞", "size": list(d.AMR_BLOCK_SIZE),
               "cols_dx": list(lay.AMR_COLS), "cols": slots, "amrs": amrs,
               "slot_names": "r{n}c{열}: n = AMR 번호 - 1 (r0 = AMR 1 수리, r1 = AMR 2 완제품)",
               "mount": {"asset": "amr_tray_mount", "size": list(d.AMR_TRAY_MOUNT)}, "present_tol": d.AMR_TRAY_PRESENT_TOL,
               "edited": True}


def make_conveyor_ok():
    """정상 PCB 컨베이어 (STEP 12-03 의 이름 없는 COMPOUND 에서 잰 값). 원점: 바닥, 벨트 가운데 (x, y)
    벨트 1155 x 227 (윗면 918.5), 양옆 레일 (x 1506 ~ 2514), 다리 4 + 발 4. STEP 벨트는 x 1319.7 부터라 절단 레인 끝과 40 mm 겹쳐 1360 부터로 줄였다"""
    import smt_layout as lay
    cv = lay.CONVEYOR
    cx, cy = (cv["x"][0] + cv["x"][1]) / 2, (cv["y"][0] + cv["y"][1]) / 2
    p = Part("conveyor_ok")

    def b(x0, x1, y0, y1, z0, z1, name, col):
        p.add(box(x0 - cx, x1 - cx, y0 - cy, y1 - cy, z0, z1), name, col)
    top = cv["top"]                                               # 4 차: 벨트 높이를 바꿀 수 있게 (레일 / 다리를 벨트 윗면 기준으로)
    b(cv["x"][0], cv["x"][1], cv["y"][0], cv["y"][1], top - 20.0, top, "belt", C["belt"])
    b(1506.0, 2514.0, -401.5, -376.0, top - 30.0, top + 15.0, "rail_R", C["alu"])
    b(1506.0, 2514.0, -159.0, -133.5, top - 30.0, top + 15.0, "rail_L", C["alu"])
    for k, (lx, ly) in enumerate(((1540.0, -381.5), (1540.0, -153.5), (2494.0, -153.5), (2494.0, -381.5))):
        b(lx - 20, lx + 20, ly - 20, ly + 20, 12.0, top - 30.0, f"leg_{k}", C["alu_dark"])
        b(lx - 25, lx + 25, ly - 25, ly + 25, 0.0, 12.0, f"foot_{k}", C["belt"])
    return p, {"origin": "바닥, 벨트 가운데", "belt_top_z": cv["top"], "belt_x": list(cv["x"]), "belt_y": list(cv["y"]), "flow": "+x"}


def make_tray_lane():
    """테이블 위 빈 트레이 공급 / 승강 레인 (8, 9 번. STEP 12-03 COMPOUND 의 판, 폭 227 = 컨베이어 벨트와 같다). 원점: 바닥, 판 가운데 (x, y). 움직임은 나중 배치
    STEP 의 판은 z 958.5 ~ 978.5 로 테이블 윗판(940 ~ 970)에 11.5 mm 묻혀 있어 테이블 위(970 ~ 990)로 올렸다.
    STEP 의 기둥 둘 (x 3068.4, y -71.5 / 248.5) 은 테이블 다리 자리와 같아 테이블 다리로 본다 (넣지 않는다)"""
    import smt_layout as lay
    tl = lay.TRAY_LANE
    cx, cy = (tl["x"][0] + tl["x"][1]) / 2, (tl["y"][0] + tl["y"][1]) / 2
    p = Part("tray_lane")
    p.add(box(tl["x"][0] - cx, tl["x"][1] - cx, tl["y"][0] - cy, tl["y"][1] - cy, *tl["z"]), "deck", C["frame_blue"])
    return p, {"origin": "바닥, 판 가운데", "deck_z": list(tl["z"])}


def make_scara_pedestal():
    """스카라 A 받침대 (STEP 12-03 robot_a: 200 x 200, 높이 790, 발판 260). 원점: 바닥 한가운데. 팔은 다른 PC"""
    import smt_layout as lay
    w, h = lay.SCARA_PEDESTAL
    p = Part("scara_pedestal")
    p.add(box(-w / 2, w / 2, -w / 2, w / 2, 15, h), "pedestal", C["alu_dark"])
    f = lay.PEDESTAL_FOOT / 2
    p.add(box(-f, f, -f, f, 0, 15), "pedestal_foot", C["alu_dark"])
    p.add(box(-w / 2 + 10, w / 2 - 10, -w / 2 + 10, w / 2 - 10, h - 1, h), "mount_plate_mark", (0.49, 0.34, 0.76))
    return p, {"origin": "바닥 한가운데", "top_z": h, "note": "스카라 A 자리 (팔 없음)"}


def make_scara_mount():
    """스카라 B 자리 표시 (테이블 위 얇은 판). 원점: 판 바닥 한가운데 (= 테이블 윗면)"""
    p = Part("scara_mount")
    p.add(box(-75, 75, -75, 75, 0, 1), "plate", (0.49, 0.34, 0.76))   # 4 차: 6 -> 1 mm (스카라 B 손끝 높이 범위)
    return p, {"origin": "판 바닥 한가운데", "note": "스카라 B 자리 (팔 없음)"}


def make_amr_tray_mount():
    """포켓 바닥에 놓는 거치판 (상자). 원점: 윗면 한가운데 = 트레이 바닥"""
    x, y, t = d.AMR_TRAY_MOUNT
    p = Part("amr_tray_mount")
    p.add(box(-x / 2, x / 2, -y / 2, y / 2, -t, 0), "plate", (0.479, 0.509, 0.552))
    return p, {"origin": "윗면 한가운데 (= 트레이 바닥)", "size": [x, y, t]}


# ============================================================
# 9. 확인용 조립품 (Pico STEP 을 읽어 얹는다)
# ============================================================
_pico_cache = {}


def pico_part(step_name):
    if step_name not in _pico_cache:
        path = next(PICO_STEP_DIR.rglob(f"{step_name}.step"))
        pr = Part(step_name)
        pr.add(cq.importers.importStep(str(path)), "board", C["pcb_green"])
        _pico_cache[step_name] = pr
    return _pico_cache[step_name]


def make_panel_preview(panel, header):
    p = Part("panel_demo_preview")
    p.add_part(panel, "panel", cq.Location())
    for r in range(d.PN_ROWS):
        for c in range(d.PN_COLS):
            u = d.pn_unit_index(r, c)
            x, y = d.pn_unit_center(r, c)
            loc = cq.Location(cq.Vector(x - d.PICO_ORIGIN[0], y - d.PICO_ORIGIN[1], 0))
            p.add_part(pico_part(d.DEMO_UNITS[u]), f"unit_{u}", loc)
            p.add_part(header, f"header_{u}", loc)
    return p


def make_tripler_preview(tripler, header):
    p = Part("tripler_assembly_preview")
    p.add_part(tripler, "tripler", cq.Location())
    for s in range(d.TR_SLOT_COUNT):
        loc = cq.Location(cq.Vector(d.tr_slot_x(s) - d.PICO_ORIGIN[0], -d.PICO_ORIGIN[1], d.TR_SEAT_PICO_TOP_Z))
        p.add_part(pico_part("PicoW_normal"), f"pico_{s}", loc)
        p.add_part(header, f"header_{s}", loc)
    return p


def part_bbox(part):
    shapes = []
    for _, shape, _, l in part.items:
        objs = shape.vals() if isinstance(shape, cq.Workplane) else [shape]
        shapes += [o.moved(l) for o in objs if isinstance(o, cq.Shape)]
    return cq.Compound.makeCompound(shapes).BoundingBox()


def make_gallery(parts):
    """에셋을 바닥(z = 0)에 줄지어 놓은 확인용 조립품. 큰 설비는 앞줄, 작은 부품은 뒷줄.
    각 에셋은 자기 STEP 이름 그대로 들어가므로 CAD 프로그램의 트리에서 찾을 수 있다"""
    g = Part("all_assets_gallery")
    big = [p for p in parts if part_bbox(p).zlen > 300]
    small = [p for p in parts if p not in big]
    y = 0.0
    for row, gap in ((big, 150.0), (small, 60.0)):
        x, depth = 0.0, 0.0
        for p in row:
            bb = part_bbox(p)
            g.add_part(p, p.name, loc(x - bb.xmin, y - bb.ymin, -bb.zmin))
            x += bb.xlen + gap
            depth = max(depth, bb.ylen)
        y += depth + 250.0
    return g


def loc(x, y, z):
    return cq.Location(cq.Vector(x, y, z))


def placed(x, y, z, yaw=0.0):
    return cq.Location(cq.Vector(x, y, z), cq.Vector(0, 0, 1), yaw)


def make_layout(assets, frames, panel_demo, tripler):
    """smt_layout.py 의 배치대로 에셋을 놓은 셀 전체 (환경 STEP). 로봇 / AMR 은 자리 표시"""
    import smt_layout as lay

    pool = {**assets, "robot_placeholder": make_robot_placeholder(), "amr_placeholder": make_amr_placeholder(),
            "panel_demo": panel_demo, "tripler": tripler}
    g = Part("smt_cell_layout")
    where = {}
    for key, (asset, x, y, z, yaw) in lay.PLACEMENTS.items():
        g.add_part(pool[asset], key, placed(x, y, z, yaw))
        where[key] = {"asset": asset, "xyz": [x, y, z], "yaw_deg": yaw}
    for key, spec in lay.DEMO_OBJECTS.items():
        if spec[0] == "panel_demo":
            _, x, y, z, yaw = spec
            g.add_part(pool["panel_demo"], key, placed(x, y, z, yaw))
        else:
            asset, tray_key, pocket = spec
            _, tx, ty, tz, tyaw = lay.PLACEMENTS[tray_key]
            seat = frames[lay.PLACEMENTS[tray_key][0]]["tripler_seats"][pocket]
            g.add_part(pool[asset], key, placed(tx, ty, tz, tyaw) * loc(*seat))
    info = {"units": "mm, 셀 좌표 (원점 = 매거진 출구 면 한가운데의 바닥)", "cell_origin_world_m": list(lay.CELL_ORIGIN_WORLD),
            "pass_line_height": lay.PL, "placements": where,
            "panel_spawn": list(lay.PANEL_SPAWN),               # 패널이 생기는 자리 (한가운데 윗면). 매거진은 장식
            "aoi_stop": [lay.X_AOI, lay.Y_AOI], "pick_stop": [lay.X_PICK, lay.Y_CUT],   # 패널 한가운데가 서는 곳
            "lanes_y": {"aoi": lay.Y_AOI, "cut": lay.Y_CUT},
            "robots": {"B": {"xy": list(lay.ROBOT_B), "tool": "rg2_pico_gripper", "tool_length": lay.TOOL_LEN["B"]},
                       "pedestal_height": lay.PEDESTAL_H,
                       "scara_A": {"xy": list(lay.SCARA_A), "pedestal": list(lay.SCARA_PEDESTAL), "note": "자리만 (다른 PC)"},
                       "scara_B": {"xy": list(lay.SCARA_B), "base_z": lay.TABLE_H, "note": "자리만 (다른 PC)"}},
            "amrs": {n: {"lift_center": list(a["center"]), "yaw_deg": a["yaw"], "block_center": list(lay.amr_block(n)), "block_z": a["block_z"],
                         "kind": lay.AMR_KIND_NAME[a["kind"]], "zone": a["zone"]} for n, a in lay.AMRS.items()},
            "amr_slots": {s: {"amr": lay.AMR_NAMES[r], "kind": lay.AMR_KIND_NAME[k], "xy": [x, y], "tray": f"{k}_{s}", "mount": f"amr_tray_mount_{s}"}
                          for s, r, _, k, x, y in lay.amr_slots()},
            "conveyor": lay.CONVEYOR, "table": {"center": list(lay.TABLE_CENTER), "top_z": lay.TABLE_H}, "tray_lane": lay.TRAY_LANE,
            "disposition_of_label": {str(k): v for k, v in d.DISPOSITION_OF_LABEL.items()},
            "demo_units": {str(i): {"board": d.DEMO_UNITS[i], "label": d.demo_unit_label(i),
                                    "disposition": d.DISPOSITION_OF_LABEL[d.demo_unit_label(i)]} for i in sorted(d.DEMO_UNITS)}}
    return g, info


def make_amr_tray_preview(tripler, header):
    """AMR 거치대 + 완제품 트레이 + 완성 조립체 4 개 (확인용)"""
    p = Part("amr_tray_preview")
    fix, finfo = make_amr_tray_fixture()
    tray, tinfo = make_product_tray()
    tz = finfo["tray_origin"][2]
    p.add_part(fix, "fixture", cq.Location())
    p.add_part(tray, "product_tray", loc(0, 0, tz))
    asm = make_tripler_preview(tripler, header)
    for k, seat in enumerate(tinfo["tripler_seats"].values()):
        p.add_part(asm, f"assembly_{k}", loc(seat[0], seat[1], seat[2] + tz))
    return p


def save_mesh(part, name, tol=0.15):
    PREVIEW.mkdir(parents=True, exist_ok=True)
    meshes = part.mesh(tol)
    np.savez_compressed(PREVIEW / f"{name}.npz",
                        **{f"v{i}": v for i, (v, _, _) in enumerate(meshes)},
                        **{f"t{i}": t for i, (_, t, _) in enumerate(meshes)},
                        colors=np.array([c for _, _, c in meshes]))


# ============================================================
# 10. 전부 만들기
# ============================================================
def main(filters):
    def wanted(name):
        return not filters or any(f in name for f in filters)

    frames = {"units": "mm", "note": "각 STEP 의 원점 기준 좌표. 설명은 cad/smt_dims.py",
              "pass_line_height": d.PASS_LINE_H}
    made, parts = [], []

    def done(part, info=None, key=None, mesh=True):
        path = part.save()
        made.append(path.name)
        parts.append(part)
        if info is not None:
            frames[key or part.name] = info
        if mesh:
            save_mesh(part, part.name)
        log(f"{path.name}")

    header = make_picow_header()
    if wanted("picow_header"):
        done(header, {"seat": "Pico STEP 좌표 그대로 (Pico 와 같은 원점에 겹친다)",
                      "pin_tip_z": d.PICO_BOTTOM_WITH_HEADER, "spacer_bottom_z": -d.PICO_T - d.MH_SPACER_H})
    tripler = make_tripler()
    if wanted("tripler"):
        done(tripler, {
            "origin": "가운데 슬롯 중심, 보드 윗면",
            "slots": {f"slot_{s}": {"pico_origin": list(d.tr_slot_pico_origin(s)), "yaw_deg": 0.0,
                                    "approach_pico_origin": [d.tr_slot_x(s), 0.0, d.TR_APPROACH_Z]}
                      for s in range(d.TR_SLOT_COUNT)},
            "insert_depth": d.TR_INSERT_DEPTH, "tolerance": {"xy": d.TR_TOL_XY, "yaw_deg": d.TR_TOL_YAW,
                                                             "seat_z": d.TR_TOL_SEAT_Z},
            "holes": d.tr_holes(), "locate_holes": list(d.TR_LOCATE_HOLES),
            "board_x": list(d.TR_X), "board_y": list(d.TR_Y), "thickness": d.TR_T,
        })
    panel = make_panel()
    if wanted("panel"):
        done(panel, {
            "origin": "패널 한가운데, 윗면", "size": list(d.PN_SIZE), "thickness": d.PICO_T,
            "units": {str(d.pn_unit_index(r, c)): {"row": r, "col": c,
                                                   "pico_origin": [*d.pn_unit_center(r, c), -d.PICO_T / 2],
                                                   "demo_board": d.DEMO_UNITS[d.pn_unit_index(r, c)]}
                      for r in range(d.PN_ROWS) for c in range(d.PN_COLS)},
            "tabs_in_cut_order": [{"name": n, "unit": u, "xy": [x, y]} for n, u, x, y in d.pn_tabs()],
            "fiducials": d.PN_FIDUCIALS, "tooling_holes": d.PN_TOOLING, "frame_pick": d.PN_FRAME_PICK,
        }, key="panel")
    if wanted("depanel") or wanted("nest"):
        done(make_depanel_nest(), {"origin": "지그 윗면 한가운데 = 올라온 상태에서 패널 아랫면 (패널 원점과 xy 같음)",
                                   "size": list(d.NJ_SIZE)})
    if wanted("lift"):
        done(make_lift_cylinder(), {"origin": "윗 플랜지 윗면 (지지 지그 아랫면이 붙는다)"})
    if wanted("clamp"):
        done(make_clamp_jaw(), {"origin": "패널 x 끝면에 닿는 면 가운데, 패널 쪽 = +x. 팝업형 (올라온 상태)",
                                "moving": ["jaw", "pad", "rod"], "drop": d.CLAMP_DROP})
    if wanted("hood"):
        part, info = make_aoi_hood()
        done(part, info)
        part, info = make_assembly_hood()
        done(part, info)
    if wanted("stopper"):
        done(make_stopper(), {"origin": "핀 축의 패스 라인. 핀(rod) 은 올라온 상태", "rod_top_z": d.STOPPER[1] - 11})
    for name in d.PICO_TRAYS:
        if wanted(name):
            part, info = make_pico_tray(name)
            done(part, {"origin": "윗면 한가운데", **info})
    for name in d.TRIPLER_TRAYS:
        if wanted(name):
            part, info = make_tripler_tray(name)
            done(part, {"origin": "윗면 한가운데. 자리 = 놓인 Tripler 의 원점", **info})
    # v5: 완제품 트레이는 TRIPLER_TRAYS 의 2 포켓 형상이다 (위에서 만든다). 예전 4 포켓 ESD 트레이(make_product_tray),
    #      AMR 거치대(make_amr_tray_fixture), 조립 지그(make_tripler_jig) 는 쓰지 않는다 (함수는 참고용으로 남겨 둔다)
    if wanted("amr_tray"):
        part, info = make_amr_tray_block()
        done(part, info)
        part, info = make_amr_tray_mount()
        done(part, info)
    if wanted("scrap"):
        done(make_scrap_bin(), {"origin": "바닥 한가운데", "size": list(d.SCRAP_BIN)})
    for name, length in d.RL_MODULES.items():
        if wanted(name) or wanted("rail"):
            part, info = make_rail_module(name, length)
            done(part, {"origin": "모듈 한가운데의 패스 라인", "belts": ["belt_L", "belt_R"], **info})
    if wanted("shuttle") and "--shuttle" in sys.argv:            # v4: 셔틀 없음 (일자 라인). 함수는 참고용으로 남긴다
        car, base, info = make_shuttle()
        done(car, {"origin": "캐리어 한가운데의 패스 라인", "belts": ["belt_L", "belt_R"]})
        done(base, {"origin": "이동 범위 가운데의 패스 라인", **info})
    if wanted("cutting"):
        part, info = make_cutting_box()
        done(part, {"origin": "박스 한가운데의 패스 라인", "lamps": ["lamp_green", "lamp_amber", "lamp_red"], **info})
    if wanted("magazine"):
        part, info = make_magazine_loader()
        done(part, {"origin": "매거진 출구 면 한가운데의 패스 라인", **info})
    for name in d.TABLES:
        if wanted(name) or wanted("table"):
            part, info = make_table(name)
            done(part, {"origin": "윗면 한가운데", **info})

    for key, fn in (("conveyor", make_conveyor_ok), ("tray_lane", make_tray_lane), ("scara", make_scara_pedestal), ("scara", make_scara_mount)):
        if wanted(key):
            part, info = fn()
            done(part, info)

    panel_demo = None
    if wanted("preview"):
        panel_demo = make_panel_preview(panel, header)
    if wanted("preview"):
        for prev in (make_tripler_preview(tripler, header), panel_demo):
            path = prev.save(PREVIEW)
            save_mesh(prev, prev.name, tol=0.2)
            log(f"preview/{path.name}")

    if not filters:                                              # 에셋 전부를 바닥에 늘어놓은 STEP 하나 (CAD 프로그램에서 한 번에 보기)
        path = make_gallery(parts).save(PREVIEW)
        log(f"preview/{path.name}")

    if not filters:                                              # 셀 배치대로 놓은 환경 STEP (smt_layout.py). 전부 만들 때만
        layout, info = make_layout({p.name: p for p in parts}, frames, panel_demo, tripler)
        path = layout.save()
        save_mesh(layout, layout.name, tol=1.0)
        frames["layout"] = info
        log(f"{path.name}")

    if not filters:                                            # 전부 만들 때만 좌표 파일을 새로 쓴다
        (OUT / "smt_frames.json").write_text(json.dumps(frames, ensure_ascii=False, indent=1))
        log(f"smt_frames.json ({len(frames)} 항목)")
    log(f"STEP {len(made)} 개 -> {OUT}")


if __name__ == "__main__":
    main([a for a in sys.argv[1:] if not a.startswith("-")])
