"""[미니 SMT 셀] 에셋마다 충돌 상자 (mm, 에셋 원점 기준). build_smt_assets.py 가 이 값으로 씬용 USD 에 상자를 넣는다

충돌은 메시가 아니라 상자로 넣는다: 얇은 판에 메시 충돌을 쓰면 튀거나 뚫린다 (기존 셀에서 확인).
치수는 cad/smt_dims.py 한 곳에서 읽는다 -> 치수를 고치면 STEP 과 충돌 상자가 같이 바뀐다.
Isaac 없이도 import 된다 (보통 python3 로 값만 확인할 수 있다):  python3 smt_collision.py

    boxes(asset) -> [(이름, 묶음, (x0, x1, y0, y1, z0, z1)), ...]
    묶음: "body"            에셋 몸통에 붙는 충돌 (에셋 하나 = 강체 하나)
          "belt_L" / "belt_R"  레일 벨트. 따로 떼어 표면 속도를 주는 강체가 된다
          "solid" / "frame"  패널 전용: 이송 중에는 판 한 장(solid), 유닛을 떼어 낸 뒤에는 프레임 띠(frame)
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "cad"))
import gripper_cfg as g  # noqa: E402
import smt_dims as d  # noqa: E402

# 헤더(스페이서, 핀)에는 충돌을 넣지 않는다: 보드는 얇은 판 상자 하나로만 닿는다 (트레이 턱, 지지 지그 윗면 위에 앉는다)
#   -> 지지 지그의 헤더 홈, 트레이의 헤더 홈은 충돌에서 뺄 필요가 없어 상자 수가 줄고 안정적이다
HEADER_COLLISION = False


def _box(name, group, x0, x1, y0, y1, z0, z1):
    assert x1 > x0 and y1 > y0 and z1 > z0, (name, x0, x1, y0, y1, z0, z1)
    return (name, group, (float(x0), float(x1), float(y0), float(y1), float(z0), float(z1)))


def _rails(length):
    """에지 레일 한 쌍 (원점 = 모듈 한가운데의 패스 라인). 벨트 2 줄 + 가이드 2 줄"""
    hx, out = length / 2, []
    for side, s in (("L", 1), ("R", -1)):
        b0, b1 = sorted((s * d.RL_BELT_IN, s * d.RL_GUIDE_IN))
        out.append(_box(f"belt_{side}", f"belt_{side}", -hx, hx, b0, b1, -d.RL_BELT_T, 0.0))      # 벨트 윗면 = 패스 라인
        g0, g1 = sorted((s * d.RL_GUIDE_IN, s * d.RL_OUT))
        out.append(_box(f"guide_{side}", "body", -hx, hx, g0, g1, d.RL_BODY_BOTTOM, d.RL_GUIDE_H))  # 패널이 옆으로 못 나가게
    return out


def _pico_tray(name):
    """6 포켓 트레이: 바닥(턱 높이까지) + 둘레 / 포켓 사이 벽. 핑거 홈 구간의 벽은 뺀다 (로봇 B 의 핑거가 들어가는 자리)"""
    cols, rows, px, py, T, _ = d.PICO_TRAYS[name]
    W, H = cols * px + 2 * d.TRAY_MARGIN, rows * py + 2 * d.TRAY_MARGIN
    ledge = -d.NEST_LEDGE
    out = [_box("floor", "body", -W / 2, W / 2, -H / 2, H / 2, -T, ledge)]
    xs = [(c - (cols - 1) / 2) * px for c in range(cols)]
    ys = [(r - (rows - 1) / 2) * py for r in range(rows)]
    half_w = g.POCKET_HALF_W
    spans = [(oy - d.PICO_L / 2 - d.NEST_CLEAR, oy + d.PICO_L / 2 + d.PICO_USB_OVERHANG + d.NEST_CLEAR) for oy in ys]
    # y 방향 띠 (포켓 줄 사이, 양 끝): 가로로 통째
    edges = [-H / 2] + [v for sp in spans for v in sp] + [H / 2]
    for k in range(0, len(edges), 2):
        out.append(_box(f"wall_y{k // 2}", "body", -W / 2, W / 2, edges[k], edges[k + 1], ledge, 0.0))
    # 포켓 줄마다 x 방향 벽. 포켓에 맞닿은 쪽은 홈(NOTCH_WIDTH)만큼 파여 있다 -> 홈 구간(포켓 가운데 ± NOTCH_LENGTH / 2)에서는 그만큼 얇다
    walls = [(-W / 2, xs[0] - half_w, False, True)]
    walls += [(xs[i] + half_w, xs[i + 1] - half_w, True, True) for i in range(cols - 1)]
    walls += [(xs[-1] + half_w, W / 2, True, False)]
    for r, (oy, (y0, y1)) in enumerate(zip(ys, spans)):
        n0, n1 = oy - g.NOTCH_LENGTH / 2, oy + g.NOTCH_LENGTH / 2
        for k, (x0, x1, cut_left, cut_right) in enumerate(walls):
            for part, (a, b) in (("a", (y0, n0)), ("b", (n1, y1))):                 # 홈 밖: 벽 전체
                out.append(_box(f"wall_x{k}_r{r}{part}", "body", x0, x1, a, b, ledge, 0.0))
            m0 = x0 + (g.NOTCH_WIDTH if cut_left else 0.0)                          # 홈 구간: 파인 만큼 뺀 나머지
            m1 = x1 - (g.NOTCH_WIDTH if cut_right else 0.0)
            if m1 - m0 > 0.5:
                out.append(_box(f"wall_x{k}_r{r}n", "body", m0, m1, n0, n1, ledge, 0.0))
    return out


def _tripler_tray(name):
    """2 포켓 트레이 (네스트 트레이, 완제품 트레이): 바닥 + 둘레 / 포켓 사이 벽. 위치 결정 핀에는 충돌이 없다"""
    n, pitch, depth, T, _ = d.TRIPLER_TRAYS[name]
    cl, m = d.TR_POCKET_CLEAR, d.TRAY_MARGIN
    bx = (d.TR_X[0] + d.TR_X[1]) / 2
    W = d.TR_X[1] - d.TR_X[0] + 2 * (cl + m)
    H = (n - 1) * pitch + d.TR_Y[1] - d.TR_Y[0] + 2 * (cl + m)
    px0, px1 = -bx + d.TR_X[0] - cl, -bx + d.TR_X[1] + cl
    out = [_box("floor", "body", -W / 2, W / 2, -H / 2, H / 2, -T, -depth),
           _box("wall_x0", "body", -W / 2, px0, -H / 2, H / 2, -depth, 0.0),
           _box("wall_x1", "body", px1, W / 2, -H / 2, H / 2, -depth, 0.0)]
    ys = [(i - (n - 1) / 2) * pitch for i in range(n)]
    edges = [-H / 2] + [v for oy in ys for v in (oy + d.TR_Y[0] - cl, oy + d.TR_Y[1] + cl)] + [H / 2]
    for k in range(0, len(edges), 2):
        out.append(_box(f"wall_y{k // 2}", "body", px0, px1, edges[k], edges[k + 1], -depth, 0.0))
    return out


def _table(name):
    x, y, h = d.TABLES[name]
    out = [_box("top", "body", -x / 2, x / 2, -y / 2, y / 2, -30.0, 0.0)]
    for k, (lx, ly) in enumerate([(sx * (x / 2 - 40), sy * (y / 2 - 40)) for sx in (-1, 1) for sy in (-1, 1)]):
        out.append(_box(f"leg_{k}", "body", lx - 25, lx + 25, ly - 25, ly + 25, -h, -30.0))
    return out


def _open_box(x, y, h, t, z0=0.0, floor=True, prefix=""):
    """위가 열린 상자 (원점 = 바닥 한가운데)"""
    out = [_box(prefix + "floor", "body", -x / 2, x / 2, -y / 2, y / 2, z0, z0 + t)] if floor else []
    out += [_box(prefix + "wall_x0", "body", -x / 2, -x / 2 + t, -y / 2, y / 2, z0 + t, z0 + h),
            _box(prefix + "wall_x1", "body", x / 2 - t, x / 2, -y / 2, y / 2, z0 + t, z0 + h),
            _box(prefix + "wall_y0", "body", -x / 2 + t, x / 2 - t, -y / 2, -y / 2 + t, z0 + t, z0 + h),
            _box(prefix + "wall_y1", "body", -x / 2 + t, x / 2 - t, y / 2 - t, y / 2, z0 + t, z0 + h)]
    return out


def _hood(size, passage_z, open_side=None):
    """검사 박스: 옆벽 2 + 지붕. open_side "x-" 면 -x 면이 열려 있고 +x 면은 막혀 있다 (조립 검사 박스)"""
    x, y, h = size
    t = 3.0
    out = [_box("wall_y0", "body", -x / 2, x / 2, -y / 2, -y / 2 + t, passage_z, h),
           _box("wall_y1", "body", -x / 2, x / 2, y / 2 - t, y / 2, passage_z, h),
           _box("roof", "body", -x / 2, x / 2, -y / 2, y / 2, h - t, h)]
    if open_side == "x-":
        out.append(_box("wall_x1", "body", x / 2 - t, x / 2, -y / 2 + t, y / 2 - t, 0.0, h - t))
    return out


def _panel():
    """패널: 이송 중 = 판 한 장 (solid). 유닛을 떼어 낸 뒤 = 프레임 띠만 (frame): 레일 여백 2, 가운데 띠, 양 끝 여백 2"""
    X, Y = d.PN_SIZE
    z0 = -d.PICO_T
    out = [_box("plate", "solid", -X / 2, X / 2, -Y / 2, Y / 2, z0, 0.0)]
    out += [_box("rail_y0", "frame", -X / 2, X / 2, -Y / 2, -Y / 2 + d.PN_RAIL, z0, 0.0),
            _box("rail_y1", "frame", -X / 2, X / 2, Y / 2 - d.PN_RAIL, Y / 2, z0, 0.0),
            _box("spine", "frame", -X / 2, X / 2, -d.PN_SPINE / 2, d.PN_SPINE / 2, z0, 0.0),
            _box("end_x0", "frame", -X / 2, -X / 2 + d.PN_END, -Y / 2 + d.PN_RAIL, Y / 2 - d.PN_RAIL, z0, 0.0),
            _box("end_x1", "frame", X / 2 - d.PN_END, X / 2, -Y / 2 + d.PN_RAIL, Y / 2 - d.PN_RAIL, z0, 0.0)]
    return out


def _amr_tray():
    """AMR 트레이 블록: 포켓 바닥 높이까지 통짜 + 둘레 벽. 포켓 사이 벽은 넣지 않는다 (거치판과 트레이가 FixedJoint 로 고정된다)"""
    X, Y, Hh = d.AMR_BLOCK_SIZE                                  # v4: 한 줄 블록 280 x 980
    floor = d.AMR_POCKET_FLOOR_DZ
    out = [_box("base", "body", -X / 2, X / 2, -Y / 2, Y / 2, 0.0, floor)]
    t = 20.0
    out += [b for b in _open_box(X, Y, Hh - floor + t, t, z0=floor - t, floor=False, prefix="rim_")]
    return out


def _conveyor():
    """정상 PCB 컨베이어 (v4). 원점 = 바닥, 벨트 가운데. 벨트 판 + 양옆 레일 + 다리 4 (cad/make_smt_steps.make_conveyor_ok 와 같은 값)"""
    sys.path.insert(0, str(Path(__file__).resolve().parent / "cad"))
    import smt_layout as lay
    cv = lay.CONVEYOR
    cx, cy = (cv["x"][0] + cv["x"][1]) / 2, (cv["y"][0] + cv["y"][1]) / 2
    top = cv["top"]
    out = [_box("belt", "body", cv["x"][0] - cx, cv["x"][1] - cx, cv["y"][0] - cy, cv["y"][1] - cy, top - 20.0, top)]
    out += [_box("rail_R", "body", 1506.0 - cx, 2514.0 - cx, -401.5 - cy, -376.0 - cy, top - 30.0, top + 15.0),
            _box("rail_L", "body", 1506.0 - cx, 2514.0 - cx, -159.0 - cy, -133.5 - cy, top - 30.0, top + 15.0)]
    for k, (lx, ly) in enumerate(((1540.0, -381.5), (1540.0, -153.5), (2494.0, -153.5), (2494.0, -381.5))):
        out.append(_box(f"leg_{k}", "body", lx - 20 - cx, lx + 20 - cx, ly - 20 - cy, ly + 20 - cy, 0.0, top - 30.0))
    return out


def _tray_lane():
    sys.path.insert(0, str(Path(__file__).resolve().parent / "cad"))
    import smt_layout as lay
    tl = lay.TRAY_LANE
    cx, cy = (tl["x"][0] + tl["x"][1]) / 2, (tl["y"][0] + tl["y"][1]) / 2
    return [_box("deck", "body", tl["x"][0] - cx, tl["x"][1] - cx, tl["y"][0] - cy, tl["y"][1] - cy, *tl["z"])]


def boxes(asset):
    """에셋 이름 -> 충돌 상자 목록. 충돌이 없는 에셋은 빈 목록"""
    if asset == "conveyor_ok":
        return _conveyor()
    if asset == "tray_lane":
        return _tray_lane()
    if asset == "scara_pedestal":                                # 받침대 기둥 (스카라 팔은 다른 PC)
        return [_box("pedestal", "body", -100.0, 100.0, -100.0, 100.0, 0.0, 790.0)]
    if asset == "scara_mount":
        return [_box("plate", "body", -75.0, 75.0, -75.0, 75.0, 0.0, 1.0)]   # 4 차: 6 -> 1 mm
    if asset in ("edge_rail_lane_aoi", "edge_rail_lane_cut"):
        return _rails(d.RL_MODULES[asset.replace("edge_rail_", "")])
    if asset == "shuttle_carriage":
        return _rails(d.SH_CARRIAGE_LEN)
    if asset in d.PICO_TRAYS:
        return _pico_tray(asset)
    if asset in d.TRIPLER_TRAYS:
        return _tripler_tray(asset)
    if asset in d.TABLES:
        return _table(asset)
    if asset == "panel_2x3":
        return _panel()
    if asset == "amr_tray":
        return _amr_tray()
    if asset == "amr_tray_mount":
        x, y, t = d.AMR_TRAY_MOUNT
        return [_box("plate", "body", -x / 2, x / 2, -y / 2, y / 2, -t, 0.0)]
    if asset == "scrap_bin":
        x, y, h, t = d.SCRAP_BIN
        return _open_box(x, y, h, t)
    if asset == "depanel_nest":                                  # 헤더 홈은 충돌에서 빼지 않는다 (헤더에 충돌이 없다)
        X, Y, T = d.NJ_SIZE
        return [_box("plate", "body", -X / 2, X / 2, -Y / 2, Y / 2, -T, 0.0)]
    if asset == "clamp_jaw":                                     # 원점 = 패널에 닿는 면 (패널 쪽 = +x)
        t, l, h = d.CLAMP_JAW
        return [_box("jaw", "body", -t, 0.0, -l / 2, l / 2, -h / 2, h / 2)]
    if asset == "stopper":                                       # 원점 = 핀 축의 패스 라인. 핀은 올라온 상태
        pin_d, pin_h = d.STOPPER
        return [_box("rod", "body", -pin_d / 2, pin_d / 2, -pin_d / 2, pin_d / 2, -15.0, pin_h - 11.0)]
    if asset == "tripler":                                       # 보드 판만 (소켓에는 충돌이 없다: 꽂은 Pico 는 FixedJoint 로 붙는다)
        return [_box("board", "body", d.TR_X[0], d.TR_X[1], d.TR_Y[0], d.TR_Y[1], -d.TR_T, 0.0)]
    if asset == "aoi_hood":
        return _hood(d.AOI_HOOD, d.RL_GUIDE_H)
    if asset == "cutting_box":
        return _hood(d.CB_SIZE, d.RL_GUIDE_H)
    if asset == "assembly_hood":
        return _hood(d.ASSY_HOOD, 0.0, open_side="x-")
    if asset == "magazine_loader":                               # 장식. 통짜 상자 하나 (원점 = 출구 면 한가운데의 패스 라인)
        return [_box("cabinet", "body", -280.0, 0.0, -140.0, 160.0, -d.PASS_LINE_H, 270.0)]
    return []                                                    # shuttle_base, lift_cylinder, picow_header: 충돌 없음


# 충돌 상자를 만드는 에셋 전부 (build_smt_assets.py 가 STEP 과 짝을 맞춘다)
#   v4 (2026-12-03): 셔틀 (shuttle_carriage, shuttle_base) 을 뺐다 (일자 라인). 컨베이어, 트레이 승강 레인, 스카라 자리를 넣었다
ASSETS = (["edge_rail_lane_aoi", "edge_rail_lane_cut", "panel_2x3", "picow_header", "tripler",
           "depanel_nest", "lift_cylinder", "clamp_jaw", "stopper", "aoi_hood", "cutting_box", "assembly_hood", "magazine_loader",
           "scrap_bin", "amr_tray", "amr_tray_mount", "conveyor_ok", "tray_lane", "scara_pedestal", "scara_mount"]
          + list(d.PICO_TRAYS) + list(d.TRIPLER_TRAYS) + list(d.TABLES))

if __name__ == "__main__":
    for name in ASSETS:
        bs = boxes(name)
        groups = sorted({b[1] for b in bs})
        lo = [min(b[2][i] for b in bs) for i in (0, 2, 4)] if bs else None
        hi = [max(b[2][i] for b in bs) for i in (1, 3, 5)] if bs else None
        print(f"{name:22s} 상자 {len(bs):2d} 개 {groups}  범위 {lo} ~ {hi}")
