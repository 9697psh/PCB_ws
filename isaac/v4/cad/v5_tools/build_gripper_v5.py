"""그리퍼 STEP, 핑거 홈 트레이 STEP, 간섭 확인 장면 STEP 을 만들고 간섭을 검사한다
   사용: build_gripper.py <smt_cell_layout_v3.step> <출력 폴더>"""
import sys, json, math
sys.path.insert(0, __file__.rsplit('/', 1)[0])
from gripper_parts import *
from xutil import (load, find, bbox, volume, name, color, XCAFDoc_DocumentTool, TDF_LabelSequence, TDF_Label, TopLoc_Location)
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Compound
import cadquery as cq
from OCP.Interface import Interface_Static

SRC, OUT = sys.argv[1], sys.argv[2]
doc = load(SRC)
st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()); ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
free = TDF_LabelSequence(); st.GetFreeShapes(free); root = free.Value(1)

def leaves(lab, loc, out):
    ref = TDF_Label()
    if st.IsReference_s(lab): st.GetReferredShape_s(lab, ref); l2 = loc.Multiplied(st.GetLocation_s(lab))
    else: ref = lab; l2 = loc
    comps = TDF_LabelSequence(); st.GetComponents_s(ref, comps)
    if comps.Length() == 0: out.append((name(lab), st.GetShape_s(ref), l2.Transformation(), color(ct, st, ref) or (0.6, 0.6, 0.6)))
    for i in range(1, comps.Length() + 1): leaves(comps.Value(i), l2, out)
    return out

def part(target, origin):
    """v3 STEP 의 물체를 [(이름, 원본 형상, 색, 변환)] 으로. origin 이 원점이 되게 옮긴다"""
    lab, ref, loc = find(st, root, target)[0]
    return [(n.split(":")[0].split(" (")[0], sh, col, mul(T(-origin[0], -origin[1], -origin[2]), t)) for n, sh, t, col in leaves(ref, loc, [])]

_baked = {}
def baked(p):
    """변환을 구워 넣은 형상 (간섭 계산용)"""
    n, sh, col, t = p
    key = (id(sh),) + tuple(round(t.Value(i, j), 9) for i in (1, 2, 3) for j in (1, 2, 3, 4))
    if key not in _baked: _baked[key] = (sh, moved(sh, t))        # 원본을 붙들어 id 가 다시 쓰이지 않게
    return _baked[key][1]

def compound(parts):
    b = BRep_Builder(); c = TopoDS_Compound(); b.MakeCompound(c)
    for p in parts: b.Add(c, baked(p))
    return c

def place(parts, t, prefix=""):
    return [(prefix + n, sh, c, mul(t, t0)) for n, sh, c, t0 in parts]

# ---------------------------------------------------------------- 부품 (각자의 원점 기준)
from layout_cfg import NEST_TRAY, NEST_POCKET_Y, TABLE_TOP_Z, NEST_TRAY_H
# Pico: 원점 = 기판 한가운데 아랫면, 긴 변 y, USB +y
pico = part("unit_0:1", (307.0, -29.5, 900.0)) + part("header_0:1", (307.0, -29.5, 900.0))
# Tripler: 원점 = 기판 한가운데 아랫면
tripler = part("tripler_0", (NEST_TRAY[0], NEST_TRAY[1] + NEST_POCKET_Y[0], TABLE_TOP_Z + NEST_TRAY_H - 2.0))
# 6 포켓 트레이 (v5 에서는 이미 핑거 홈이 있다): 원점 = 윗면 한가운데
b = bbox(compound(part("ok_buffer", (0, 0, 0)))); tray_new = part("ok_buffer", ((b[0] + b[3]) / 2, (b[1] + b[4]) / 2, TABLE_TOP_Z + 16.0))
# Tripler 네스트 트레이 (위치 결정 핀 포함): 원점 = 윗면 한가운데
nest = part("tripler_nest_tray", (NEST_TRAY[0], NEST_TRAY[1], TABLE_TOP_Z + NEST_TRAY_H))

def gripper(width):
    return rg2_links(finger_angle(width / 2))

# 그리퍼를 아래로 향하게: 그리퍼 +z -> 월드 -z. 닫는 방향(그리퍼 y) -> 월드 x 로 두려면 z 축으로 더 돌린다
def gripper_down(width, tcp, close_along="x"):
    """죠 끝 한가운데가 tcp 에 오게 놓은 그리퍼"""
    g = gripper(width)
    L = tool_length(width / 2)
    flip = R((1, 0, 0), 180)                          # +z -> -z, y -> -y (좌우 대칭이라 상관없다)
    yaw = R((0, 0, 1), 90) if close_along == "x" else gp_Trsf()
    return place(g, mul(T(tcp[0], tcp[1], tcp[2] + L), yaw, flip))

# ---------------------------------------------------------------- 검사 도구
checks = []
def common_vol(a, b):
    c = BRepAlgoAPI_Common(a, b); c.Build(); return volume(c.Shape()) if c.IsDone() else float("nan")
def dist(a, b):
    d = BRepExtrema_DistShapeShape(a, b); d.Perform(); return d.Value()
def tips(g): return compound([p for p in g if p[0].startswith("pico_fingertip")])
def body(g): return [p for p in g if not p[0].startswith("pico_fingertip")]
def check(label, ok, detail):
    checks.append((label, bool(ok), detail)); print("PASS" if ok else "FAIL", label, "|", detail)
def clear(label, g, groups, touch=None):
    """핑거팁과 주변 물체: 겹침 0, 종류별로 가장 가까운 거리가 기준 이상. RG2 몸통은 주변 물체의 가장 높은 곳보다 위
       groups = [(이름, 부품 목록, 거리 기준)]"""
    t = tips(g); ok = True; msg = []
    allp = [p for _, parts, _ in groups for p in parts]
    for gname, parts, min_gap in groups:
        o = compound(parts); v, d = common_vol(t, o), dist(t, o)
        ok = ok and v < 1e-3 and d >= min_gap - 1e-6
        msg.append(f"{gname}: 겹침 {v:.4f} mm3, 거리 {d:.2f} mm (기준 {min_gap})")
    lowest = min(bbox(baked(p))[2] for p in body(g)); top = bbox(compound(allp))[5]
    check(label, ok and lowest > top, "; ".join(msg) + f"; RG2 몸통이 주변 꼭대기보다 {lowest - top:.1f} mm 위")
    if touch is not None:
        tv, td = common_vol(t, compound(touch)), dist(t, compound(touch))
        check(label + " / 잡은 물체", tv < 0.05 and td < 0.05, f"겹침 {tv:.4f} mm3 (맞닿기만 해야 한다), 거리 {td:.3f} mm")

scenes = {}
# ---------------------------------------------------------------- 장면 A: 홈 판 트레이에서 가운데 포켓의 Pico 집기
picos_A = {(px, py): place(pico, T(px, py, TRAY_LEDGE), f"pico_{i}_") for i, (px, py) in enumerate((x, y) for y in POCKET_Y for x in POCKET_X)}
target = (0.0, -32.0)
tcpA = (target[0], target[1], TRAY_LEDGE + PICO_PIN_TOP - JAW_DROP)       # 턱이 핀 끝에 닿을 때 죠 끝
neighbors = [p for k, v in picos_A.items() if k != target for p in v]
gA = gripper_down(GRIP_WIDTH_PICO, tcpA)
clear("A. 트레이에서 집기 (닫힘 21.0, 가운데 포켓)", gA, [("트레이", tray_new, 1.0), ("이웃 Pico", neighbors, 1.0)], touch=picos_A[target])
gA_open = gripper_down(OPEN_WIDTH_WIDE, (tcpA[0], tcpA[1], tcpA[2] + 0.3))
clear("A. 트레이에서 집기 (벌림 24.0, 닿기 0.3 mm 전)", gA_open, [("트레이", tray_new, 1.0), ("이웃 Pico", neighbors, 1.0), ("집을 Pico", picos_A[target], 0.25)])
scenes["A_tray_pick"] = tray_new + [p for v in picos_A.values() for p in v] + gA

# ---------------------------------------------------------------- 장면 B: 네스트 트레이에서 조립. Tripler 0 은 다 찼고, Tripler 1 의 가운데 슬롯에 꽂는 순간
ledge = -2.0                                           # 네스트 트레이 윗면에서 Tripler 가 앉는 턱
seat_z = ledge + TRIPLER_T + SOCKET_H + PICO_SPACER
trip = [place(tripler, T(0, py, ledge), f"tripler{k}_") for k, py in enumerate(NEST_POCKET_Y)]
picos_B = {(k, i): place(pico, T(x, py, seat_z), f"pico_t{k}s{i}_") for k, py in enumerate(NEST_POCKET_Y) for i, x in enumerate(SLOT_X)}
target = (1, 1)
tcpB = (SLOT_X[1], NEST_POCKET_Y[1], seat_z + PICO_PIN_TOP - JAW_DROP)
nbB = [p for k, v in picos_B.items() if k != target for p in v]
fixed = [("네스트 트레이와 핀", nest, 1.0), ("Tripler 와 소켓", trip[0] + trip[1], 0.9)]
gB = gripper_down(GRIP_WIDTH_PICO, tcpB)
clear("B. 네스트 트레이에서 가운데 슬롯에 다 꽂은 순간 (닫힘 21.0, 다른 Pico 5 장)", gB, [("다른 Pico", nbB, 1.0)] + fixed, touch=picos_B[target])
gB_open = gripper_down(OPEN_WIDTH_TIGHT, tcpB)
clear("B. 놓은 직후 (벌림 22.2)", gB_open, [("다른 Pico", nbB, 0.5)] + fixed)
gB_pre = gripper_down(GRIP_WIDTH_PICO, (tcpB[0], tcpB[1], tcpB[2] + 7.0))
clear("B. 삽입 직전 (핀 끝이 소켓 위 1 mm)", gB_pre, [("다른 Pico", nbB, 1.0)] + fixed)
gB_lift = gripper_down(GRIP_WIDTH_PICO, (tcpB[0], tcpB[1] + NEST_POCKET_Y[0] - NEST_POCKET_Y[1], tcpB[2]))
clear("B. 완성품(Tripler 0)을 가운데 Pico 로 잡을 때", gB_lift, [("다른 Pico", [p for k, v in picos_B.items() if k != (0, 1) for p in v], 1.0)] + fixed, touch=picos_B[(0, 1)])
scenes["B_assemble_in_nest_tray"] = nest + trip[0] + trip[1] + [p for v in picos_B.values() for p in v] + gB

# 턱이 누르는 자리에 부품이 없는지: 핑거팁과 잡은 Pico 의 기판 위 부품(핀 제외)이 겹치지 않는다
held = [p for p in picos_A[(0.0, -32.0)] if not p[0].startswith("pico_1_pins")]   # 가운데 아래 포켓 = 1 번
check("턱 아래에 Pico 부품이 없다 (핀 열만 누른다)", common_vol(tips(gA), compound(held)) < 0.05, f"겹친 부피 {common_vol(tips(gA), compound(held)):.4f} mm3")

# ---------------------------------------------------------------- 내보내기
_cq = {}
def cq_shape(sh):
    if id(sh) not in _cq: _cq[id(sh)] = (sh, cq.Shape.cast(sh))   # 같은 형상은 같은 객체로 넣어야 STEP 에서 한 번만 쓰인다
    return _cq[id(sh)][1]

def export(parts_by_group, path):
    a = cq.Assembly(name=path.rsplit("/", 1)[-1].rsplit(".", 1)[0])
    def fill(asm, parts):
        used = {}
        for n, sh, c, t in parts:
            k = used.get(n, 0); used[n] = k + 1
            asm.add(cq_shape(sh), name=n if k == 0 else f"{n}_{k}", color=cq.Color(*c), loc=cq.Location(t))
    if len(parts_by_group) == 1:
        fill(a, parts_by_group[0][1])
    else:
        for gname, parts, loc in parts_by_group:
            sub = cq.Assembly(name=gname); fill(sub, parts)
            a.add(sub, name=gname, loc=cq.Location(cq.Vector(*loc)))
    Interface_Static.SetIVal_s("write.surfacecurve.mode", 0)
    a.export(path)

g21 = gripper(GRIP_WIDTH_PICO)
export([("rg2_pico_gripper", g21, (0, 0, 0))], OUT + "/rg2_pico_gripper.step")
export([("pico_fingertip", [("pico_fingertip", fingertip(), (0.10, 0.35, 0.75), gp_Trsf())], (0, 0, 0))], OUT + "/rg2_pico_fingertip.step")
export([("pico_tray_notched", tray_new, (0, 0, 0))], OUT + "/pico_tray_notched.step")
export([("tripler_nest_tray", nest, (0, 0, 0))], OUT + "/tripler_nest_tray.step")
export([(k, v, (i * 220.0, 0, 0)) for i, (k, v) in enumerate(scenes.items())], OUT + "/rg2_clearance_check.step")

info = dict(tool_length_grip21=round(tool_length(GRIP_WIDTH_PICO / 2), 2), tool_length_open24=round(tool_length(OPEN_WIDTH_WIDE / 2), 2),
            finger_joint_deg={str(w): round(math.degrees(finger_angle(w / 2)), 2) for w in (GRIP_WIDTH_SOCKET, GRIP_WIDTH_PICO, OPEN_WIDTH_TIGHT, OPEN_WIDTH_SOCKET, OPEN_WIDTH_WIDE)},
            gripper_bbox=bbox(compound(g21)), fingertip_bbox=bbox(fingertip()), checks=checks)
json.dump(info, open(OUT + "/gripper_check.json", "w"), ensure_ascii=False, indent=1)
print(json.dumps({k: v for k, v in info.items() if k != "checks"}, ensure_ascii=False))
print("검사", sum(1 for c in checks if c[1]), "/", len(checks), "PASS")
