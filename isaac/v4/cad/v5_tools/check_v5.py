"""v5 배치 검사: 지운 것, 간섭(겹친 부피), 간격, 받침면 높이, 로봇 도달 범위"""
import sys, math, json
sys.path.insert(0, __file__.rsplit('/', 1)[0])
from xutil import *
from layout_cfg import *
from gripper_cfg import tool_length, GRIP_WIDTH_PICO, SLOT_X, TRIPLER_T, SOCKET_H, PICO_SPACER, PICO_T
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

doc = load(sys.argv[1])
st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
free = TDF_LabelSequence(); st.GetFreeShapes(free); root = free.Value(1)
comps = TDF_LabelSequence(); st.GetComponents_s(root, comps)
top = {}; allnames = []
def walk(lab):
    ref = TDF_Label()
    if st.IsReference_s(lab): st.GetReferredShape_s(lab, ref)
    else: ref = lab
    allnames.append(name(lab)); seq = TDF_LabelSequence(); st.GetComponents_s(ref, seq)
    for i in range(1, seq.Length() + 1): walk(seq.Value(i))
for i in range(1, comps.Length() + 1):
    cl = comps.Value(i); ref = TDF_Label(); st.GetReferredShape_s(cl, ref)
    top[name(cl)] = st.GetShape_s(ref).Moved(st.GetLocation_s(cl)); walk(cl)

def common(a, b):
    c = BRepAlgoAPI_Common(a, b); c.Build(); return volume(c.Shape()) if c.IsDone() else float('nan')
def dist(a, b):
    d = BRepExtrema_DistShapeShape(a, b); d.Perform(); return d.Value()
res = []
def check(label, ok, detail=""): res.append((label, bool(ok), detail)); print(("PASS" if ok else "FAIL"), label, "|", detail)

for gone in ("stretcher", "hold_tray", "table_assy", "tripler_jig", "ng_tray", "repair_buffer", "tripler_kit_tray", "table_sort"):
    hits = [n for n in allnames if n == gone or n.startswith(gone + ":") or n.startswith(gone + " (")]
    check(f"{gone} 없음", not hits, f"{hits}")
check("최상위에 이름 없는 물체 없음", not any(k.startswith("=>") or not k for k in top), f"{len(top)} 개")

# 중앙 테이블
table = top["table_center"]; tb = bbox(table)
for n in ("ok_buffer", "tripler_nest_tray"):
    b = bbox(top[n]); v = common(top[n], table)
    inside = b[0] >= tb[0] and b[3] <= tb[3] and b[1] >= tb[1] and b[4] <= tb[4]
    check(f"{n}: 중앙 테이블 위, 겹침 없음", abs(b[2] - TABLE_TOP_Z) < 1e-6 and v < 1e-3 and inside, f"바닥 z {b[2]}, 겹침 {v:.4f} mm3, 가장자리 여유 x {b[0]-tb[0]:.0f}/{tb[3]-b[3]:.0f} y {b[1]-tb[1]:.0f}/{tb[4]-b[4]:.0f}")
check("ok_buffer - tripler_nest_tray 간격", dist(top["ok_buffer"], top["tripler_nest_tray"]) >= 50, f"{dist(top['ok_buffer'], top['tripler_nest_tray']):.1f} mm")
for k in (0, 1):
    t = top[f"tripler_{k}"]; v = common(t, top["tripler_nest_tray"]); b = bbox(t)
    check(f"tripler_{k}: 네스트 트레이 턱에 앉고, 핀이 구멍에 들어감 (겹침 없음)", v < 1e-3 and abs(b[2] - 855.0) < 1e-6, f"겹침 {v:.4f} mm3, 기판 아랫면 z {b[2] + 3.0}")
# AMR 과 주변
amr = top["amr"]
for n in ("robot_a:1", "robot_b:1", "table_center", "table_check:1", "scrap_bin:1"):
    other = top[n]
    if n.startswith("robot"):                      # 도달 범위 원(reach_ring)은 장식이라 빼고 받침대만
        lab, ref, loc = find(st, root, n)[0]; seq = TDF_LabelSequence(); st.GetComponents_s(ref, seq)
        from OCP.BRep import BRep_Builder
        from OCP.TopoDS import TopoDS_Compound
        bb = BRep_Builder(); cmp = TopoDS_Compound(); bb.MakeCompound(cmp)
        for i in range(1, seq.Length() + 1):
            if not name(seq.Value(i)).startswith("reach_ring"):
                r = TDF_Label(); st.GetReferredShape_s(seq.Value(i), r); bb.Add(cmp, st.GetShape_s(r).Moved(loc.Multiplied(st.GetLocation_s(seq.Value(i)))))
        other = cmp
    d = dist(amr, other); d2 = dist(top["amr_tray"], other)
    check(f"AMR - {n.split(':')[0]} 간격 50 mm 이상", d >= 50 and d2 >= 50, f"차체 {d:.0f} mm, 트레이 블록 {d2:.0f} mm")
blk = top["amr_tray"]
check("amr_tray: 리프트 위", abs(bbox(blk)[2] - 230.0) < 1e-6 and common(blk, amr) < 1e-3, f"바닥 z {bbox(blk)[2]}")
for k in sorted(top):
    if k.startswith("amr_tray_mount_"):
        b = bbox(top[k]); v = common(top[k], blk)
        check(f"{k}: 포켓 바닥에 앉음", abs(b[2] - POCKET_FLOOR_Z) < 1e-6 and v < 1e-3, f"바닥 z {b[2]}, 겹침 {v:.4f}")
    if k.startswith(("amr_ng_tray_", "amr_repair_tray_", "product_tray_")):
        b = bbox(top[k]); v = common(top[k], blk); m = top["amr_tray_mount_" + k.rsplit("_", 1)[1]]
        check(f"{k}: 거치판 위", abs(b[2] - 427.0) < 1e-6 and v < 1e-3 and common(top[k], m) < 1e-3, f"바닥 z {b[2]}, 윗면 z {b[5]:.2f}, 블록과 겹침 {v:.4f}")

# ---- 도달 범위 (M0609: 어깨 높이 135, 위팔 411, 아래팔 368, 손목-플랜지 121. 도구가 아래를 볼 때)
SH = 650.0 + 135.0; ARM = 411.0 + 368.0; D6 = 121.0
ROBOTS = {"A": (ROBOT_A, 161.0), "B": (ROBOT_B, tool_length(GRIP_WIDTH_PICO / 2))}   # A 흡착 161, B RG2 + 전용 핑거팁 247.5
def ratio(robot, x, y, z):
    (rx, ry), tool = ROBOTS[robot]
    h = math.sqrt(max(ARM ** 2 - (z + tool + D6 - SH) ** 2, 0.0)); d = math.hypot(x - rx, y - ry)
    return d, h, (d / h if h else 9)
def center(n): b = bbox(top[n]); return (b[0] + b[3]) / 2, (b[1] + b[4]) / 2, b[5]
def pico_pts(n): cx, cy, cz = center(n); return [(cx + ox, cy + oy, cz - 1.0) for ox in (-30, 0, 30) for oy in (-32, 32)]
def prod_pts(n): cx, cy, cz = center(n); return [(cx - 4.0, cy + oy, cz + 11.6) for oy in NEST_POCKET_Y]       # 가운데 Pico 를 잡고 놓는다
nx, ny, nz = center("tripler_nest_tray"); nz = TABLE_TOP_Z + NEST_TRAY_H
seat_top = nz - 2.0 + TRIPLER_T + SOCKET_H + PICO_SPACER + PICO_T
targets = [("A", "픽업 스테이션", [(1230 + dx, -260 + dy, 903.65) for dx in (-23, 0, 23) for dy in (-29, 29)]),
           ("A", "ok_buffer", pico_pts("ok_buffer")), ("A", "스크랩함", [(950.0, -820.0, 110.0)]),
           ("B", "ok_buffer", pico_pts("ok_buffer")),
           ("B", "tripler_nest_tray (슬롯 6 개, 꽂은 높이)", [(nx + sx, ny + py, seat_top) for sx in SLOT_X for py in NEST_POCKET_Y]),
           ("B", "조립 검사 박스", [(2660.0, -760.0, 865.0)])]
for k in sorted(top):
    if k.startswith(("amr_ng_tray_", "amr_repair_tray_")): targets.append(("A", k, pico_pts(k)))
    if k.startswith("product_tray_"): targets.append(("B", k, prod_pts(k)))
rows = []
print("\n로봇 대상 | 가장 먼 점 수평 거리 | 그 높이의 한계 | 비율 | 30 mm 위에서")
for r, n, pts in targets:
    d, h, q = max((ratio(r, *p) for p in pts), key=lambda t: t[2])
    q30 = max(ratio(r, p[0], p[1], p[2] + 30.0)[2] for p in pts)
    verdict = "닿음" if q30 <= 0.92 else ("한계" if q30 <= 1.0 else "안 닿음")
    rows.append((r, n, round(d), round(h), round(q, 2), round(q30, 2), verdict))
    print(f"  {r} {n:42s} {d:5.0f} {h:5.0f}  {q:4.2f}  {q30:4.2f}  {verdict}")
slot_ok = {n.rsplit("_", 1)[1]: v for _, n, _, _, _, _, v in rows if n.startswith(("amr_", "product_"))}
check("닿지 않는 AMR 포켓이 설정(UNREACHABLE)과 같다", sorted(k for k, v in slot_ok.items() if v == "안 닿음") == sorted(UNREACHABLE), f"{ {k: v for k, v in sorted(slot_ok.items())} }")
check("중앙 테이블과 픽업 스테이션, 스크랩함, 검사 박스는 모두 닿음", all(v == "닿음" for _, n, _, _, _, _, v in rows if not n.startswith(("amr_", "product_"))), "")
json.dump(dict(checks=res, reach=rows), open(sys.argv[2], "w"), ensure_ascii=False, indent=1)
print("\n검사", sum(1 for r in res if r[1]), "/", len(res), "PASS")
