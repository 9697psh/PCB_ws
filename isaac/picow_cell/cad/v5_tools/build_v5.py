"""smt_cell_layout_v2.step -> smt_cell_layout_v5.step  (XCAF 로 조립 트리를 직접 고친다)

v2 에서 바꾸는 것 (1 ~ 4 는 v4 와 같다)
  1. 6 포켓 트레이에 핑거 홈, REPAIR 색(노랑)
  2. AMR 트레이 블록 위에 거치판 8 + 트레이 8 을 포켓 바닥에 맞춰 다시 배치
  3. hold_tray 삭제, Fusion 에서 생긴 찌꺼기 정리
  4. 조립 검사 박스는 그대로 (설치만)
v5 에서 새로 바꾸는 것
  5. 테이블 밑 가로대(stretcher) 모두 삭제
  6. AMR 을 중앙 테이블의 -y 쪽으로. 로봇 A 가 NG / REPAIR 를 AMR 에 바로 놓는다 -> 테이블 위 ng_tray / repair_buffer 삭제
  7. 조립 테이블(table_assy)과 조립 지그(tripler_jig) 삭제. Tripler 공급 트레이에 위치 결정 핀을 달아 그 자리에서 조립 (tripler_nest_tray)
  8. 중앙 테이블(table_sort -> table_center)을 +y 로 70. 그 위에 ok_buffer 와 tripler_nest_tray
"""
import sys, math, json
sys.path.insert(0, __file__.rsplit('/', 1)[0])
from xutil import *
from layout_cfg import *
from gripper_parts import notched_tray
from OCP.gp import gp_Trsf, gp_Vec, gp_Ax1, gp_Pnt, gp_Dir
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.Interface import Interface_Static
from OCP.Quantity import Quantity_TOC_RGB

SRC, DST = sys.argv[1], sys.argv[2]
RED, GREEN, YELLOW = (0.604, 0.007, 0.005), (0.010, 0.604, 0.051), (0.888, 0.604, 0.004)
DARK_GREEN, WHITE, GREY, BLOCK = (0.010, 0.171, 0.033), (0.888, 0.888, 0.888), (0.479, 0.509, 0.552), (0.72, 0.70, 0.62)
BLACK, PIN = (0.027, 0.033, 0.047), (0.262, 0.283, 0.319)

def trsf(dx=0, dy=0, dz=0, yaw=0.0):
    t = gp_Trsf()
    if yaw: t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), math.radians(yaw))
    m = gp_Trsf(); m.SetTranslation(gp_Vec(dx, dy, dz)); return m.Multiplied(t)

def bake(proto, t):
    """위치가 없는 원본 형상에 변환을 구워 넣은 새 형상 (위치 정보가 남으면 XCAF 가 참조 라벨을 따로 만들어 이름 / 색이 빠진다)"""
    assert proto.Location().IsIdentity()
    out = BRepBuilderAPI_Transform(proto, t, True).Shape()
    assert out.Location().IsIdentity()
    return out

doc = load(SRC)
st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()); ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
free = TDF_LabelSequence(); st.GetFreeShapes(free)
assert free.Length() == 1
root = free.Value(1)

def proto_of(target):
    r = find(st, root, target); assert r, target
    lab, ref, loc = r[0]
    return st.GetShape_s(ref), loc.Transformation()

def center_top(shape):
    b = bbox(shape); return ((b[0] + b[3]) / 2, (b[1] + b[4]) / 2, b[5])

def to_local(proto, world, origin):
    return bake(proto, trsf(-origin[0], -origin[1], -origin[2]).Multiplied(world))

def children(target):
    """조립품 target 의 자식 {이름: (원본 형상, 월드 변환)}"""
    lab, ref, loc = find(st, root, target)[0]
    seq = TDF_LabelSequence(); st.GetComponents_s(ref, seq); out = {}
    for i in range(1, seq.Length() + 1):
        cl = seq.Value(i); r = TDF_Label(); st.GetReferredShape_s(cl, r)
        out[name(cl).split(":")[0].split(" (")[0]] = (st.GetShape_s(r), loc.Multiplied(st.GetLocation_s(cl)).Transformation())
    return out

# ---------------------------------------------------------------- 1. 다시 쓸 형상을 원점 기준으로 떼어 낸다
(tray_p, tray_w), (mark_p, mark_w) = proto_of("tray:1"), proto_of("corner_mark:1")
c = center_top(tray_p.Moved(TopLoc_Location(tray_w)))        # 원점 = 트레이 윗면 한가운데
PICO_TRAY = notched_tray(to_local(tray_p, tray_w, c)); PICO_MARK = to_local(mark_p, mark_w, c)

parts = children("product_tray:1")
c = center_top(parts["tray"][0].Moved(TopLoc_Location(parts["tray"][1])))
PROD_TRAY, PROD_MARK = to_local(*parts["tray"], c), to_local(*parts["corner_mark"], c)
PROD_TRAY_H = bbox(PROD_TRAY)[5] - bbox(PROD_TRAY)[2]

blk_p, blk_w = proto_of("AMR_tray:2")
b = bbox(blk_p.Moved(TopLoc_Location(blk_w)))
AMR_TRAY_BLOCK = to_local(blk_p, blk_w, ((b[0] + b[3]) / 2, (b[1] + b[4]) / 2, b[2]))   # 원점 = 블록 바닥 한가운데

# Tripler 공급 트레이 + 지그의 위치 결정 핀 -> tripler_nest_tray (원점 = 트레이 윗면 한가운데)
kit = children("tripler_kit_tray:1")
kc = center_top(kit["tray"][0].Moved(TopLoc_Location(kit["tray"][1])))
NEST_TRAY_SOLID, NEST_MARK = to_local(*kit["tray"], kc), to_local(*kit["corner_mark"], kc)
jig = children("tripler_jig:1")
jb = bbox(jig["plate"][0].Moved(TopLoc_Location(jig["plate"][1])))
JIG_LEDGE = ((jb[0] + jb[3]) / 2, (jb[1] + jb[4]) / 2, 869.0)                          # 지그에서 Tripler 가 앉는 턱의 한가운데
NEST_PINS = []
for k, py in enumerate(NEST_POCKET_Y):
    for pn in ("round_pin", "diamond_pin"):
        sh, w = jig[pn]
        NEST_PINS.append((f"{pn}_{k}", bake(sh, trsf(-JIG_LEDGE[0], -JIG_LEDGE[1] + py, -JIG_LEDGE[2] - 2.0).Multiplied(w))))   # 트레이 턱 = 윗면 - 2

# ---------------------------------------------------------------- 2. 지우고, 옮길 것은 원본을 붙들어 둔다
def set_name(lab, n): TDataStd_Name.Set_s(lab, TCollection_ExtendedString(n))

comps = TDF_LabelSequence(); st.GetComponents_s(root, comps)
keep = {}                                                     # 이름 -> (원본 라벨, 원래 위치)
REMOVE = {"hold_tray:1", "ng_tray:1", "ok_buffer:1", "ok_buffer:3", "ok_buffer:4", "ok_buffer:5", "ok_buffer:6",
          "product_tray:1", "product_tray:3", "product_tray:4", "amr_tray_mount:1", "amr_tray_mount:3", "AMR_tray:2",
          "table_assy:1", "tripler_jig:1", "tripler_kit_tray:1"}
MOVE = {"table_sort:1", "amr:1", "tripler_0:1", "tripler_1:1"}
removed = []
for i in range(1, comps.Length() + 1):
    cl = comps.Value(i); n = name(cl)
    ref = TDF_Label(); st.GetReferredShape_s(cl, ref)
    if n in MOVE:
        keep[n] = (ref, st.GetLocation_s(cl)); st.RemoveComponent(cl)
    elif n in REMOVE or n.startswith("=>") or name(ref) == "COMPOUND":
        removed.append(n); st.RemoveComponent(cl)
assert len(removed) == len(REMOVE) + 1 and len(keep) == len(MOVE), (removed, list(keep))

# 가로대: 남는 테이블 두 개(table_sort 원본, table_check)에서 뺀다
stretchers = 0
check_ref = find(st, root, "table_check:1")[0][1]
for ref in (keep["table_sort:1"][0], check_ref):
    seq = TDF_LabelSequence(); st.GetComponents_s(ref, seq)
    for i in range(1, seq.Length() + 1):
        if name(seq.Value(i)).startswith("stretcher"): st.RemoveComponent(seq.Value(i)); stretchers += 1
assert stretchers == 2

def place(proto, inst_name, t):
    comp = st.AddComponent(root, proto, TopLoc_Location(t)); set_name(comp, inst_name); return comp

placed = []
# 옮기는 것: 원래 위치에 평행 이동을 앞에서 곱한다
def move(old, new_name, dx, dy):
    ref, loc = keep[old]
    t = trsf(dx, dy, 0).Multiplied(loc.Transformation())
    set_name(ref, new_name); place(ref, new_name, t)
    p = t.TranslationPart(); placed.append((new_name, new_name, round(p.X(), 3), round(p.Y(), 3), round(p.Z(), 3), 0.0))

move("table_sort:1", "table_center", 0.0, TABLE_CENTER_SHIFT_Y)
move("amr:1", "amr", AMR_CENTER[0] - AMR_OLD_CENTER[0], AMR_CENTER[1] - AMR_OLD_CENTER[1])
KIT_OLD = (kc[0], kc[1])
for k in (0, 1):
    move(f"tripler_{k}:1", f"tripler_{k}", NEST_TRAY[0] - KIT_OLD[0], NEST_TRAY[1] - KIT_OLD[1])

# 참조가 끊긴 원본까지 지운다 (안 지우면 STEP 최상위에 따로 떠 있는 물체로 남는다)
while True:
    free = TDF_LabelSequence(); st.GetFreeShapes(free)
    orphans = [free.Value(i) for i in range(1, free.Length() + 1) if not free.Value(i).IsEqual(root)]
    if not orphans: break
    for o in orphans: assert st.RemoveShape(o, True), name(o)

# ---------------------------------------------------------------- 3. 새 부품
def add_part(parent, shape, n, rgb):
    lab = st.AddShape(shape, False, False); set_name(lab, n)
    ct.SetColor(lab, Quantity_Color(rgb[0], rgb[1], rgb[2], Quantity_TOC_RGB), XCAFDoc_ColorType.XCAFDoc_ColorSurf)
    comp = st.AddComponent(parent, lab, TopLoc_Location()); set_name(comp, n)
    return lab

def new_assembly(n):
    lab = st.NewShape(); set_name(lab, n); return lab

def pico_tray_proto(n, rgb):
    a = new_assembly(n)
    add_part(a, bake(PICO_TRAY, gp_Trsf()), "tray", rgb); add_part(a, bake(PICO_MARK, gp_Trsf()), "corner_mark", WHITE)
    return a

def put(proto, inst, kind, x, y, z, yaw=0.0):
    place(proto, inst, trsf(x, y, z, yaw)); placed.append((inst, kind, x, y, z, yaw))

# 3-1. 중앙 테이블
put(pico_tray_proto("ok_buffer", GREEN), "ok_buffer", "ok_buffer", OK_BUFFER[0], OK_BUFFER[1], TABLE_TOP_Z + PICO_TRAY_H)
nest = new_assembly("tripler_nest_tray")
add_part(nest, NEST_TRAY_SOLID, "tray", BLACK); add_part(nest, NEST_MARK, "corner_mark", WHITE)
for pn, sh in NEST_PINS: add_part(nest, sh, pn, PIN)
put(nest, "tripler_nest_tray", "tripler_nest_tray", NEST_TRAY[0], NEST_TRAY[1], TABLE_TOP_Z + NEST_TRAY_H)

# 3-2. AMR
bx, by = AMR_CENTER[0] + AMR_TRAY_OFFSET[0], AMR_CENTER[1] + AMR_TRAY_OFFSET[1]
blk = st.AddShape(AMR_TRAY_BLOCK, False, False); set_name(blk, "amr_tray")
ct.SetColor(blk, Quantity_Color(*BLOCK, Quantity_TOC_RGB), XCAFDoc_ColorType.XCAFDoc_ColorSurf)
put(blk, "amr_tray", "amr_tray", bx, by, 230.0)
mount_shape = BRepPrimAPI_MakeBox(gp_Pnt(-MOUNT[0] / 2, -MOUNT[1] / 2, -MOUNT[2]), MOUNT[0], MOUNT[1], MOUNT[2]).Shape()
mount = new_assembly("amr_tray_mount"); add_part(mount, mount_shape, "plate", GREY)   # 원점 = 거치판 윗면 한가운데
protos = {"amr_ng_tray": pico_tray_proto("amr_ng_tray", RED), "amr_repair_tray": pico_tray_proto("amr_repair_tray", YELLOW)}
prod = new_assembly("product_tray"); add_part(prod, PROD_TRAY, "tray", DARK_GREEN); add_part(prod, PROD_MARK, "corner_mark", WHITE)
protos["product_tray"] = prod
seat_z = POCKET_FLOOR_Z + MOUNT[2]
for r, dy in enumerate(ROW_DY):
    for cidx, dx in enumerate(COL_DX):
        slot = f"r{r}c{cidx}"; kind = COL_KIND[cidx]
        put(mount, f"amr_tray_mount_{slot}", "amr_tray_mount", bx + dx, by + dy, seat_z)
        put(protos[kind], f"{kind}_{slot}", kind, bx + dx, by + dy, seat_z + (PROD_TRAY_H if kind == "product_tray" else PICO_TRAY_H))

st.UpdateAssemblies(); set_name(root, "smt_cell_layout")
Interface_Static.SetCVal_s("write.step.schema", "AP214IS"); Interface_Static.SetIVal_s("write.surfacecurve.mode", 0)
w = STEPCAFControl_Writer(); w.SetNameMode(True); w.SetColorMode(True)
assert w.Transfer(doc, STEPControl_AsIs)
assert w.Write(DST) == IFSelect_RetDone
json.dump(dict(removed=removed, stretchers_removed=stretchers + 1, placed=placed), open(DST.rsplit('.', 1)[0] + "_placements.json", "w"), indent=1)
print("removed", removed); print("placed", len(placed))
