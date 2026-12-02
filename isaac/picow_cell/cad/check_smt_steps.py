"""[미니 SMT 백엔드] 새 에셋 맞춤 검사 (겹침 부피, 끼워짐, 지나가는 틈)

make_smt_steps.py 의 모양 함수와 실제 Pico W STEP 을 그대로 써서, 각 기준 자리에 놓았을 때
서로 파고들지 않는지(겹친 부피 = 0, 닿는 것은 괜찮다)와 치수 여유를 확인한다.

    cd ~/Desktop/pcb_ws/isaac/picow_cell/cad
    ../../../.venv_cad/bin/python check_smt_steps.py
"""

import sys

import cadquery as cq

import make_smt_steps as m
import smt_dims as d

TOL = 1e-3                                                       # mm^3. 이보다 작은 겹침은 닿음으로 본다
CONTACT = 0.01                                                   # mm. 이보다 얇은 겹침 층도 닿음으로 본다
results = []


def compound(part, loc=None):
    """Part 의 모든 부품을 loc 만큼 옮긴 Compound 하나로"""
    loc = loc or cq.Location()
    shapes = []
    for _, shape, _, l in part.items:
        objs = shape.vals() if isinstance(shape, cq.Workplane) else [shape]
        shapes += [o.moved(loc * l) for o in objs if isinstance(o, cq.Shape)]
    return cq.Compound.makeCompound(shapes)


def overlap(a, b):
    return a.intersect(b).Volume()


def check(name, ok, detail):
    results.append((name, ok, detail))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}", flush=True)


def solid_overlap(a, b):
    """두 모양의 겹친 부피와 가장 두꺼운 겹침 층 두께. 솔리드 하나씩 비교한다
    (큰 Compound 끼리 한 번에 교차시키면 놓치는 경우가 있었다)"""
    def solids(x):
        return [(sol, sol.BoundingBox()) for sol in x.Solids()]

    def apart(A, B):
        return A.xmax < B.xmin or B.xmax < A.xmin or A.ymax < B.ymin or B.ymax < A.ymin or A.zmax < B.zmin or B.zmax < A.zmin

    vol, depth = 0.0, 0.0
    sb = solids(b)
    for sa, ba in solids(a):
        for sb_, bb in sb:
            if apart(ba, bb):
                continue
            inter = sa.intersect(sb_)
            v = inter.Volume()
            if v >= TOL:
                ib = inter.BoundingBox()
                vol += v
                depth = max(depth, min(ib.xlen, ib.ylen, ib.zlen))
    return vol, depth


def check_overlap(name, a, b, expect_zero=True):
    """겹친 부피. 0.01 mm 보다 얇은 층은 닿음으로 본다
    (Pico STEP 판 두께가 0.9607 이라 설정값 0.96 보다 0.0007 mm 두껍다 -> 판이 놓인 면에 아주 얇은 겹침이 생긴다)"""
    v, depth = solid_overlap(a, b)
    real = v >= TOL and depth >= CONTACT
    ok = (not real) if expect_zero else real
    note = f" (두께 {depth:.4f} mm 층 = 닿음)" if v >= TOL and not real else ""
    check(name, ok, f"겹친 부피 {v:.4f} mm^3{note}" + ("" if expect_zero else " (겹쳐야 정상)"))
    return v


def loc(x=0.0, y=0.0, z=0.0):
    return cq.Location(cq.Vector(x, y, z))


def pico_with_header(board="PicoW_normal"):
    """Pico 보드 + 수 헤더 (Pico STEP 좌표)"""
    p = m.Part(f"{board}_wh")
    p.add_part(m.pico_part(board), "pico", cq.Location())
    p.add_part(m.make_picow_header(), "header", cq.Location())
    return p


def pico_loc(origin):
    """Pico 원점(판 한가운데)을 origin 에 두는 위치 (Pico STEP 좌표 -> 놓을 좌표)"""
    ox, oy, oz = d.PICO_ORIGIN
    return loc(origin[0] - ox, origin[1] - oy, origin[2] - oz)


TCP_STANDOFF = 150.0                     # 흡착 그리퍼 길이 (손목에서 컵 끝까지, 대략). 손목은 목표보다 이만큼 위
SHOULDER_Z = 150.0                       # 받침대 윗면에서 어깨 관절까지 (대략)


def check_layout(header, tripler, panel):
    """셀 배치 (smt_layout.py): 놓인 물건끼리 파고드는지, 로봇이 목표에 닿는지"""
    import itertools
    import json

    import smt_layout as lay

    print("\n--- 셀 배치 ---", flush=True)
    frames = json.loads((m.OUT / "smt_frames.json").read_text())
    pool = {
        "magazine_loader": m.make_magazine_loader()[0], "edge_rail_lane_aoi": m.make_rail_module("lane_aoi", d.RL_MODULES["lane_aoi"])[0],
        "edge_rail_lane_cut": m.make_rail_module("lane_cut", d.RL_MODULES["lane_cut"])[0], "aoi_hood": m.make_aoi_hood()[0],
        "assembly_hood": m.make_assembly_hood()[0], "stopper": m.make_stopper(), "cutting_box": m.make_cutting_box()[0],
        "depanel_nest": m.make_depanel_nest(), "lift_cylinder": m.make_lift_cylinder(), "clamp_jaw": m.make_clamp_jaw(),
        "scrap_bin": m.make_scrap_bin(), "robot_placeholder": m.make_robot_placeholder(), "amr_placeholder": m.make_amr_placeholder(),
        "table_600x400": m.make_table("table_600x400")[0], "table_400x300": m.make_table("table_400x300")[0],
        **{name: m.make_pico_tray(name)[0] for name in d.PICO_TRAYS},          # ok_buffer, amr_ng_tray, amr_repair_tray
        **{name: m.make_tripler_tray(name)[0] for name in d.TRIPLER_TRAYS},    # tripler_nest_tray, product_tray
        "amr_tray": m.make_amr_tray_block()[0], "amr_tray_mount": m.make_amr_tray_mount()[0],
    }
    car, base, _ = m.make_shuttle()
    pool["shuttle_carriage"], pool["shuttle_base"] = car, base

    def solids_of(part, where):
        """[(부품 이름, 솔리드, 범위)]. 큰 Compound 끼리 한 번에 교차시키면 놓치는 경우가 있어 솔리드 하나씩 본다"""
        out = []
        for name, shape, _, l in part.items:
            if "reach_ring" in name:                             # 도달 범위 고리는 물건이 아니다
                continue
            objs = shape.vals() if isinstance(shape, cq.Workplane) else [shape]
            for o in objs:
                if isinstance(o, cq.Shape):
                    for sol in o.moved(where * l).Solids():
                        out.append((name, sol, sol.BoundingBox()))
        return out

    placed = {k: solids_of(pool[a], m.placed(x, y, z, yaw)) for k, (a, x, y, z, yaw) in lay.PLACEMENTS.items()}
    _, x, y, z, yaw = lay.DEMO_OBJECTS["panel_at_spawn"]
    placed["panel_at_spawn"] = solids_of(m.make_panel_preview(panel, header), m.placed(x, y, z, yaw))
    for key in ("tripler_0", "tripler_1"):                       # 네스트 트레이의 핀에 꽂힌 빈 Tripler
        _, tray_key, pocket = lay.DEMO_OBJECTS[key]
        _, tx, ty, tz, tyaw = lay.PLACEMENTS[tray_key]
        seat = frames[lay.PLACEMENTS[tray_key][0]]["tripler_seats"][pocket]
        placed[key] = solids_of(tripler, m.placed(tx, ty, tz, tyaw) * m.loc(*seat))

    def apart(A, B):
        return A.xmax < B.xmin or B.xmax < A.xmin or A.ymax < B.ymin or B.ymax < A.ymin or A.zmax < B.zmin or B.zmax < A.zmin

    def whole(items):
        bb = items[0][2]
        for _, _, b in items[1:]:
            bb = bb.add(b)
        return bb

    boxes = {k: whole(v) for k, v in placed.items()}
    bad = []
    for a, b in itertools.combinations(placed, 2):
        if apart(boxes[a], boxes[b]):
            continue
        hits = []
        for na, sa, ba in placed[a]:
            for nb, sb, bb_ in placed[b]:
                if apart(ba, bb_):
                    continue
                inter = sa.intersect(sb)
                v = inter.Volume()
                if v >= TOL:
                    ib = inter.BoundingBox()
                    if min(ib.xlen, ib.ylen, ib.zlen) >= CONTACT:
                        hits.append(f"{na}/{nb} {v:.1f}")
        if hits:
            bad.append(f"{a} x {b}: " + ", ".join(sorted(set(hits))[:3]))
    check(f"배치된 물건 {len(placed)} 개끼리 파고듦 없음", not bad, "; ".join(bad) if bad else "모든 쌍 겹침 없음 (닿음 제외)")

    # 주행 / 사람 통로: 바닥에 놓인 것끼리 최소 틈
    #   v5: AMR 이 두 로봇의 받침대 발 바로 아래(-y)에 선다. 차체와 트레이 블록 둘 다 본다
    floor_keys = [k for k in ("table_center", "table_check", "scrap_bin", "robot_a", "robot_b", "lane_cut", "cutting_box") if k in lay.PLACEMENTS]
    amr = boxes["amr"].add(boxes["amr_tray"])
    gaps = []
    for k in floor_keys:
        if k == "amr":
            continue
        B = boxes[k]
        gx = max(B.xmin - amr.xmax, amr.xmin - B.xmax, 0)
        gy = max(B.ymin - amr.ymax, amr.ymin - B.ymax, 0)
        gaps.append((max(gx, gy), k))
    g, k = min(gaps)
    check("AMR (차체 + 트레이 블록) 와 가장 가까운 작업대 / 바닥 물건 사이 틈", g > 40, f"{g:.0f} mm ({k}), 기준 40 mm 초과 (2026-12-01: 로봇을 AMR 쪽으로 40 mm 옮기면서 발판을 200 mm 로 줄였다. 그 전 기준 50)")
    # 거치판은 포켓 바닥에, 트레이는 거치판 윗면에 앉는다
    seat_err = max(abs(boxes[f"amr_tray_mount_{s}"].zmin - d.AMR_POCKET_FLOOR_Z) for s, *_ in lay.amr_slots())
    tray_err = max(abs(boxes[f"{k}_{s}"].zmin - d.AMR_MOUNT_TOP_Z) for s, _, _, k, _, _ in lay.amr_slots())
    check("AMR 거치판 8 개가 포켓 바닥에, 트레이 8 개가 거치판 윗면에 앉는다", seat_err < 0.01 and tray_err < 0.01,
          f"거치판 바닥 z 오차 {seat_err:.3f}, 트레이 바닥 z 오차 {tray_err:.3f} mm (포켓 바닥 {d.AMR_POCKET_FLOOR_Z:.0f}, 거치판 윗면 {d.AMR_MOUNT_TOP_Z:.0f})")
    for k in ("ok_buffer", "tripler_nest_tray"):
        B, T = boxes[k], boxes["table_center"]
        edge = min(B.xmin - T.xmin, T.xmax - B.xmax, B.ymin - T.ymin, T.ymax - B.ymax)
        check(f"{k} 가 중앙 테이블 위에 있다", abs(B.zmin - lay.TABLE_H) < 0.01 and edge >= 5,      # 2026-12-01: 네스트 트레이를 동쪽으로 50 mm 옮겨 가장자리까지 5 mm (그 전 기준 50)
              f"바닥 z {B.zmin:.2f} (테이블 윗면 {lay.TABLE_H:.0f}), 테이블 가장자리까지 {edge:.0f} mm")

    # 로봇 도달
    def points(key, sub):
        asset, x, y, z, yaw = lay.PLACEMENTS[key]
        where = m.placed(x, y, z, yaw)
        info = frames.get(asset, {})
        local = []
        if sub == "pocket_*":
            seats = info.get("pico_seats") or info.get("tripler_seats")
            local = list(seats.values())
        elif sub == "slot_*":                                    # 네스트 트레이에 꽂힌 Tripler 의 슬롯 (소켓 윗면)
            local = list(info["slots"].values())
        elif asset == "assembly_hood":
            local = [info["place_point"]]
        elif asset == "scrap_bin":
            local = [[0, 0, d.SCRAP_BIN[2] + 30]]
        elif asset == "depanel_nest":
            local = [[*d.pn_unit_center(r, c), d.PICO_T] for r in range(d.PN_ROWS) for c in range(d.PN_COLS)] + \
                    [[fx, fy, d.PICO_T] for fx, fy in d.PN_FRAME_PICK]
        out = []
        for p in local:
            v = where * cq.Location(cq.Vector(*p))
            out.append(v.toTuple()[0])
        return out

    # v5 노트의 방법: 도구를 아래로 세운 자세에서 "가장 먼 점까지 수평 거리 / 그 높이의 한계". 접근 높이(30 mm 위)에서도 본다
    #   AMR 의 닿지 않는 포켓(예비)은 닿지 않아야 정상이다 (닿는다고 나오면 배치 값이나 계산이 바뀐 것)
    for rb, key, sub in lay.REACH_TARGETS:
        pts = points(key, sub)
        worst = max(pts, key=lambda q: lay.reach_ratio(rb, *q))
        rx, ry = lay.ROBOT_A if rb == "A" else lay.ROBOT_B
        dist = ((worst[0] - rx) ** 2 + (worst[1] - ry) ** 2) ** 0.5
        ratio, ratio_up = lay.reach_ratio(rb, *worst), lay.reach_ratio(rb, worst[0], worst[1], worst[2] + lay.APPROACH_UP)
        spare = any(key.endswith("_" + s) for s in lay.AMR_UNREACHABLE)
        text = f"가장 먼 점 {dist:.0f} mm, 한계 {lay.reach_limit(rb, worst[2]):.0f} mm, 비율 {ratio:.2f} (30 mm 위 {ratio_up:.2f})"
        if spare:
            check(f"로봇 {rb} -> {key} (예비: 닿지 않아야 한다)", ratio > 1.0, text)
        else:
            check(f"로봇 {rb} -> {key}", ratio <= lay.REACH_RATIO_OK, text + f", 기준 {lay.REACH_RATIO_OK}")


def main():
    header = m.make_picow_header()
    tripler = m.make_tripler()
    panel = m.make_panel()
    wh = pico_with_header()

    # ---- 1. Tripler 에 Pico WH 3 장 꽂기 ----
    tr = compound(tripler)
    seated = [compound(wh, pico_loc(d.tr_slot_pico_origin(s))) for s in range(d.TR_SLOT_COUNT)]
    for s, c in enumerate(seated):
        check_overlap(f"Tripler 슬롯 {s} 에 끝까지 꽂은 Pico WH vs Tripler", c, tr)
    pin_tip = d.TR_SEAT_PICO_TOP_Z + d.PICO_BOTTOM_WITH_HEADER
    check("핀이 소켓에 들어간 깊이", abs((d.FH_H - pin_tip) - d.TR_INSERT_DEPTH) < 1e-6,
          f"{d.FH_H - pin_tip:.2f} mm (설정 {d.TR_INSERT_DEPTH}), 핀 끝과 구멍 바닥 사이 {pin_tip - (d.FH_H - d.FH_HOLE_DEPTH):.2f} mm")
    clear = (d.FH_HOLE - d.MH_PIN) / 2
    hdr = compound(header, pico_loc((d.tr_slot_x(1) + clear * 0.9, 0, d.TR_SEAT_PICO_ORIGIN_Z)))
    check_overlap(f"헤더를 x 로 {clear * 0.9:.3f} mm 어긋나게 꽂아도 (구멍 여유 {clear:.2f} 안)", hdr, tr)
    hdr = compound(header, pico_loc((d.tr_slot_x(1) + 0.3, 0, d.TR_SEAT_PICO_ORIGIN_Z)))
    check_overlap("헤더를 x 로 0.30 mm 어긋나게 꽂으면 핀이 소켓에 걸린다", hdr, tr, expect_zero=False)
    appr = compound(wh, pico_loc((d.tr_slot_x(0), 0, d.TR_APPROACH_Z)))
    check_overlap("접근 자세(핀 끝이 소켓 위 5 mm)의 Pico WH vs Tripler", appr, tr)
    check_overlap("슬롯 0 과 슬롯 1 의 Pico WH 끼리", seated[0], seated[1])

    # ---- 2. 패널 ----
    pn = compound(panel)
    units = []
    for r in range(d.PN_ROWS):
        for c in range(d.PN_COLS):
            u = d.pn_unit_index(r, c)
            x, y = d.pn_unit_center(r, c)
            units.append(compound(pico_with_header(d.DEMO_UNITS[u]), pico_loc((x, y, -d.PICO_T / 2))))
    allunits = cq.Compound.makeCompound(units)
    check_overlap("패널 프레임 + 탭 vs 유닛 6 장 (데모 보드, 헤더 포함)", pn, allunits)
    check_overlap("유닛 0 과 유닛 1 (이웃)", units[0], units[1])
    check_overlap("유닛 0 과 유닛 3 (마주 보는 행, USB 가 홈 쪽)", units[0], units[3])

    # 패스 라인(z = 0) 위에 놓인 패널 = 패널 윗면이 z = 0.96
    on_line = loc(0, 0, d.PICO_T)
    pn_line = cq.Compound.makeCompound([pn.moved(on_line), allunits.moved(on_line)])
    bb = pn_line.BoundingBox()
    for name, length in d.RL_MODULES.items():
        rail, _ = m.make_rail_module(name, length)
        check_overlap(f"패스 라인 위 패널(유닛 포함) vs 에지 레일 {name}", pn_line, compound(rail))
    support = d.PN_SIZE[1] / 2 - d.RL_BELT_IN
    check("벨트가 받치는 패널 가장자리 폭", 2.0 <= support <= d.PN_RAIL,
          f"{support:.1f} mm (레일 여백 {d.PN_RAIL}), 가이드 옆 틈 {d.RL_GUIDE_IN - d.PN_SIZE[1] / 2:.1f} mm")
    car, base, _ = m.make_shuttle()
    check_overlap("셔틀 캐리어 위 패널 vs 캐리어", pn_line, compound(car))

    # 커팅 박스 입구: 레일 몸통 + 패널이 지나가는 단면
    ow, oh, oz = d.CB_OPENING
    rail_top = d.RL_GUIDE_H
    need = (max(d.RL_OUT, bb.ymax), min(d.RL_BODY_BOTTOM, bb.zmin), max(rail_top, bb.zmax))
    ok = need[0] < ow / 2 and need[1] > oz and need[2] < oz + oh
    check("커팅 박스 입구로 레일과 패널이 지나간다", ok,
          f"필요 y ±{need[0]:.1f} / z {need[1]:.1f} ~ {need[2]:.1f}, 입구 y ±{ow / 2:.1f} / z {oz:.1f} ~ {oz + oh:.1f}")
    rail, _ = m.make_rail_module("lane_cut", d.RL_MODULES["lane_cut"])
    cb, _ = m.make_cutting_box()
    check_overlap("레일 lane_cut (가운데에 박스) vs 커팅 박스 벽", compound(rail).moved(loc()), compound(cb))

    # 픽업 스테이션: 지지 지그 (윗면 = 패널 아랫면 = z 0)
    nest = compound(m.make_depanel_nest())
    check_overlap("올라온 지지 지그 vs 패널 + 유닛 (헤더가 홈에 들어간다)", nest, pn_line)
    check("지지 지그가 레일 사이로 올라온다", d.NJ_SIZE[1] / 2 < d.RL_BELT_IN - 1.0,
          f"지그 y ±{d.NJ_SIZE[1] / 2}, 레일 몸통 안쪽 ±{d.RL_BELT_IN - 1.0}")
    for side in (-1, 1):
        jaw, _ = m.make_clamp_jaw(), None
        rot = cq.Location(cq.Vector(side * d.PN_SIZE[0] / 2, 0, d.PICO_T / 2), cq.Vector(0, 0, 1), 0 if side < 0 else 180)
        check_overlap(f"닫힌 클램프 ({'-x' if side < 0 else '+x'} 쪽) vs 패널", compound(jaw, rot), pn_line)

    # 스크랩함, AOI 카메라 범위
    x, y, h, t = d.SCRAP_BIN
    check("빈 프레임이 스크랩함에 눕혀 들어간다", d.PN_SIZE[0] < x - 2 * t and d.PN_SIZE[1] < y - 2 * t,
          f"프레임 {d.PN_SIZE[0]} x {d.PN_SIZE[1]}, 안쪽 {x - 2 * t} x {y - 2 * t}")
    view = (227.0, 170.0)                                        # 지금 검사 카메라 (cell_config: 0.26 m 높이, 24 mm 렌즈)
    check("패널이 지금 AOI 카메라 한 장에 들어간다", d.PN_SIZE[0] < view[0] and d.PN_SIZE[1] < view[1],
          f"패널 {d.PN_SIZE[0]} x {d.PN_SIZE[1]}, 카메라 범위 {view[0]} x {view[1]} (가로 = 이송 방향)")

    # ---- 3. 트레이 / 버퍼 ----
    for name in d.PICO_TRAYS:
        part, info = m.make_pico_tray(name)
        tray = compound(part)
        boards = [compound(wh, pico_loc(seat)) for seat in info["pico_seats"].values()]
        check_overlap(f"{name} 포켓 {len(boards)} 개에 Pico WH", tray, cq.Compound.makeCompound(boards))
    asm = m.Part("tripler_with_3")
    asm.add_part(tripler, "tripler", cq.Location())
    for s in range(d.TR_SLOT_COUNT):
        asm.add_part(wh, f"pico_{s}", pico_loc(d.tr_slot_pico_origin(s)))
    for name in d.TRIPLER_TRAYS:
        part, info = m.make_tripler_tray(name)
        filled = asm if name != "tripler_nest_tray" else tripler   # 네스트 트레이 = 빈 Tripler (핀이 구멍에), 완제품 트레이 = 완성 조립체
        what = "완성 조립체" if filled is asm else "빈 Tripler"
        objs = [compound(filled, loc(*seat)) for seat in info["tripler_seats"].values()]
        check_overlap(f"{name} 포켓에 {what}", compound(part), cq.Compound.makeCompound(objs))
    # 네스트 트레이의 위치 결정 핀 (조립 지그를 대신한다): 어긋나게 놓으면 핀에 걸려야 한다
    nest, ninfo = m.make_tripler_tray("tripler_nest_tray")
    if ninfo.get("edited"):
        seat = list(ninfo["tripler_seats"]["pocket_0"])
        seat[0] += 0.3
        check_overlap("Tripler 를 네스트 트레이에서 x 로 0.3 mm 어긋나게 놓으면 핀에 걸린다", compound(nest), compound(tripler, loc(*seat)),
                      expect_zero=False)
    else:
        check("네스트 트레이 형상 (edited/tripler_nest_tray.step)", False, "파일이 없어 핀 없는 형상으로 만들었다")
    # 로봇 B 가 완성 조립체를 넣을 완제품 트레이: 조립체 맨 위가 트레이 윗면 위로 얼마나 나오나 (참고값)
    ptray, pinfo = m.make_tripler_tray("product_tray")
    full = cq.Compound.makeCompound([compound(asm, loc(*seat_)) for seat_ in pinfo["tripler_seats"].values()])
    top = max(sol.BoundingBox().zmax for sol in full.Solids())
    check("완제품 트레이에 놓은 조립체의 높이", top > 0, f"조립체 맨 위가 트레이 윗면 위 {top:.2f} mm (트레이는 쌓지 않는다)")

    check_layout(header, tripler, panel)

    fails = [r for r in results if not r[1]]
    print(f"\n결과: {len(results) - len(fails)}/{len(results)} PASS")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
