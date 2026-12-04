"""AMR 의 한 줄을 미리 채운 채로 시작한다 (2026-12-02 밤 사용자 요청. 2026-12-03 부터 기본은 뒷줄 r1)
    v4 (2026-12-03 저녁): 줄 = AMR. r0 = AMR 1 (수리 트레이 4), r1 = AMR 2 (완제품 트레이 4). 1 차에는 로봇이 채우지 않아 미리 채워 둔다

    뒷줄 (r1) 은 로봇 팔이 닿지 않아 시연 전에 미리 채운다 (회전 원판을 없앴다). 로봇은 앞줄 (r0) 만 채운다
    수리 가능 보드 n_repair 장 -> 그 줄 REPAIR 트레이 (c0 포켓 6 개 -> c1)
    조립된 Tripler n_product 개 (Tripler + 정상 보드 3 장) -> 그 줄 완제품 트레이 (c2 pocket_0, pocket_1 -> c3)

    보드 ID 는 팀 약속 형식 "<패널>-<유닛>" 을 지키려고 "이전 작업분" 패널 1, 2, ... 로 매긴다 (정상 보드 먼저, 그다음 수리 보드).
    라인의 새 패널은 그다음 번호부터 (run_scene_v4 가 line.next_id 를 옮긴다). 조립체 ID 는 1 ~ n_product, 로봇 B 는 그다음 번호부터.
    미리 채운 것은 사건(unit_placed / assembly_placed 등)을 내지 않는다. S2 의 포켓, 반출 / 구역 하역 사건의 items 에는 나온다.
"""

import numpy as np
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics

import cell_config_v4 as cfg
import smt_robot

smt = cfg.smt
MM = 0.001


def _quat_of_yaw(yaw_deg):
    h = np.radians(yaw_deg) / 2.0
    return Gf.Quatd(float(np.cos(h)), 0.0, 0.0, float(np.sin(h)))


def _make_unit(stage, path, board, pos, quat, board_id, disposition):
    """떼어 낸 유닛과 같은 prim (smt_line._split 와 같은 구성: 강체 + 상자 충돌이 든 보드 에셋 + 헤더 그림)"""
    kind = cfg.kind_of_label(board)
    x = UsdGeom.Xform.Define(stage, path)
    x.GetPrim().GetReferences().AddReference(str(cfg.PCB_USD_DIR / kind / f"{board}.usd"))
    x.ClearXformOpOrder()
    x.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*[float(v) for v in pos]))
    x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(quat)
    origin = Gf.Vec3d(*cfg.PCB_STEP_ORIGIN_MM) * MM
    h = UsdGeom.Xform.Define(stage, path + "/header")
    h.AddTranslateOp().Set(-origin)
    hv = UsdGeom.Xform.Define(stage, path + "/header/visual")
    hv.GetPrim().GetReferences().AddReference(str(cfg.SMT_ASSET_DIR / "picow_header" / "picow_header.usd"), Sdf.Path("/picow_header/visual"))
    x.GetPrim().SetCustomDataByKey("smt_board_id", board_id)
    x.GetPrim().SetCustomDataByKey("smt_disposition", disposition)
    x.GetPrim().SetCustomDataByKey("smt_prefilled", True)
    return path


def _make_tripler(stage, path, pos, quat):
    """pos: 월드 좌표. 부모(/World/SMT)는 셀 원점으로 옮겨져 있어서 부모 좌표로 바꿔 넣는다"""
    x = UsdGeom.Xform.Define(stage, path)
    x.GetPrim().GetReferences().AddReference(str(cfg.SMT_ASSET_DIR / "tripler" / "tripler.usd"))
    x.ClearXformOpOrder()
    local = smt_robot.world_matrix(stage, str(x.GetPrim().GetParent().GetPath())).GetInverse().Transform(Gf.Vec3d(*[float(v) for v in pos]))
    x.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(local)
    x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(quat)
    prim = x.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(prim)
    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(cfg.SMT_MASS["tripler"])
    PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateSleepThresholdAttr(0.0)
    prim.SetCustomDataByKey("smt_prefilled", True)
    return path


def capacity(frames, row="r1"):
    """그 줄의 (수리 포켓 수, 완제품 포켓 수)"""
    rep = sum(len(frames[k]["pico_seats"]) for s, r, c, k, x, y in smt.amr_slots() if k == "amr_repair_tray" and s.startswith(row))
    prod = sum(len(frames["product_tray"]["tripler_seats"]) for s, r, c, k, x, y in smt.amr_slots() if k == "product_tray" and s.startswith(row))
    return rep, prod


def prefill_amr(stage, book, frames, products, repair_boards, ok_boards, n_repair, n_product, first_panel=1, row="r1", asm_start=1):
    """repair_boards / ok_boards: 고를 보드 이름을 하나씩 돌려주는 함수 (호출마다 하나). row: 채울 줄 (기본 뒷줄 r1).
    first_panel / asm_start: 보드 ID 의 패널 번호, 조립체 번호를 여기서부터 (두 줄을 차례로 채울 때 이어서 매긴다).
    결과: dict(next_panel, assemblies (마지막 조립체 번호), repair, product, row)"""
    cap_r, cap_p = capacity(frames, row)
    if not (0 <= n_repair <= cap_r and 0 <= n_product <= cap_p):
        raise ValueError(f"미리 채울 수: 수리 0 ~ {cap_r}, 완제품 0 ~ {cap_p} (받은 값 {n_repair}, {n_product})")
    ids = []                                                      # (패널, 유닛) 을 차례로
    total = 3 * n_product + n_repair
    for k in range(total):
        ids.append((first_panel + k // 6, k % 6))
    next_panel = first_panel + (total + 5) // 6 if total else first_panel
    it = iter(ids)
    out = dict(next_panel=next_panel, assemblies=asm_start + n_product - 1, repair=[], product=[], row=row)

    # ---------- 조립된 Tripler -> 완제품 트레이
    seats = [(sl, pk) for sl, r, c, k, x, y in sorted(smt.amr_slots()) if k == "product_tray" and sl.startswith(row)
             for pk in sorted(frames["product_tray"]["tripler_seats"])]
    for n in range(asm_start, asm_start + n_product):
        slot, pocket = seats[n - asm_start]
        tray = smt_robot.amr_tray_path(slot)
        existing = smt_robot.triplers_of(stage, tray).get(pocket)   # v4 3 차: 씬에 조립판 (빈 Tripler) 이 이미 있으면 거기에 꽂는다
        if existing:
            tripler = existing
            tm = smt_robot.world_matrix(stage, tripler)
            r = tm.ExtractRotationMatrix()
            quat = _quat_of_yaw(float(np.degrees(np.arctan2(r[0][1], r[0][0]))))
        else:
            m = smt_robot.world_matrix(stage, tray)
            p = m.Transform(Gf.Vec3d(*[v * MM for v in frames["product_tray"]["tripler_seats"][pocket]]))
            r = m.ExtractRotationMatrix()
            yaw = float(np.degrees(np.arctan2(r[0][1], r[0][0])))
            quat = _quat_of_yaw(yaw)
            pos = (p[0], p[1], p[2] + smt_robot.PRODUCT_RELEASE_GAP)
            tripler = _make_tripler(stage, f"{cfg.SMT_PRIM}/tripler_pre{n}", pos, quat)
            tm = Gf.Matrix4d().SetRotate(quat) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(*pos))
        boards = {}
        for k in sorted(smt_robot.SLOT_ORDER):
            pid, ui = next(it)
            board_id = f"{pid}-{ui}"
            local = [v * MM for v in frames["tripler"]["slots"][f"slot_{k}"]["pico_origin"]]
            upos = tm.Transform(Gf.Vec3d(*local))
            unit = _make_unit(stage, f"{cfg.SMT_PANELS_PRIM}/Unit_{pid}_{ui}", ok_boards(), upos, quat, board_id, "OK")
            smt_robot.make_fixed_joint(stage, f"{cfg.SMT_PRIM}_Joints/PRE_{n}_slot{k}", tripler, unit, Gf.Matrix4d().SetTranslate(Gf.Vec3d(*local)))
            boards[k] = board_id
        products[(slot, pocket)] = f"asm-{n}"
        if not existing:
            smt_robot.add_content(tray, tripler)
        out["product"].append(dict(assembly_id=n, slot=slot, pocket=pocket, boards=[boards[k] for k in sorted(boards)], tripler=tripler, tray=tray))

    # ---------- 수리 가능 보드 -> REPAIR 트레이 (그 줄의 c0 -> c1, 포켓 이름 순)
    rep_seats = [(smt_robot.amr_tray_path(s), k, s, pk) for s, r, c, k, x, y in sorted(smt.amr_slots()) if k == "amr_repair_tray" and s.startswith(row)
                 for pk in sorted(frames[k]["pico_seats"])]
    # 5 차 (2026-12-04, 사용자 "빈 PCB 공간을 양쪽이 아니라 가운데 트레이에"): 양 끝 트레이 (c0, c3) 를 먼저 채우고, 가운데 (c1, c2) 는 번갈아 채운다
    #   -> 수리 20 장이면 빈칸 4 개가 c1, c2 에 2 개씩 남는다 (스카라 A 가 레일을 덜 움직인다)
    _cols = sorted({sl[-1] for _, _, sl, _ in rep_seats})
    _ends = {_cols[0], _cols[-1]} if len(_cols) > 2 else set()
    _end_seats = [t for t in rep_seats if t[2][-1] in _ends]
    _mid = [[t for t in rep_seats if t[2][-1] == c] for c in _cols if c not in _ends]
    _mid_seats = [t for grp in zip(*_mid) for t in grp] if _mid else []
    rep_seats = _end_seats + _mid_seats
    for tray, asset, slot, pocket in rep_seats[:n_repair]:
        pos, yaw = book.seat(tray, asset, pocket)
        pid, ui = next(it)
        board_id = f"{pid}-{ui}"
        board = repair_boards()
        unit = _make_unit(stage, f"{cfg.SMT_PANELS_PRIM}/Unit_{pid}_{ui}", board, (pos[0], pos[1], pos[2] + 0.001), _quat_of_yaw(yaw), board_id, "REPAIR")
        book.fill(tray, pocket, board_id, unit)                   # AMR 트레이 내용물로도 묶인다 (구역에서 트레이째 옮길 때)
        out["repair"].append(dict(board_id=board_id, board=board, slot=slot, pocket=pocket, tray=tray, prim=unit))
    return out
