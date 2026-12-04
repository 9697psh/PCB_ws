"""[미니 SMT 셀] AMR 스테이션: 시나리오 14 (AMR 반출), 구역 하역의 연결

    14  AMR 도킹, 트레이 블록과 트레이의 제자리 / 잠금이 확인되고 두 로봇이 AMR 위에서 물러나 있으면 AMR 이 완제품과 NG / REPAIR 보드를 반출한다

누가 무엇을 하나
    셀 (이 파일, Isaac 안)        출발 조건을 보고 순회를 요청한다. AMR 이 없는 동안 AMR 트레이 블록 구역을 잡고 있다 (로봇은 들어오지 못한다)
                                  구역에 서면 갠트리(smt_zone.ZoneUnloader) 로 트레이를 바꾸고, 끝나면 순회 노드에 알린다
    순회 노드 (nav/amr_trip_test.py --serve, Nav2 쪽)   요청을 받아 구역을 돌고 후진 도킹으로 돌아온다

    /amr/tour_request   std_msgs/String (JSON)  셀 -> 순회 노드   반출 {"trip": 1, "zones": [...]}
    /amr/tour_status    std_msgs/String (JSON)  순회 노드 -> 셀   {"trip": 1, "kind": "tour", "state": "accepted" | "step" | "done" | "failed", "step": "enter:shipping", "ok": true}
    /amr/zone_status    std_msgs/String (JSON)  셀 -> 순회 노드   {"trip": 1, "zone": "shipping", "state": "done", "ok": true}  (구역 하역이 끝났다: 순회 노드가 다음 구역으로 간다)

v4 (2026-12-03 저녁): AMR 2 대. 스테이션도 AMR 마다 하나 (unit = cfg.AMR_UNITS 의 이름). 토픽은 /<topic>/... (amr1 = /amr, amr2 = /amr2)
    amr1: 수리 트레이 4 장 (r0c0 ~ r0c3) -> 수리 가능 구역.  amr2: 완제품 트레이 4 장 (r1c0 ~ r1c3) -> 조립 완료 구역
    반출 full: 그 AMR 의 트레이가 모두 차면. 교차점 (AMR 2 의 남북 길 x AMR 1 의 동서 길) 은 Traffic 이 한 대씩만 들여보낸다
예전 (v3): 로봇 쪽 줄 (r0) 만 쓴다. 먼 줄 (r1) 은 팔이 닿지 않아 시연 전에 미리 채운다 (smt_prefill, cfg.AMR_PREFILL)
    반출 full: 로봇 쪽 줄의 트레이가 모두 (수리 + 완제품) 차면 (2026-12-03 부터. 그 전에는 어느 한 종류가 차거나 작업이 끝나면)
    가위 리프트 (2026-12-02 밤): 떠나기 전에 가장 낮은 자리로 내리고 (lowering), 돌아와 도킹하면 작업 높이로 올린다 (raising)
    (회전 원판은 2026-12-03 에 없앴다. 그 전의 AMR 180 deg 회전도 12-02 밤에 없앴다)

출발 조건: 도킹해 있다 + 블록과 트레이가 제자리 + 잠겨 있다 + 두 팔이 AMR 위에 없다 (구역 잠금이 비어 있다) + 실은 것이 있다
돌아온 것은 순회 노드의 말이 아니라 AMR 의 실제 자리로 확인한다 (정차 자리에서 3 cm / 2 deg 안에 1 초 동안 서 있다)
"""

import json
import time

import numpy as np

import cell_config_v4 as cfg
import smt_lift
import smt_robot

smt = cfg.smt
DOCK_POS_TOL, DOCK_YAW_TOL = 0.03, 2.0          # 도킹으로 보는 범위 (m, deg). 로봇이 놓는 조건(amr_tray_ready)과 같다
DOCK_SETTLE = 1.0                               # 그 범위 안에 이만큼 서 있어야 도킹으로 본다 (초)
AWAY_DISTANCE = 0.30                            # 정차 자리에서 이만큼 벗어나면 출발한 것으로 본다 (m)
ZONE_TOL = 0.15                                 # 구역 정차 자리에 선 것으로 보는 범위 (m)
NO_DRIVER_TIMEOUT = 20.0                        # 요청한 뒤 이 시간 안에 움직이지 않으면 순회 노드가 없는 것으로 본다 (시뮬레이션 초)
ZONE_OF_KIND = {"amr_repair_tray": "repair", "product_tray": "shipping"}   # 트레이 종류 -> 내리는 구역 (2026-12-02: NG 트레이와 불량 구역을 없앴다)
KIND_OF_ZONE = {z: k for k, z in ZONE_OF_KIND.items()}


class AmrStation:
    """AMR 트레이 블록의 상태와 반출 / 회전. products: {(슬롯, 포켓): 조립체 ID} (로봇 B 가 채운다)"""

    def __init__(self, stage, book, zones, log, products, ros=True, now=lambda: 0.0, unit="amr1"):
        self.stage, self.book, self.zones, self.products, self.now = stage, book, zones, products, now
        self.name, self.u = unit, cfg.AMR_UNITS[unit]
        self.label = self.u["label"]
        self.log = lambda msg: log(msg if msg.startswith(self.label) else (msg.replace("AMR", self.label, 1) if msg.startswith("AMR") else f"{self.label}: {msg}"))
        self.zone_key = self.u["zone_key"]       # 로봇이 이 AMR 블록에 들어갈 때 잡는 구역 이름 (amr2 = 로봇 B 의 "amr_block")
        self.state = "docked"                    # docked / lowering (떠나기 전 리프트 내림) / requested / away / raising (도킹 뒤 리프트 올림) / no_driver
        self.lift = smt_lift.LiftTable(stage, self.log, unit)    # 가위 리프트: 떠나기 전에 내리고 도킹하면 올린다
        self.trip = 0                            # 반출 번호 (shipment_id)
        self.trips = []                          # 반출 이력
        self.shipped = set()                     # 이미 한 번 싣고 나갔던 것 (보드 ID, 조립체 ID): 새로 실은 것이 있는지 볼 때 쓴다
        self._t_request = self._t_in_dock = None
        self._zone_now = None
        self._zone_go_ok = set()                 # 순회 노드가 go:<구역> 을 끝냈다고 알린 구역 (이번 반출)
        self._unloading = None                   # 지금 하역 중인 구역
        self.status_msgs = []
        self.driver_ready = False                # 순회 노드가 "ready" 를 알렸다 (Nav2 가 켜졌다)
        self.emit = None                         # 사건을 내는 함수 (ROS 연결 층이 넣는다): emit("amr", 종류, **칸)
        self.unloader = None                     # smt_zone.ZoneUnloader (run_scene_v4 가 넣는다). 없으면 구역에서 내리지 않고 바로 다음 구역으로
        self.on_return = None                    # 반출에서 돌아와 도킹했을 때 부르는 함수 (지금은 쓰지 않는다. Tripler 보충은 셀 옆 재고에서: smt_zone.TriplerSupply)
        self.node = self.pub = self.zone_pub = None
        for slot in self.u["slots"]:
            prim = stage.GetPrimAtPath(smt_robot.amr_tray_path(slot))
            smt_robot.AMR["tray_id"][slot] = prim.GetCustomDataByKey("tray_id") if prim else None
        if ros:
            import rclpy
            from std_msgs.msg import String

            self._rclpy, self._String = rclpy, String
            if not rclpy.ok():
                rclpy.init()
            t = self.u["topic"]
            self.node = rclpy.create_node(f"smt_{unit}_station")
            self.pub = self.node.create_publisher(String, f"/{t}/tour_request", 10)
            self.zone_pub = self.node.create_publisher(String, f"/{t}/zone_status", 10)
            self.node.create_subscription(String, f"/{t}/tour_status", self._on_status, 10)

    # ---------- 상태 ----------
    @property
    def near_row(self):
        return smt_robot.AMR["near_row"]

    def pose(self):
        return smt_robot.pose_of(self.stage, self.u["base_link"])

    def dock_error(self):
        """정차 자리에서 벗어난 거리 (m) 와 방향 (deg)"""
        pos, yaw = self.pose()
        d = self.u["dock"]
        return float(np.hypot(pos[0] - d[0], pos[1] - d[1])), abs(smt_robot.half_turn(yaw - d[2]))

    def is_docked(self):
        d, a = self.dock_error()
        return self.state == "docked" and d <= DOCK_POS_TOL and a <= DOCK_YAW_TOL

    def slots(self, kind=None, near_only=True):
        """트레이 자리. kind: "ng" / "repair" / "product". near_only: 로봇 쪽 줄만 (v3)"""
        return [slot for slot, r, c, k, x, y in smt.amr_slots()
                if slot in self.u["slots"] and slot not in smt.AMR_UNREACHABLE and (kind is None or smt.AMR_KIND_NAME[k] == kind)
                and (not near_only or smt_robot.amr_near(slot))]

    def trays_ready(self):
        """블록과 트레이 8 장이 모두 제자리에 잠겨 있는가: (True / False, 까닭)"""
        for slot in self.slots(near_only=False):
            ok, why = smt_robot.amr_tray_ready(self.stage, smt_robot.amr_tray_path(slot), slot)
            if not ok:
                return False, f"{slot}: {why}"
        return True, ""

    def locked(self):
        """블록과 트레이 잠금이 모두 걸려 있는가 (구역에서 트레이를 바꾸는 동안 false)"""
        for joint in [f"{self.u['tray_root']}/BlockLock"] + [smt_robot.AMR["lock"][s] for s in self.u["slots"]]:
            prim = self.stage.GetPrimAtPath(joint)
            if not prim or prim.GetAttribute("physics:jointEnabled").Get() is False:
                return False
        return True

    def robots_clear(self):
        # 팔이 AMR 위에 없고, AMR 에 놓으려고 물건을 든 채 기다리는 팔도 없다 (있으면 그 팔이 놓은 뒤에 떠난다)
        return self.zones.owner.get(self.zone_key) in (None, "AMR") and not getattr(self.zones, "waiting", {}).get(self.zone_key)

    def _slot_items(self, slot):
        """그 자리 트레이에 실린 것 [(포켓 이름, ID)]"""
        kind = [k for s, r, c, k, x, y in smt.amr_slots() if s == slot][0]
        if kind == "product_tray":
            return [(pk, aid) for (s, pk), aid in sorted(self.products.items()) if s == slot]
        return [(pk, bid) for pk, bid, prim in self.book.filled(smt_robot.amr_tray_path(slot))]

    def loaded(self):
        """지금 AMR 에 실린 것: {구역: [보드 ID 또는 조립체 ID]}"""
        out = {}
        for slot, r, c, kind, x, y in smt.amr_slots():
            if slot not in self.u["slots"]:
                continue
            items = [i for pk, i in self._slot_items(slot)]
            if items:
                out.setdefault(ZONE_OF_KIND[kind], []).extend(items)
        return out

    def new_load(self):
        """지난 반출 뒤에 새로 실은 것"""
        return [i for items in self.loaded().values() for i in items if i not in self.shipped]

    def full_kinds(self):
        """로봇 쪽 줄에서 자리가 다 찬 종류 (그 종류는 더 실을 수 없다)"""
        full = []
        for kind in ("repair", "product"):
            pockets = used = 0
            for slot in self.slots(kind):
                asset = {"ng": "amr_ng_tray", "repair": "amr_repair_tray", "product": "product_tray"}[kind]
                pockets += len(self.book.frames[asset]["tripler_seats" if kind == "product" else "pico_seats"])
                used += len(self._slot_items(slot))
            if pockets and used >= pockets:
                full.append(kind)
        return full

    # ---------- 반출 / 회전 ----------
    def can_depart(self):
        """출발해도 되는가: (True / False, 까닭)"""
        if self.state != "docked":
            return False, f"AMR 이 자리에 없다 ({self.state})"
        d, a = self.dock_error()
        if d > DOCK_POS_TOL or a > DOCK_YAW_TOL:
            return False, f"도킹 전 (자리에서 {d * 1000:.0f} mm, {a:.1f} deg)"
        ok, why = self.trays_ready()
        if not ok:
            return False, why
        if not self.robots_clear():
            return False, f"로봇 {self.zones.owner.get(self.zone_key)} 가 AMR 위에 있다"
        if not self.loaded():
            return False, "실은 것이 없다"
        if self.pub is None:
            return False, "ROS 가 꺼져 있다 (--no-ros)"
        return True, ""

    def _ev(self, kind, **data):
        if self.emit:
            self.emit("amr", kind, **data)

    def items(self):
        """실린 것: [{"slot", "pocket" (0 부터의 순번), "item_id", "tray_id"}]"""
        out = []
        for slot, r, c, kind, x, y in smt.amr_slots():
            if slot not in self.u["slots"]:
                continue
            names = sorted(self.book.frames[kind]["tripler_seats" if kind == "product_tray" else "pico_seats"])
            out += [dict(slot=slot, pocket=names.index(pk), item_id=i, tray_id=smt_robot.AMR["tray_id"].get(slot)) for pk, i in self._slot_items(slot)]
        return out

    def contract_state(self):
        """팀 약속(S2)의 AMR 상태 이름: docked / departing / away / unloading / returning / arriving. 리프트 내리는 중은 departing, 올리는 중은 arriving"""
        if self.state == "raising":
            return "arriving"
        if self.state in ("docked", "no_driver"):
            return "docked"
        if self.state in ("requested", "lowering"):
            return "departing"
        trip = self.trips[-1]
        if self._unloading or self._zone_now:
            return "unloading"
        if len(trip["visited"]) >= len(trip["zones"]):
            return "arriving" if self.dock_error()[0] < 1.5 else "returning"
        return "away"

    def _publish(self, topic_pub, data):
        msg = self._String()
        msg.data = json.dumps(data)
        topic_pub.publish(msg)

    def depart(self, reason, code="manual"):
        """반출을 요청한다. 조건이 안 맞으면 거부하고 까닭을 돌려준다. code: 팀 약속의 까닭 (full / job_end / manual)"""
        ok, why = self.can_depart()
        if not ok:
            self._ev("amr_refused", reason=why)
            return False, why
        load = self.loaded()
        order = [z for z in ("shipping", "repair") if z in load]      # 실은 것이 있는 구역만. 라인 자리 정면(repair)이 마지막
        self.zones.acquire(self.zone_key, "AMR")                  # AMR 이 돌아올 때까지 로봇은 AMR 쪽에 들어오지 못한다
        self.trip += 1
        self.trips.append(dict(trip=self.trip, reason=reason, zones=order, load=load, requested=round(self.now(), 2), visited=[], state="requested",
                               items=self.items(), unloaded=[]))
        self._zone_go_ok = set()
        self._ev("ship_requested", shipment_id=self.trip, reason=code)
        try:
            import smt_perf
            smt_perf.mark("amr_full", amr=self.name, code=code)
        except Exception:
            pass
        self.state, self._t_request, self._t_in_dock = "lowering", self.now(), None
        self.lift.go(True, self.now())                            # 가위 리프트를 내린 뒤 순회 노드에 요청한다 (step)
        self.log(f"AMR 반출 요청 {self.trip} ({reason}): " + ", ".join(f"{z} {len(v)} 개" for z, v in load.items()) + f" -> 구역 순서 {order}")
        return True, ""

    def auto_depart(self, job_done):
        """출발할 때가 됐으면 요청한다. 2026-12-03 (사용자 결정): 트레이가 모두 찼을 때만 떠난다 (v4: 그 AMR 의 트레이 4 장).
        job_done (라인과 두 로봇의 일이 끝남) 으로는 떠나지 않는다 (예전 "작업 끝" 반출). 손으로 보내려면 S12 (--ros)"""
        if self.state != "docked" or not self.new_load():
            return False
        full = self.full_kinds()
        mine = {smt.AMR_KIND_NAME[self.u["kind"]]}
        if set(full) != mine:
            return False
        ok, why = self.can_depart()                               # 다 찼어도 팔이 아직 AMR 위에 있으면 조용히 기다린다 (거부 사건을 되풀이하지 않는다)
        if ok:
            ok, why = self.depart(f"트레이가 다 참 ({', '.join(sorted(mine))})", "full")
        if not ok and getattr(self, "_last_refusal", None) != why:
            self._last_refusal = why
            self.log(f"AMR 출발 보류: {why}")
        return ok

    def _on_status(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if data.get("state") == "ready":
            self.driver_ready = True
            return
        self.status_msgs.append(data)
        if data.get("state") == "failed":
            self.log(f"순회 노드: {data.get('kind', 'tour')} {data.get('trip')} 실패 ({data.get('step')})")
        step = str(data.get("step", ""))
        if data.get("kind", "tour") == "tour" and data.get("state") == "step" and data.get("ok") and step.split(":")[0] in ("go", "enter"):
            self._zone_go_ok.add(step.split(":", 1)[1])        # go:<구역> (예전) / enter:<구역> (직선 진입, 2026-12-02): 정차 자리에 섰다

    # ---------- 구역 하역 ----------
    def on_zone(self, zone, trip):
        """구역 정차 자리에 섰을 때 (순회 노드가 go:<구역> 을 끝냈다): 갠트리로 그 구역 종류의 트레이를 바꾼다"""
        kind = KIND_OF_ZONE[zone]
        slots = [s for s, r, c, k, x, y in smt.amr_slots() if k == kind and s in self.u["slots"]]
        visit = dict(zone=zone, sim_time=round(self.now(), 2), items=list(trip["load"].get(zone, [])), slots=slots)
        trip["visited"].append(visit)
        self._unloading = zone
        self._ev("tray_locked", locked=False)
        if self.unloader is None:
            self.log(f"AMR 반출 {trip['trip']}: {zone} 구역 정차 (하역 장치 없음: 내리지 않는다)")
            self._zone_done(zone, trip, dict(zone=zone, ok=True, swapped=[], failed=[]))
            return
        self.log(f"AMR 반출 {trip['trip']}: {zone} 구역 정차 -> 갠트리가 트레이 {slots} 를 바꾼다")
        self.unloader.start(zone, slots)

    def _zone_done(self, zone, trip, result):
        visit = next(v for v in trip["visited"] if v["zone"] == zone)
        # 내린 것: 바꾼 자리의 실린 것 (트레이 ID 는 내린 트레이)
        swapped = {s["slot"]: s for s in result.get("swapped", [])}
        items = [it for it in trip["items"] if it["slot"] in swapped]
        for it in items:
            it["tray_id"] = swapped[it["slot"]]["out"]
        for slot in swapped:                                      # 완제품 자리 기록을 비운다 (조립체는 트레이째 구역에 남는다)
            for key in [k for k in self.products if k[0] == slot]:
                del self.products[key]
        visit.update(done=round(self.now(), 2), ok=bool(result.get("ok")), swapped=list(swapped.values()), failed=result.get("failed", []),
                     stock=result.get("stock"))
        trip["unloaded"].append(zone)
        self._unloading = None
        self._ev("tray_locked", locked=self.locked())
        trays = [dict(slot=s["slot"], out=s["out"], **{"in": s["in"]}) for s in swapped.values()]
        self._ev("amr_unloaded", shipment_id=trip["trip"], zone=zone, items=[dict(slot=it["slot"], pocket=it["pocket"], item_id=it["item_id"], tray_id=it["tray_id"]) for it in items],
                 trays=trays)
        for f in result.get("failed", []):
            self._ev("unload_failed", shipment_id=trip["trip"], zone=zone, reason=f["reason"], slot=f.get("slot"))
        if self.zone_pub is not None:
            self._publish(self.zone_pub, dict(trip=trip["trip"], zone=zone, state="done", ok=bool(result.get("ok"))))
        self.log(f"AMR 반출 {trip['trip']}: {zone} 구역 하역 {'끝' if result.get('ok') else '일부 실패'} "
                 f"(바꾼 트레이 {[(s['slot'], s['out'], s['in']) for s in swapped.values()]}, 실패 {[f['reason'] for f in result.get('failed', [])]})")

    # ---------- 물리 한 스텝마다 ----------
    def step(self, dt=1.0 / 60.0):
        """순회 노드의 말을 받고, AMR 의 실제 자리로 상태를 바꾼다"""
        if self.node is not None:
            self._rclpy.spin_once(self.node, timeout_sec=0.0)
        self.lift.step(self.now())
        if self.state in ("docked", "raising", "lowering"):      # 자리에 서 있어야 하는데 밀렸으면 알린다 (2026-12-02 밤: AMR 이 날아간 일)
            d, a = self.dock_error()
            if (d > 0.02 or a > 1.0) and not getattr(self, "_shift_logged", False):
                self._shift_logged = True
                pos, yaw = self.pose()
                bp, by = smt_robot.pose_of(self.stage, self.u["block"])
                self.log(f"AMR 이 도킹 자리에서 밀렸다: {d * 1000:.0f} mm, {a:.1f} deg (상태 {self.state}, 시뮬레이션 {self.now():.2f} 초, "
                         f"차체 {np.round(pos, 3)} yaw {yaw:+.1f}, 블록 {np.round(bp, 3)} yaw {by:+.1f}, 리프트 높이 {self.lift.height() * 1000:.1f} mm)")
            elif d < 0.01 and a < 0.5:
                self._shift_logged = False
        # (v4) 구역 하역 갠트리는 run_scene_v4 가 한 스텝에 한 번 돌린다 (AMR 두 대가 같이 쓴다)
        if self.state in ("docked", "no_driver"):
            return
        now = self.now()
        trip = self.trips[-1]
        d, a = self.dock_error()
        if self.state == "lowering":                              # 리프트를 다 내렸으면 순회 노드에 요청한다
            if not self.lift.busy():
                trip["lowered"] = round(now, 2)
                self._publish(self.pub, dict(trip=self.trip, zones=trip["zones"]))
                trip["last_sent"] = now
                self.state, self._t_request = "requested", now
            return
        if self.state == "raising":                               # 돌아와 도킹한 뒤 리프트를 올리는 중
            if self.lift.busy():
                return
            ok, why = self.trays_ready()
            if ok:
                self.state = trip["state"] = "docked"
                trip["returned"] = round(now, 2)
                trip["dock_error_mm"], trip["dock_yaw_deg"] = round(d * 1000, 1), round(a, 2)
                self.shipped.update(i for items in trip["load"].values() for i in items)
                self.zones.release(self.zone_key, "AMR")
                self._zone_now = None
                self._ev("amr_returned", shipment_id=trip["trip"])
                self._ev("amr_docked")
                self.log(f"AMR 반출 {trip['trip']}: 돌아와 도킹하고 리프트를 올림 (자리에서 {d * 1000:.1f} mm, {a:.2f} deg), "
                         f"들른 구역 {[v['zone'] for v in trip['visited']]}, {trip['returned'] - trip['requested']:.1f} 초")
                if self.on_return:
                    self.on_return()
            elif trip.get("last_tray_check") != why:
                trip["last_tray_check"] = why
                self.log(f"AMR 반출 {trip['trip']}: 리프트를 올렸는데 트레이가 제자리가 아니다 ({why})")
            return
        if self.state == "requested":
            # 순회 노드가 늦게 켜져도 받게 2 초마다 다시 보낸다 (순회 노드는 같은 번호를 한 번만 돈다). 받았다(accepted)거나 움직이면 그만
            accepted = any(m.get("trip") == self.trip and m.get("state") in ("accepted", "step", "done", "failed") for m in self.status_msgs)
            if not accepted and d <= AWAY_DISTANCE and now - trip.get("last_sent", 0.0) >= 2.0:
                trip["last_sent"] = now
                self._publish(self.pub, dict(trip=self.trip, zones=trip["zones"]))
            if d > AWAY_DISTANCE:
                self.state = trip["state"] = "away"
                trip["departed"] = round(now, 2)
                self._ev("amr_departed", shipment_id=trip["trip"], items=trip["items"])
                self.log(f"AMR 반출 {trip['trip']}: 출발")
            elif now - self._t_request > NO_DRIVER_TIMEOUT:
                self._no_driver(trip)
            return
        if self.state == "away":
            pos, _ = self.pose()
            near = next((z for z in trip["zones"] if np.hypot(pos[0] - cfg.AMR_STOPS[z][0], pos[1] - cfg.AMR_STOPS[z][1]) < ZONE_TOL), None)
            if near and near in self._zone_go_ok and near not in [v["zone"] for v in trip["visited"]]:
                self.on_zone(near, trip)
            if self._unloading and self.unloader is not None and not self.unloader.busy(self._unloading) and self.unloader.result_of(self._unloading) is not None:
                self._zone_done(self._unloading, trip, self.unloader.result_of(self._unloading))
            self._zone_now = near
            d, a = self.dock_error()
            if d <= DOCK_POS_TOL and a <= DOCK_YAW_TOL:
                self._t_in_dock = now if self._t_in_dock is None else self._t_in_dock
                if now - self._t_in_dock >= DOCK_SETTLE:          # 자리에 섰다: 리프트를 올린 뒤 (raising) 트레이를 확인하고 도킹으로 본다
                    self.state = "raising"
                    trip["docked_at"] = round(now, 2)
                    self.lift.go(False, now)
            else:
                self._t_in_dock = None

    def _no_driver(self, rec):
        self.state, rec["state"] = "no_driver", "no_driver"
        self.lift.go(False, self.now())                           # 떠나지 못했다: 내린 리프트를 다시 올린다
        self.zones.release(self.zone_key, "AMR")
        self._ev("amr_refused", reason="순회 노드가 없어 AMR 이 움직이지 않음")
        self.log(f"AMR: {NO_DRIVER_TIMEOUT:.0f} 초 동안 움직이지 않는다 (순회 노드가 없다: nav/amr_trip_test.py --serve --amr {self.name}). 출발하지 않고 계속한다")

    def shutdown(self):
        if self.node is not None:
            self.node.destroy_node()


class Traffic:
    """교차점 관제 (v4, 2026-12-03 저녁). 두 AMR 의 길이 엇갈리는 곳 (cfg.AMR_CROSSING) 에 한 대씩만 들여보낸다.

    순회 노드는 교차점을 지나는 구간 (AMR 1: 라인 자리 <-> 남북 통로, AMR 2: 라인 자리 <-> 조립 완료 구역 줄) 을 달리기 전에
    /<topic>/traffic_request {"op": "acquire", "area": "crossing"} 를 보내고 /<topic>/traffic_grant 의 허락을 기다린다.
    다 지나가면 {"op": "release"}. 먼저 온 쪽이 먼저 지나가고 나중 온 쪽은 그 구간 앞 (자기 정차 자리 또는 통로) 에서 선다.
    허락은 1 초마다 다시 보낸다 (메시지를 놓쳐도 된다). 셀은 두 AMR 차체 사이의 가장 가까운 거리를 기록한다 (충돌 확인).
    """

    def __init__(self, stage, log, now, units=None, ros=True):
        self.stage, self.log, self.now = stage, log, now
        self.units = list(units or cfg.AMR_NAMES)
        self.holder = None                       # 교차점을 가진 AMR
        self.queue = []                          # 기다리는 AMR (먼저 온 순)
        self.history = []                        # [{amr, op, t, wait}]
        self._asked = {}                         # AMR -> 요청 시각
        self.min_gap = (float("inf"), None)      # (두 차체 사이 가장 가까운 거리 m, 시각)
        self._last_grant = -1.0
        # 근접 게이트 상태 (AMR 마다): 받은 명령, 받은 벽시계 시각, 마지막으로 보낸 (v, w), 상태 free / slow / stop
        self.gate = {n: dict(cmd=None, t=0.0, out=(0.0, 0.0), state="free", pub=None) for n in self.units}
        self.gate_events = []                    # [{amr, state, t, gap}]
        self.min_gap_obb = (float("inf"), None)  # 두 차체 (돌아간 발자국 사각형) 사이 가장 가까운 거리
        self.node = None
        if ros and len(self.units) > 1:
            import rclpy
            from std_msgs.msg import String

            self._String = String
            if not rclpy.ok():
                rclpy.init()
            self._rclpy = rclpy
            self.node = rclpy.create_node("smt_amr_traffic")
            self.pubs = {}
            for n in self.units:
                t = cfg.AMR_UNITS[n]["topic"]
                self.pubs[n] = self.node.create_publisher(String, f"/{t}/traffic_grant", 10)
                self.node.create_subscription(String, f"/{t}/traffic_request", lambda m, n=n: self._on_request(n, m), 10)
            # 6 차: 근접 감속 / 정지 게이트. <ns>/cmd_vel (Nav2, 순회 노드) -> 줄여서 <ns>/cmd_vel_safe (Isaac AMR 이 듣는다)
            from geometry_msgs.msg import Twist
            self._Twist = Twist
            for n in self.units:
                pre = ("/" + cfg.AMR_UNITS[n]["ns"]) if cfg.AMR_UNITS[n]["ns"] else ""
                self.gate[n]["pub"] = self.node.create_publisher(Twist, f"{pre}/{cfg.AMR_CMD_TOPIC}", 10)
                self.node.create_subscription(Twist, f"{pre}/cmd_vel", lambda m, n=n: self._on_cmd(n, m), 10)

    def label(self, unit):
        return cfg.AMR_UNITS[unit]["label"]

    def _on_request(self, unit, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        op = d.get("op")
        if op == "acquire":
            if self.holder == unit or unit in self.queue:
                return
            self._asked[unit] = self.now()
            if self.holder is None:
                self._grant(unit)
            else:
                self.queue.append(unit)
                self.history.append(dict(amr=unit, op="wait", t=round(self.now(), 2), holder=self.holder))
                self.log(f"교차점: {self.label(unit)} 기다림 ({self.label(self.holder)} 가 지나가는 중)")
        elif op == "release" and self.holder == unit:
            self.history.append(dict(amr=unit, op="release", t=round(self.now(), 2)))
            self.log(f"교차점: {self.label(unit)} 지나감")
            self.holder = None
            if self.queue:
                self._grant(self.queue.pop(0))
            else:
                self._send()

    def _grant(self, unit):
        self.holder = unit
        wait = self.now() - self._asked.get(unit, self.now())
        self.history.append(dict(amr=unit, op="grant", t=round(self.now(), 2), wait=round(wait, 2)))
        self.log(f"교차점: {self.label(unit)} 들어감" + (f" ({wait:.1f} 초 기다림)" if wait > 0.05 else ""))
        self._send()

    def _send(self):
        if self.node is None:
            return
        for n in self.units:
            msg = self._String()
            msg.data = json.dumps(dict(area="crossing", holder=self.holder, granted=(n == self.holder)))
            self.pubs[n].publish(msg)
        self._last_grant = self.now()

    def _on_cmd(self, unit, msg):
        g = self.gate[unit]
        g["cmd"], g["t"] = (float(msg.linear.x), float(msg.angular.z)), time.monotonic()

    @staticmethod
    def footprint(pose):
        """base_link (x, y, yaw도) -> 차체 사각형 꼭짓점 4 개 (월드, 반시계)"""
        x, y, yaw = pose
        f, b, h = cfg.AMR_FOOTPRINT
        c, s_ = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
        loc = np.array([(f, h), (b, h), (b, -h), (f, -h)])
        return np.stack([x + c * loc[:, 0] - s_ * loc[:, 1], y + s_ * loc[:, 0] + c * loc[:, 1]], axis=1)

    @staticmethod
    def poly_gap(a, b):
        """두 볼록 사각형 사이 거리 (m). 겹치면 0 (분리축 검사)"""
        for poly in (a, b):
            for i in range(4):
                e = poly[(i + 1) % 4] - poly[i]
                ax = np.array([-e[1], e[0]])
                pa, pb = a @ ax, b @ ax
                if pa.max() < pb.min() or pb.max() < pa.min():
                    break
            else:
                continue
            break
        else:
            return 0.0

        def pt_seg(p, q0, q1):
            d = q1 - q0
            t = np.clip(np.dot(p - q0, d) / np.dot(d, d), 0.0, 1.0)
            return float(np.hypot(*(p - (q0 + t * d))))
        return min(min(pt_seg(p, q[i], q[(i + 1) % 4]) for p in pp for i in range(4)) for pp, q in ((a, b), (b, a)))

    def _poses(self):
        out = {}
        for n in self.units:
            pos, yaw = smt_robot.pose_of(self.stage, cfg.AMR_UNITS[n]["base_link"])
            out[n] = (float(pos[0]), float(pos[1]), yaw)
        return out

    def _scale(self, unit, other, v, w, poses):
        """이 AMR 의 명령 (v, w) 에 곱할 비율과 지금 거리. 다른 AMR 쪽으로 다가가는 움직임만 줄인다 (멀어지거나 나란히 지나가면 1)"""
        me, them = self.footprint(poses[unit]), self.footprint(poses[other])
        g0 = self.poly_gap(me, them)
        if (abs(v) < 1e-4 and abs(w) < 1e-4) or g0 > cfg.AMR_SAFE_SLOW:
            return 1.0, g0
        dt = 0.1                                              # 0.1 초 뒤 자리로 다가가는지 본다
        x, y, yaw = poses[unit]
        nxt = (x + v * np.cos(np.radians(yaw)) * dt, y + v * np.sin(np.radians(yaw)) * dt, yaw + np.degrees(w * dt))
        g1 = self.poly_gap(self.footprint(nxt), them)
        moved = abs(v) * dt + abs(w) * dt * 1.163             # 차체 모서리 반지름 (뒤 1.1175, 반 폭 0.3205)
        if (g0 - g1) / max(moved, 1e-6) < 0.3:                # 가까워지는 정도가 움직인 거리의 30 % 미만: 멀어지거나 옆으로 지나감
            return 1.0, g0
        if g0 <= cfg.AMR_SAFE_STOP:
            return 0.0, g0
        return float(np.clip((g0 - cfg.AMR_SAFE_STOP) / (cfg.AMR_SAFE_SLOW - cfg.AMR_SAFE_STOP), cfg.AMR_SAFE_MIN_SCALE, 1.0)), g0

    def _still_scale(self, unit, other, v, w, poses):
        """7 차: 다른 AMR 이 서 있을 때 (도킹 / 하역 중). 길이 설계상 0.2 m 옆을 지나가므로 감속하지 않고,
        지금 명령대로 AMR_SAFE_LOOKAHEAD 초 가면 차체가 AMR_SAFE_STOP_STILL 안으로 들어갈 때만 세운다"""
        them = self.footprint(poses[other])
        g0 = self.poly_gap(self.footprint(poses[unit]), them)
        if (abs(v) < 1e-4 and abs(w) < 1e-4) or g0 > cfg.AMR_SAFE_SLOW:
            return 1.0, g0
        x, y, yaw = poses[unit]
        for dt in (0.1, 0.25, cfg.AMR_SAFE_LOOKAHEAD):
            nyaw = yaw + np.degrees(w * dt)
            nxt = (x + v * np.cos(np.radians(yaw)) * dt, y + v * np.sin(np.radians(yaw)) * dt, nyaw)
            g1 = self.poly_gap(self.footprint(nxt), them)
            if g1 < cfg.AMR_SAFE_STOP_STILL and g1 < g0 - 1e-4:
                return 0.0, g0
        return 1.0, g0

    def _gate_step(self):
        if self.node is None or len(self.units) < 2:
            return
        poses = None
        for unit in self.units:
            g = self.gate[unit]
            if g["cmd"] is None:
                continue
            v, w = g["cmd"]
            if time.monotonic() - g["t"] > 0.5:               # 명령이 끊김 (노드가 죽음 등): 세운다
                v = w = 0.0
            if v == 0.0 and w == 0.0 and g["out"] == (0.0, 0.0):
                continue
            if poses is None:
                poses = self._poses()
            other = next(n for n in self.units if n != unit)
            go = self.gate[other]
            other_moving = go["cmd"] is not None and go["out"] != (0.0, 0.0) and time.monotonic() - go["t"] <= 0.5
            if other_moving:
                k, gap = self._scale(unit, other, v, w, poses)
            else:
                k, gap = self._still_scale(unit, other, v, w, poses)
            state = "free" if k >= 1.0 else ("stop" if k <= 0.0 else "slow")
            if state != g["state"]:
                g["state"] = state
                self.gate_events.append(dict(amr=unit, state=state, t=round(self.now(), 2), gap=round(gap, 3)))
                what = {"free": "정상 속도", "slow": f"감속 ({k * 100:.0f} %)", "stop": "정지"}[state]
                self.log(f"근접: {self.label(unit)} {what}, {self.label(other)} 와 {gap * 1000:.0f} mm")
            out = (v * k, w * k)
            msg = self._Twist()
            msg.linear.x, msg.angular.z = out
            g["pub"].publish(msg)
            g["out"] = out
            if out == (0.0, 0.0) and (v, w) == (0.0, 0.0):
                g["cmd"] = None                               # 멈춤 명령은 한 번 보내면 끝

    def footprint_gap(self):
        """두 AMR 차체 (실제 iw_hub chassis 범위, 월드 축 정렬 상자) 사이 거리 (m). 겹치면 0. 축 정렬이라 돌아 있을 때는 실제보다 작게 나온다"""
        from pxr import Usd, UsdGeom
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
        boxes = []
        for n in self.units[:2]:
            r = cache.ComputeWorldBound(self.stage.GetPrimAtPath(cfg.AMR_UNITS[n]["prim"] + "/chassis")).ComputeAlignedRange()
            boxes.append((r.GetMin(), r.GetMax()))
        (a0, a1), (b0, b1) = boxes
        gx = max(b0[0] - a1[0], a0[0] - b1[0], 0.0)
        gy = max(b0[1] - a1[1], a0[1] - b1[1], 0.0)
        return float(np.hypot(gx, gy))

    def step(self, frame):
        if self.node is not None:
            for _ in range(60):                                  # 7 차: 쌓인 메시지를 다 처리한다 (한 프레임에 하나씩이면 두 순회 노드의 cmd_vel 이 밀려 0.2 초 넘게 늦게 닿아 정차 자리를 지나쳤다)
                self._rclpy.spin_once(self.node, timeout_sec=0.0)
            if self.now() - self._last_grant > 1.0:
                self._send()
            self._gate_step()
        if len(self.units) > 1 and frame % 10 == 0:              # 6 Hz 로 두 차체 사이 거리
            g = self.footprint_gap()
            if g < self.min_gap[0]:
                self.min_gap = (g, round(self.now(), 2))
            p = self._poses()
            go = self.poly_gap(self.footprint(p[self.units[0]]), self.footprint(p[self.units[1]]))
            if go < self.min_gap_obb[0]:
                self.min_gap_obb = (go, round(self.now(), 2))
            if g < 0.05 and not getattr(self, "_touch_logged", False):
                self._touch_logged = True
                self.log(f"교차점 경고: 두 AMR 차체 (축 정렬 상자) 사이 {g * 1000:.0f} mm")

    def summary(self):
        waits = [h["wait"] for h in self.history if h["op"] == "grant"]
        return dict(min_gap_m=None if self.min_gap[1] is None else round(self.min_gap[0], 3), min_gap_t=self.min_gap[1],
                    grants=len(waits), waited=[w for w in waits if w > 0.05], history=self.history,
                    min_gap_footprint_m=None if self.min_gap_obb[1] is None else round(self.min_gap_obb[0], 3),
                    proximity=dict(slow=sum(e["state"] == "slow" for e in self.gate_events), stop=sum(e["state"] == "stop" for e in self.gate_events),
                                   events=self.gate_events[-50:]))

    def shutdown(self):
        if self.node is not None:
            self.node.destroy_node()
