"""[미니 SMT 셀] AMR 스테이션: 시나리오 14 (AMR 반출) 과 순회 주행의 연결

    14  AMR 도킹, 트레이 블록과 트레이의 제자리 / 잠금이 확인되고 두 로봇이 AMR 위에서 물러나 있으면 AMR 이 완제품과 NG / REPAIR 보드를 반출한다

누가 무엇을 하나
    셀 (이 파일, Isaac 안)        출발 조건을 보고 순회를 요청한다. AMR 이 없는 동안 AMR 트레이 블록 구역을 잡고 있다 (로봇은 들어오지 못한다)
    순회 노드 (nav/amr_trip_test.py --serve, Nav2 쪽)   요청을 받아 Nav2 로 구역을 돌고 후진 도킹으로 돌아온다

    /amr/tour_request   std_msgs/String (JSON)  셀 -> 순회 노드   {"trip": 1, "zones": ["scrap", "shipping", "repair"]}
    /amr/tour_status    std_msgs/String (JSON)  순회 노드 -> 셀   {"trip": 1, "state": "accepted" | "step" | "done" | "failed", "step": "go:scrap", "ok": true}

    팀 규약의 ⑬ /amr/move_tray (MoveTray 액션) 서버는 아직 누가 만들지 정해지지 않았다. 정해지면 순회 노드 자리에 그 서버가 들어가고,
    이 파일의 _request / _on_status 만 액션 호출로 바꾸면 된다 (출발 조건과 복귀 확인은 그대로)

출발 조건 (depart): 도킹해 있다 + 블록과 트레이가 제자리 + 잠겨 있다 + 두 팔이 AMR 위에 없다 (구역 잠금이 비어 있다) + 실은 것이 있다
언제 출발을 요청하나 (auto_depart): 지난 순회 뒤에 새로 실은 것이 있고, (가) 어느 종류의 자리가 다 찼거나 (나) 작업이 끝났을 때
돌아온 것은 순회 노드의 말이 아니라 AMR 의 실제 자리로 확인한다 (정차 자리에서 3 cm / 2 deg 안에 1 초 동안 서 있다)

구역에서 트레이를 어떻게 내려놓는지, 빈 트레이가 어떻게 돌아오는지는 아직 정해지지 않았다 (2026-12-01 사용자: 추후 결정).
    그래서 지금은 구역에 서기만 하고 실은 것을 그대로 싣고 돌아온다. 구역에 선 것은 이력(trips)에 남는다. 내리는 동작은 on_zone 에 붙이면 된다
"""

import json

import numpy as np

import cell_config_v4 as cfg
import smt_robot

smt = cfg.smt
DOCK_POS_TOL, DOCK_YAW_TOL = 0.03, 2.0          # 도킹으로 보는 범위 (m, deg). 로봇이 놓는 조건(amr_tray_ready)과 같다
DOCK_SETTLE = 1.0                               # 그 범위 안에 이만큼 서 있어야 도킹으로 본다 (초)
AWAY_DISTANCE = 0.30                            # 정차 자리에서 이만큼 벗어나면 출발한 것으로 본다 (m)
ZONE_TOL = 0.15                                 # 구역 정차 자리에 선 것으로 보는 범위 (m)
NO_DRIVER_TIMEOUT = 20.0                        # 요청한 뒤 이 시간 안에 움직이지 않으면 순회 노드가 없는 것으로 본다 (시뮬레이션 초)
ZONE_OF_KIND = {"amr_ng_tray": "scrap", "amr_repair_tray": "repair", "product_tray": "shipping"}   # 트레이 종류 -> 내리는 구역


class AmrStation:
    """AMR 트레이 블록의 상태와 반출. products: {(슬롯, 포켓): 조립체 ID} (로봇 B 가 채운다)"""

    def __init__(self, stage, book, zones, log, products, ros=True, now=lambda: 0.0):
        self.stage, self.book, self.zones, self.log, self.products, self.now = stage, book, zones, log, products, now
        self.state = "docked"                    # docked / requested / away / no_driver
        self.trip = 0
        self.trips = []                          # 순회 이력
        self.shipped = set()                     # 이미 한 번 싣고 나갔던 것 (보드 ID, 조립체 ID): 새로 실은 것이 있는지 볼 때 쓴다
        self._t_request = self._t_in_dock = None
        self._zone_now = None
        self.status_msgs = []
        self.emit = None                         # 사건을 내는 함수 (ROS 연결 층이 넣는다): emit("amr", 종류, **칸)
        self.node = self.pub = None
        if ros:
            import rclpy
            from std_msgs.msg import String

            self._rclpy, self._String = rclpy, String
            if not rclpy.ok():
                rclpy.init()
            self.node = rclpy.create_node("smt_amr_station")
            self.pub = self.node.create_publisher(String, "/amr/tour_request", 10)
            self.node.create_subscription(String, "/amr/tour_status", self._on_status, 10)

    # ---------- 상태 (handoff 문서의 amr.* 에 해당) ----------
    def pose(self):
        return smt_robot.pose_of(self.stage, cfg.AMR_BASE_LINK_PRIM)

    def dock_error(self):
        """정차 자리에서 벗어난 거리 (m) 와 방향 (deg)"""
        pos, yaw = self.pose()
        return float(np.hypot(pos[0] - cfg.AMR_DOCK[0], pos[1] - cfg.AMR_DOCK[1])), abs(smt_robot.half_turn(yaw - cfg.AMR_DOCK[2]))

    def is_docked(self):
        d, a = self.dock_error()
        return self.state == "docked" and d <= DOCK_POS_TOL and a <= DOCK_YAW_TOL

    def slots(self, kind=None):
        """쓸 수 있는 트레이 자리. kind: "ng" / "repair" / "product". 닿지 않는 자리는 빼고 r0 줄 먼저"""
        return [slot for slot, r, c, k, x, y in smt.amr_slots()
                if slot not in smt.AMR_UNREACHABLE and (kind is None or smt.AMR_KIND_NAME[k] == kind)]

    def trays_ready(self):
        """블록과 쓰는 트레이가 모두 제자리에 잠겨 있는가: (True / False, 까닭)"""
        for slot in self.slots():
            ok, why = smt_robot.amr_tray_ready(self.stage, f"{cfg.SMT_AMR_PRIM}/Tray_{slot}", slot)
            if not ok:
                return False, f"{slot}: {why}"
        return True, ""

    def robots_clear(self):
        # 팔이 AMR 위에 없고, AMR 에 놓으려고 물건을 든 채 기다리는 팔도 없다 (있으면 그 팔이 놓은 뒤에 떠난다)
        return self.zones.owner.get("amr_block") in (None, "AMR") and not getattr(self.zones, "waiting", {}).get("amr_block")

    def loaded(self):
        """지금 AMR 에 실린 것: {구역: [보드 ID 또는 조립체 ID]}"""
        out = {}
        for slot, r, c, kind, x, y in smt.amr_slots():
            zone = ZONE_OF_KIND[kind]
            if kind == "product_tray":
                items = [aid for (s, pk), aid in sorted(self.products.items()) if s == slot]
            else:
                items = [bid for pk, bid, prim in self.book.filled(f"{cfg.SMT_AMR_PRIM}/Tray_{slot}")]
            if items:
                out.setdefault(zone, []).extend(items)
        return out

    def new_load(self):
        """지난 순회 뒤에 새로 실은 것"""
        return [i for items in self.loaded().values() for i in items if i not in self.shipped]

    def full_kinds(self):
        """자리가 다 찬 종류 (그 종류는 더 실을 수 없다)"""
        full = []
        for kind in ("ng", "repair", "product"):
            pockets = 0
            used = 0
            for slot in self.slots(kind):
                if kind == "product":
                    names = sorted(self.book.frames["product_tray"]["tripler_seats"])
                    pockets += len(names)
                    used += sum((slot, pk) in self.products for pk in names)
                else:
                    asset = "amr_ng_tray" if kind == "ng" else "amr_repair_tray"
                    pockets += len(self.book.frames[asset]["pico_seats"])
                    used += len(self.book.filled(f"{cfg.SMT_AMR_PRIM}/Tray_{slot}"))
            if pockets and used >= pockets:
                full.append(kind)
        return full

    # ---------- 반출 ----------
    def can_depart(self):
        """출발해도 되는가: (True / False, 까닭)"""
        if self.state != "docked":
            return False, f"AMR 이 자리에 없다 ({self.state})"
        if not self.is_docked():
            d, a = self.dock_error()
            return False, f"도킹 전 (자리에서 {d * 1000:.0f} mm, {a:.1f} deg)"
        ok, why = self.trays_ready()
        if not ok:
            return False, why
        if not self.robots_clear():
            return False, f"로봇 {self.zones.owner.get('amr_block')} 가 AMR 위에 있다"
        if not self.loaded():
            return False, "실은 것이 없다"
        if self.pub is None:
            return False, "ROS 가 꺼져 있다 (--no-ros)"
        return True, ""

    def _ev(self, kind, **data):
        if self.emit:
            self.emit("amr", kind, **data)

    def items(self):
        """실린 것: [{"slot", "pocket" (0 부터의 순번), "item_id"}]"""
        out = []
        for slot, r, c, kind, x, y in smt.amr_slots():
            if kind == "product_tray":
                names = sorted(self.book.frames["product_tray"]["tripler_seats"])
                out += [dict(slot=slot, pocket=names.index(pk), item_id=aid) for (s, pk), aid in sorted(self.products.items()) if s == slot]
            else:
                names = sorted(self.book.frames[kind]["pico_seats"])
                out += [dict(slot=slot, pocket=names.index(pk), item_id=bid) for pk, bid, prim in self.book.filled(f"{cfg.SMT_AMR_PRIM}/Tray_{slot}")]
        return out

    def contract_state(self):
        """팀 약속(S2)의 AMR 상태 이름: docked / departing / away / unloading / returning / arriving"""
        if self.state in ("docked", "no_driver"):
            return "docked"
        if self.state == "requested":
            return "departing"
        trip = self.trips[-1]
        if self._zone_now:
            return "unloading"
        if len(trip["visited"]) >= len(trip["zones"]):
            return "arriving" if self.dock_error()[0] < 1.5 else "returning"
        return "away"

    def depart(self, reason, code="manual"):
        """반출을 요청한다. 조건이 안 맞으면 거부하고 까닭을 돌려준다. code: 팀 약속의 까닭 (full / job_end / manual)"""
        ok, why = self.can_depart()
        if not ok:
            self._ev("amr_refused", reason=why)
            return False, why
        load = self.loaded()
        order = [z for z in ("scrap", "shipping", "repair") if z in load]      # 실은 것이 있는 구역만. 라인 자리 정면(repair)이 마지막
        self.zones.acquire("amr_block", "AMR")                    # AMR 이 돌아올 때까지 로봇은 AMR 쪽에 들어오지 못한다
        self.trip += 1
        self.trips.append(dict(trip=self.trip, reason=reason, zones=order, load=load, requested=round(self.now(), 2), visited=[], state="requested",
                               items=self.items(), unloaded=False))
        self._ev("ship_requested", shipment_id=self.trip, reason=code)
        msg = self._String()
        msg.data = json.dumps(dict(trip=self.trip, zones=order))
        self.pub.publish(msg)
        self.state, self._t_request, self._t_in_dock = "requested", self.now(), None
        self.log(f"AMR 반출 요청 {self.trip} ({reason}): " + ", ".join(f"{z} {len(v)} 개" for z, v in load.items()) + f" -> 구역 순서 {order}")
        return True, ""

    def auto_depart(self, job_done):
        """출발할 때가 됐으면 요청한다. job_done: 라인과 두 로봇의 일이 끝났다"""
        if self.state != "docked" or not self.new_load():
            return False
        full = self.full_kinds()
        if not (full or job_done):
            return False
        if full:
            ok, why = self.can_depart()                           # 자리가 찼어도 팔이 아직 AMR 위에 있으면 조용히 기다린다 (거부 사건을 되풀이하지 않는다)
            if ok:
                ok, why = self.depart(f"{'/'.join(full)} 자리가 다 참", "full")
        else:
            ok, why = self.depart("작업 끝", "job_end")
        if not ok and getattr(self, "_last_refusal", None) != why:
            self._last_refusal = why
            self.log(f"AMR 반출 보류: {why}")
        return ok

    def _on_status(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        self.status_msgs.append(data)
        if data.get("state") == "failed":
            self.log(f"순회 노드: 순회 {data.get('trip')} 실패 ({data.get('step')})")

    def on_zone(self, zone, trip):
        """구역 정차 자리에 섰을 때. 내리는 동작이 정해지면 여기에 붙인다 (지금은 기록만)"""
        trip["visited"].append(dict(zone=zone, sim_time=round(self.now(), 2), items=list(trip["load"].get(zone, []))))
        self.log(f"AMR 순회 {trip['trip']}: {zone} 구역 정차 (실은 것 {len(trip['load'].get(zone, []))} 개. 내리는 동작은 아직 없다)")

    def step(self):
        """물리 한 스텝마다: 순회 노드의 말을 받고, AMR 의 실제 자리로 상태를 바꾼다"""
        if self.node is not None:
            self._rclpy.spin_once(self.node, timeout_sec=0.0)
        if self.state == "docked":
            return
        trip = self.trips[-1]
        d, a = self.dock_error()
        now = self.now()
        if self.state == "requested":
            if d > AWAY_DISTANCE:
                self.state = trip["state"] = "away"
                trip["departed"] = round(now, 2)
                self._ev("amr_departed", shipment_id=trip["trip"], items=trip["items"])
                self.log(f"AMR 순회 {trip['trip']}: 출발")
            elif now - self._t_request > NO_DRIVER_TIMEOUT:
                self.state, trip["state"] = "no_driver", "no_driver"
                self.zones.release("amr_block", "AMR")
                self._ev("amr_refused", reason="순회 노드가 없어 AMR 이 움직이지 않음")
                self.log(f"AMR 순회 {trip['trip']}: {NO_DRIVER_TIMEOUT:.0f} 초 동안 움직이지 않는다 (순회 노드가 없다: nav/amr_trip_test.py --serve). 반출하지 않고 계속한다")
            return
        if self.state == "away":
            pos, _ = self.pose()
            near = next((z for z in trip["zones"] if np.hypot(pos[0] - cfg.AMR_STOPS[z][0], pos[1] - cfg.AMR_STOPS[z][1]) < ZONE_TOL), None)
            if near and near != self._zone_now and near not in [v["zone"] for v in trip["visited"]]:
                self.on_zone(near, trip)
            if self._zone_now and not near and len(trip["visited"]) >= len(trip["zones"]) and not trip["unloaded"]:
                trip["unloaded"] = True                           # 마지막 구역을 떠난다. 내리는 동작은 아직 없다: 사건만 형식으로 낸다
                self._ev("amr_unloaded", shipment_id=trip["trip"])
            self._zone_now = near
            if d <= DOCK_POS_TOL and a <= DOCK_YAW_TOL:
                self._t_in_dock = now if self._t_in_dock is None else self._t_in_dock
                ok, _ = self.trays_ready()
                if now - self._t_in_dock >= DOCK_SETTLE and ok:
                    self.state = trip["state"] = "docked"
                    trip["returned"] = round(now, 2)
                    trip["dock_error_mm"], trip["dock_yaw_deg"] = round(d * 1000, 1), round(a, 2)
                    self.shipped.update(i for items in trip["load"].values() for i in items)
                    self.zones.release("amr_block", "AMR")
                    self._zone_now = None
                    if not trip["unloaded"]:
                        trip["unloaded"] = True
                        self._ev("amr_unloaded", shipment_id=trip["trip"])
                    self._ev("amr_returned", shipment_id=trip["trip"])
                    self._ev("amr_docked")
                    self._ev("tripler_supplied", nest=[])         # 새 Tripler 를 보충하는 동작은 아직 없다: 사건만 형식으로 낸다
                    self.log(f"AMR 순회 {trip['trip']}: 돌아와 도킹 (자리에서 {d * 1000:.1f} mm, {a:.2f} deg), "
                             f"들른 구역 {[v['zone'] for v in trip['visited']]}, {trip['returned'] - trip['requested']:.1f} 초")
            else:
                self._t_in_dock = None

    def shutdown(self):
        if self.node is not None:
            self.node.destroy_node()
