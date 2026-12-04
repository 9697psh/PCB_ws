"""[미니 SMT 셀] ROS 연결 층: 팀 약속 "SMT 인터페이스 v1" (smt_contract.py) 대로 상태 / 사건을 내고 명령을 받는다

얇게 만든다: 판단은 라인(smt_line), 로봇(smt_robot), AMR 스테이션(smt_amr)이 하고, 여기서는 읽어서 JSON 으로 바꾸고 받은 명령을 넘기기만 한다.
토픽 이름, QoS, JSON 칸은 모두 smt_contract.py 에서 가져온다 (이 파일에 이름을 다시 적지 않는다).

    내는 것   S1 /smt/line/state, S2 /smt/amr/state, S3 /smt/robot/state   (바뀔 때 + 1 초마다)
              S4 /smt/event                                              (emit(src, type, **칸). src 마다 seq 를 1 부터)
              S5 /smt/aoi/panel_info -> ⑥ /inspection/snapshot -> S8 /smt/sim/ground_truth -> S4 aoi_captured   (패널이 AOI 에서 찍힐 때)
    받는 것   S7 /smt/panel/disposition   시스템 모니터가 정한 처분 -> line.set_disposition
              ⑰ /cell/estop_state         true 면 라인, 로봇 A·B 를 세운다 (AMR 은 순회 노드가 같은 토픽을 듣고 선다)
    서비스    S11 /smt/spawn_panel, S12 /smt/amr/ship

ROS 콜백은 시뮬레이션 루프의 step() 안에서 (spin_once) 돈다. 콜백에서 바로 내부 API 를 불러도 물리 스텝과 겹치지 않는다.

v3 변경 요청 (docs/smt_interface_request_v3_20261202.md) 의 동작은 이미 돈다. 약속 파일이 v2 인 동안은 v2 로 낸다:
    새 칸(near_row, zone, slots.*.tray_id, zones)은 같이 싣는다 (v2 검사는 모르는 칸을 보지 않는다)
    가위 리프트 (2026-12-02 밤): 내리는 중 S2 departing, 올리는 중 arriving. 회전 원판은 2026-12-03 에 없앴다 (near_row 는 늘 r0)
    약속에 없는 사건 (unload_failed) 은 내지 않고 기록만 한다 (sent_events 에 dropped=True)
    amr_unloaded 는 구역마다 zone / items / trays 칸을 더해 낸다. tripler_supplied 는 실제로 넣었을 때만 낸다
    2026-12-02: NG 유닛은 AMR 에 싣지 않고 프레임에 붙인 채 스크랩함으로 (frame_scrapped 에 ng_units 칸), AMR c0 열은 REPAIR 트레이.
      약속 v2 의 AMR_SLOT_KIND (c0 = NG) 와 달라 v2 검사는 S2 slots.r?c0.kind 를 어긋남으로 센다 (v3 요청 문서에 적었다)
"""

import json
import time

import numpy as np
import omni.usd

import cell_config_v4 as cfg
import smt_contract as smt
import smt_robot

lay, smt_d = cfg.smt, cfg.smt_d
MM = 0.001
LINE_STEP = {"to_aoi": "02", "aoi_press": "03", "aoi_settle": "03", "aoi_done": "03", "stopper_down": "04", "to_shuttle": "04", "shuttle_settle": "04",
             "shuttle_move": "04", "to_cutbox": "05", "cutting": "05", "to_pick": "05", "pick_press": "05", "pick_settle": "05", "lift_up": "05",
             "clamp_close": "05", "releasing": "05", "unclamp": "05"}
LINE_STAGE = {"to_aoi": "to_aoi", "aoi_press": "at_aoi", "aoi_settle": "at_aoi", "aoi_done": "at_aoi", "stopper_down": "at_aoi", "to_shuttle": "shuttle",
              "shuttle_settle": "shuttle", "shuttle_move": "shuttle", "to_cutbox": "cutting", "cutting": "cutting", "to_pick": "cutting",
              "pick_press": "clamping", "pick_settle": "clamping", "lift_up": "clamping", "clamp_close": "clamping", "releasing": "clamping",
              "unclamp": "clamping", "pick_ready": "pick_ready", "reset": "pick_ready"}
KIND_NAME = {"amr_ng_tray": "NG", "amr_repair_tray": "REPAIR", "product_tray": "PRODUCT"}


class Bridge:
    def __init__(self, line, station, book, zones, log, robot_status, self_disposition=False, check=True):
        import sys

        import rclpy

        if str(cfg.PCB_INTERFACES_PY) not in sys.path:               # Isaac 내장 Python 3.11 용으로 빌드한 팀 메시지 (build_interfaces_isaac.sh)
            sys.path.insert(0, str(cfg.PCB_INTERFACES_PY))
        from pcb_interfaces.msg import PcbImage
        from std_msgs.msg import Bool, String
        from std_srvs.srv import Trigger

        self.line, self.station, self.book, self.zones, self.log = line, station, book, zones, log
        self.robot_status = robot_status                          # {"A": dict, "B": dict} 로봇 작업이 채운다 (없으면 idle)
        self.self_disposition, self.check = self_disposition, check
        self._rclpy, self._String, self._PcbImage = rclpy, String, PcbImage
        if not rclpy.ok():
            rclpy.init()
        node = self.node = rclpy.create_node("smt_isaac_bridge")
        self.pub = {topic: node.create_publisher(String, topic, smt.qos(topic))
                    for topic in (smt.LINE_STATE, smt.AMR_STATE, smt.ROBOT_STATE, smt.EVENT, smt.PANEL_INFO, smt.GROUND_TRUTH)}
        self.pub_snapshot = node.create_publisher(PcbImage, smt.SNAPSHOT, smt.qos("latch"))       # ⑥ RELIABLE + TRANSIENT_LOCAL, depth 10
        node.create_subscription(String, smt.DISPOSITION, self._on_disposition, smt.qos(smt.DISPOSITION))   # S7
        node.create_subscription(Bool, smt.ESTOP_STATE, self._on_estop, smt.qos("state"))                   # ⑰ RELIABLE + TRANSIENT_LOCAL, 1
        node.create_service(Trigger, smt.SPAWN_PANEL, self._on_spawn)                                      # S11
        node.create_service(Trigger, smt.AMR_SHIP, self._on_ship)                                          # S12
        self.estop = False
        self.seq = {"line": 0, "amr": 0, "robot": 0}
        self.sent_events = []                                     # 낸 사건 (보고서용)
        self.problems = []                                        # 약속과 다른 JSON (check=True 일 때)
        self.units_for_spawn = None                               # S11 로 만드는 패널의 유닛 구성 (None = 데모)
        self._last = {}                                           # 토픽 -> (보낸 내용, 보낸 벽시계 시각)
        self._panel_state = {}                                    # panel_id -> 마지막으로 본 라인 단계
        self._history_len = 0
        self._late_dispositions = {}
        line.on_aoi.append(self._on_aoi)
        line.wait_disposition = not self_disposition
        station.emit = self.emit
        # v1 약속의 예비 자리에는 싣지 않는다. 약속 파일의 AMR_RESERVED 가 바뀌면 그대로 따라간다
        lay.AMR_UNREACHABLE = tuple(smt.AMR_RESERVED)
        log(f"ROS 연결 (SMT 인터페이스 v{smt.VERSION}): 처분은 {'정답으로 스스로 (--self-disposition)' if self_disposition else '시스템 모니터의 S7 을 기다린다'}, "
            f"AMR 예비 자리 {list(smt.AMR_RESERVED) or '없음'}")

    # ---------- 보내기 ----------
    def _send(self, topic, body):
        if self.check:
            bad = smt.check(topic, {"v": smt.VERSION, "t": 0.0, **body})
            if bad:
                self.problems.append((topic, bad))
                if len(self.problems) <= 20:
                    self.log(f"ROS 연결: {topic} 이 약속과 다릅니다: {bad[:3]}")
        msg = self._String()
        msg.data = smt.dumps(body)
        self.pub[topic].publish(msg)

    def emit(self, src, kind, **fields):
        """사건 하나 (S4). 동작 코드에서 한 줄로 부른다. 약속 파일에 없는 사건(v3 요청)은 내지 않고 기록만 한다"""
        if kind not in smt.EVENT_FIELDS:
            self.sent_events.append(dict(src=src, type=kind, dropped=True, sim_time=round(self.line.now, 2), **fields))
            return
        self.seq[src] += 1
        body = smt.event(src, self.seq[src], kind, **fields)
        self.sent_events.append(dict(body, sim_time=round(self.line.now, 2)))
        self._send(smt.EVENT, body)

    def _state(self, topic, body):
        """상태 토픽: 바뀌었거나 1 초가 지났으면 낸다"""
        text = json.dumps(body, sort_keys=True, ensure_ascii=False)
        last = self._last.get(topic)
        now = time.time()
        if last is None or last[0] != text or now - last[1] >= smt.HEARTBEAT_S["state"]:
            self._last[topic] = (text, now)
            self._send(topic, body)

    # ---------- 03: 촬영 ----------
    def _nominal_pixels(self):
        """패널이 AOI 정지 위치에 정확히 섰을 때 유닛 6 개와 피듀셜 3 개가 찍히는 자리 (명목값). 사진: 오른쪽 = +x, 위 = +y"""
        w, h = cfg.AOI_CAMERA_RESOLUTION
        cam = omni.usd.get_world_transform_matrix(self.line.stage.GetPrimAtPath(cfg.AOI_CAMERA_PRIM)).ExtractTranslation()
        f_px = cfg.AOI_CAMERA_FOCAL / cfg.INSPECT_CAMERA_APERTURE * w
        top_z = cfg.smt_world(0, 0, smt_d.PASS_LINE_H + smt_d.PICO_T)[2]
        dist = cam[2] - top_z
        px = lambda mx, my: (w / 2 + (self.line.x_aoi + mx * MM - cam[0]) * f_px / dist, h / 2 - (self.line.y_aoi + my * MM - cam[1]) * f_px / dist)
        units = []
        for i, spec in sorted((int(k), v) for k, v in self.line.frames["panel"]["units"].items()):
            ux, uy = spec["pico_origin"][:2]
            x0, y0 = px(ux - smt_d.PICO_W / 2, uy + smt_d.PICO_L / 2)       # 왼쪽 위 모서리
            x1, y1 = px(ux + smt_d.PICO_W / 2, uy - smt_d.PICO_L / 2)
            cx, cy = px(ux, uy)
            units.append(dict(unit_index=i, row=int(spec["row"]), col=int(spec["col"]),
                              roi_px=[round(x0, 1), round(y0, 1), round(x1 - x0, 1), round(y1 - y0, 1)], center_px=[round(cx, 1), round(cy, 1)]))
        fid = [[round(v, 1) for v in px(fx, fy)] for fx, fy in self.line.frames["panel"]["fiducials"]]
        return dict(width=int(w), height=int(h), mm_per_px=round(float(dist / f_px) * 1000.0, 4)), units, fid

    def _on_aoi(self, p):
        """S5 -> ⑥ -> S8 -> S4 aoi_captured"""
        image, units, fid = self._nominal_pixels()
        self._send(smt.PANEL_INFO, dict(panel_id=p.id, board_type=smt.PANEL_BOARD_TYPE, image=image, units=units, fiducials_px=fid, usb_up=True))
        rgb = getattr(p, "aoi_rgb", None)
        if rgb is not None:
            sec = float(self.line.now)
            msg = self._PcbImage()
            msg.pcb_id, msg.line_id, msg.board_type = int(p.id), 1, smt.PANEL_BOARD_TYPE
            for img, data, enc, step in ((msg.image, rgb, "rgb8", 3), (msg.depth, getattr(p, "aoi_depth", None), "32FC1", 4)):
                if data is None:
                    continue                                      # 깊이가 없으면 비워서 보낸다 (depth.width = 0)
                img.header.stamp.sec, img.header.stamp.nanosec = int(sec), int((sec - int(sec)) * 1e9)
                img.header.frame_id = cfg.IMAGE_FRAME_ID
                img.height, img.width, img.encoding, img.is_bigendian, img.step = int(data.shape[0]), int(data.shape[1]), enc, 0, int(data.shape[1]) * step
                img.data = np.ascontiguousarray(data).tobytes()
            self.pub_snapshot.publish(msg)
        else:
            self.log(f"ROS 연결: 패널 {p.id} 의 AOI 사진이 없습니다 (--no-aoi-camera ?). ⑥ 을 보내지 못했습니다")
        self._send(smt.GROUND_TRUTH, dict(panel_id=p.id, units=[dict(unit_index=i, label=int(u["truth"]), asset=u["board"]) for i, u in sorted(p.units.items())]))
        self.emit("line", "aoi_captured", panel_id=p.id, stop_err_mm=round(float(np.hypot(*p.aoi["offset_mm"])), 3))
        self.log(f"ROS 연결: 패널 {p.id} S5 -> ⑥ ({image['width']} x {image['height']}, {image['mm_per_px']} mm/px, 깊이 "
                 f"{'있음' if getattr(p, 'aoi_depth', None) is not None else '없음'}) -> S8 을 보냈습니다")
        if p.id in self._late_dispositions:                       # 사진보다 먼저 온 처분은 없지만, 다시 켠 시스템 모니터가 보낸 것이 남아 있을 수 있다
            self._apply_disposition(self._late_dispositions.pop(p.id))

    # ---------- 받기 ----------
    def _apply_disposition(self, d):
        units = {int(u["unit_index"]): (u["disposition"], u["label"] if u["label"] >= 0 else self.line.panel_by_id(d["panel_id"]).units[int(u["unit_index"])]["truth"])
                 for u in d["units"]}
        ok, why = self.line.set_disposition(int(d["panel_id"]), units)
        if not ok:
            self.log(f"ROS 연결 S7: 처분을 반영하지 못했습니다: {why}")

    def _on_disposition(self, msg):
        try:
            d = smt.loads(msg.data)
        except ValueError as e:
            self.log(f"ROS 연결 S7: 버립니다 ({e})")
            return
        bad = smt.check(smt.DISPOSITION, d)
        if bad:
            self.log(f"ROS 연결 S7: 약속과 달라 버립니다: {bad[:3]}")
            return
        if self.self_disposition:
            return                                                # 정답으로 스스로 정하는 중: 받은 것은 쓰지 않는다
        if self.line.panel_by_id(int(d["panel_id"])) is None:
            self.log(f"ROS 연결 S7: 셀에 없는 패널 {d['panel_id']} 의 처분이라 버립니다 (늦게 켜서 받은 옛 판정)")
            return
        self._apply_disposition(d)

    def _on_estop(self, msg):
        if bool(msg.data) != self.estop:
            self.estop = bool(msg.data)
            self.line.paused = self.estop
            self.log(f"ROS 연결 ⑰: 긴급 정지 {'켜짐: 라인과 두 로봇을 세웁니다' if self.estop else '풀림: 이어서 합니다'}")

    def _on_spawn(self, request, response):
        if self.estop:
            response.success, response.message = False, "긴급 정지 중"
            return response
        pid = self.line.spawn_panel(self.units_for_spawn() if callable(self.units_for_spawn) else self.units_for_spawn)
        response.success = pid is not None
        response.message = json.dumps({"panel_id": pid}) if pid else "스폰 자리에 패널이 있습니다"
        if pid:
            self.emit("line", "panel_spawned", panel_id=pid)
        return response

    def _on_ship(self, request, response):
        if self.estop:
            response.success, response.message = False, "긴급 정지 중"
            return response
        if not self.station.loaded():
            response.success, response.message = False, "AMR 트레이가 비어 있습니다"
            return response
        if self.station.state != "docked":
            response.success, response.message = False, "AMR 이 자리에 없습니다"
            return response
        self.station.ship_pending = True                          # 두 팔이 물러나면 떠난다 (step 에서 확인)
        response.success, response.message = True, "반출 요청을 받았습니다. 두 팔이 물러난 뒤 떠납니다"
        return response

    # ---------- 상태 ----------
    def _line_state(self):
        line = self.line
        pick = line.cut_panel if line.cut_panel is not None and line.cut_panel.state in ("pick_ready", "reset") else None
        clamp = line.cut_panel if line.cut_panel is not None and line.cut_panel.state in ("clamp_close", "releasing", "pick_ready") else None
        steps = sorted({LINE_STEP[p.state] for p in line.panels if p.state in LINE_STEP})
        body = dict(state="ESTOP" if self.estop else ("RUNNING" if line.panels else "IDLE"), active_steps=steps, spawn_free=bool(line.spawn_free()),
                    panels=[dict(panel_id=p.id, stage=LINE_STAGE.get(p.state, "to_aoi")) for p in line.panels if p is not pick],
                    pick_station=dict(panel_id=pick.id if pick else (clamp.id if clamp else None), clamped=bool(clamp is not None and clamp.state != "pick_ready"),
                                      pick_ready=bool(pick is not None and pick.state == "pick_ready"),
                                      picked=[bool(pick.units[i]["picked"] or pick.units[i].get("scrap")) for i in range(smt.UNITS_PER_PANEL)] if pick else [False] * smt.UNITS_PER_PANEL,   # NG 는 프레임째 버리므로 처리된 것으로
                                      frame_removed=bool(pick is not None and pick.frame_removed)))
        return body

    def _amr_state(self):
        st, book = self.station, self.book
        slots = {}
        for slot, r, c, kind, x, y in lay.amr_slots():
            tray = smt_robot.amr_tray_path(slot)
            name = KIND_NAME[kind]
            if kind == "product_tray":
                pockets = [st.products.get((slot, pk)) for pk in sorted(book.frames["product_tray"]["tripler_seats"])]
            else:
                used = {pk: bid for pk, bid, prim in book.filled(tray)}
                pockets = [used.get(pk) for pk in sorted(book.frames[kind]["pico_seats"])]
            lock = st.stage.GetPrimAtPath(smt_robot.AMR["lock"][slot])
            present = bool(lock) and lock.GetAttribute("physics:jointEnabled").Get() is not False     # v3: 트레이가 그 자리에 잠겨 있다 (AMR 이 어디 있든)
            slots[slot] = dict(kind=name, present=bool(present), reserved=slot in smt.AMR_RESERVED, pockets=pockets,
                               tray_id=smt_robot.AMR["tray_id"].get(slot))
        docked = st.is_docked() or st.state == "requested"
        locked = st.locked()
        ready = docked and st.trays_ready()[0]
        free = {name: any(None in s["pockets"] and s["present"] and not s["reserved"] and smt_robot.amr_near(k) for k, s in slots.items() if s["kind"] == name)
                for name in ("NG", "REPAIR", "PRODUCT")}
        state = st.contract_state()
        message = ""
        body = dict(state=state, docked=bool(docked), locked=bool(locked), robots_clear=bool(st.robots_clear()),
                    place_allowed={k: bool(ready and st.state == "docked" and v) for k, v in free.items()},
                    slots=slots, shipment_id=int(st.trip + (1 if st.state not in ("lowering", "requested", "away") else 0)), reason="", message=message,
                    near_row=st.near_row, zone=st._unloading)
        if st.unloader is not None:
            body["zones"] = {z: {k: v for k, v in st.unloader.stock(z).items() if k != "free"} for z in cfg.UNLOAD_ZONES}
        return body

    def _robot_state(self):
        robots = {}
        for who in ("A", "B"):
            s = self.robot_status.get(who) or {}
            state = "estop" if self.estop else s.get("state", "idle")
            if s.get("error"):
                state = "error"
            robots[who] = dict(state=state, task=str(s.get("task", "")), step=s.get("step"), item=s.get("item"), target=s.get("target"), error=str(s.get("error", "")))
        buffer_tray = f"{cfg.SMT_PRIM}/ok_buffer"
        used = {pk: bid for pk, bid, prim in self.book.filled(buffer_tray)}
        nest = []
        asms = (self.robot_status.get("B") or {}).get("assemblies") or {}
        nest_slots = (self.robot_status.get("B") or {}).get("nest_slots") or {i: k for i, k in enumerate(sorted(k for k, spec in lay.DEMO_OBJECTS.items() if spec[0] == "tripler"))}
        for i in sorted(nest_slots)[:2]:
            a = asms.get(nest_slots[i], {})
            state = {"empty": "empty", "building": "assembling", "done": "done", "rejected": "hold", "misplaced": "hold"}.get(a.get("state", "empty"), "empty")
            gone = a.get("state") == "shipped"
            slots = []
            for k in range(3):
                rec = (a.get("seat") or {}).get(k)
                slots.append(None if rec is None or gone else dict(board_id=rec["board_id"], seated=bool(rec["ok"]),
                                                                    err_xy_mm=round(float(np.hypot(rec["offset_mm"][0], rec["offset_mm"][1])), 3),
                                                                    err_deg=abs(float(rec["yaw_err_deg"])), attempts=1))
            nest.append(dict(tripler=not gone, assembly_id=None if gone else a.get("n"), state="empty" if gone else state,
                             fixed=bool(a.get("state") in ("building", "done")), slots=slots))
        owner = lambda z: self.zones.owner.get(z) if self.zones.owner.get(z) in smt.OWNERS else None
        zone_body = dict(ok_buffer=owner("ok_buffer"), amr_block=owner("amr_block"))
        if "amr_block" in getattr(self.zones, "shared", ()):        # 거리 감시 동시 작업: 블록에 함께 있는 팔 (v2 칸 amr_block 은 먼저 들어간 팔)
            zone_body["amr_block_all"] = [w for w in self.zones.holders.get("amr_block", []) if w in smt.OWNERS]
        return dict(robots=robots, zones=zone_body,
                    ok_buffer=[used.get(pk) for pk in sorted(self.book.frames["ok_buffer"]["pico_seats"])], nest=nest,
                    scrap_count=int((self.robot_status.get("A") or {}).get("scrap_count", 0)), order="ok_first")

    # ---------- 매 스텝 ----------
    def step(self):
        for _ in range(20):
            self._rclpy.spin_once(self.node, timeout_sec=0.0)
        line = self.line
        # 라인 사건: 단계가 바뀌는 것을 보고 낸다
        for p in line.panels:
            last = self._panel_state.get(p.id)
            if p.state != last:
                self._panel_state[p.id] = p.state
                if p.state == "to_cutbox":
                    self.emit("line", "panel_handed", panel_id=p.id)
                elif p.state == "pick_ready":
                    self.emit("line", "pick_ready", panel_id=p.id)
        while self._history_len < len(line.history):
            self.emit("line", "frame_removed", panel_id=int(line.history[self._history_len]["panel_id"]))
            self._history_len += 1
        # S12 로 받은 반출: 두 팔이 물러났으면 떠난다
        if getattr(self.station, "ship_pending", False) and not self.estop and self.station.state == "docked" and self.station.robots_clear():
            self.station.ship_pending = False
            self.station.depart("시스템 모니터 요청 (S12)", "manual")
        self._state(smt.LINE_STATE, self._line_state())
        self._state(smt.AMR_STATE, self._amr_state())
        self._state(smt.ROBOT_STATE, self._robot_state())

    def shutdown(self):
        self.node.destroy_node()
