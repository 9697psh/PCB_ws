#!/usr/bin/env python3
"""가짜 Isaac SMT 셀: smt_contract.py 약속대로 S1 ~ S5, S8 을 내고 S11, S12 를 받는다 (물리 없음).

Isaac 없이 시스템 모니터, 비전, 웹을 시험할 때 쓴다. 반드시 이 PC 안에서만:
    export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    python3 smt_fake_isaac.py --self-disposition --auto 2      # 혼자 패널 2 장 (시스템 모니터 없이)
    python3 smt_fake_isaac.py                                  # 시스템 모니터가 S11 로 부를 때만, S7 판정을 기다림
    python3 smt_fake_isaac.py --snapshot --auto 1              # ⑥ 사진도 (pcb_interfaces 필요, 회색 그림)

    python3 smt_fake_isaac.py --snapshot --image panel.png --depth panel_depth.npy --auto 1   # 비전 시험: 실제 사진으로 ⑥

    python3 smt_fake_isaac.py --isaac-now --auto 1                 # 지금 Isaac 처럼: AMR 이 하역하지 않고, Tripler 보충 없음

--units 0,2,0,0,1,0 (기본, 데모 패널) | random     --speed 4 (배속)     --disposition-timeout 20 (초, 실제 시간)
"""
import argparse
import json
import random
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

import smt_contract as smt

DEMO_UNITS = [0, 2, 0, 0, 1, 0]
ASSET = {0: None, 1: 'PicoW_Break3', 2: 'PicoW_missing2', 3: 'PicoW_misassembled1'}


class Stop(Exception):
    pass


class FakeCell(Node):
    def __init__(self, a):
        super().__init__('smt_fake_isaac')
        self.a = a
        self.lock = threading.RLock()
        self.cv = threading.Condition(self.lock)
        self.estop = False
        self.alive = True
        self.seq = {'line': 0, 'amr': 0, 'robot': 0}
        self.next_panel = 1
        self.next_asm = 1
        # 라인
        self.panels = []                      # [{panel_id, stage, units(label), disp(None|list)}]
        self.pick = None                      # 픽업 스테이션의 패널 dict
        self.picked = [False] * 6
        self.frame_removed = False
        # AMR
        self.amr = {'state': 'docked', 'docked': True, 'locked': True, 'robots_clear': True,
                    'slots': smt.empty_amr_slots(), 'shipment_id': 1, 'reason': ''}
        self.ship_req = None
        self.shipped = set()                  # amr_departed 로 실어 간 것 (--no-unload 면 포켓에 그대로 남는다)
        # 로봇
        self.robots = {r: {'state': 'idle', 'step': None, 'task': '대기', 'item': None, 'target': None} for r in 'AB'}
        self.zones = {'ok_buffer': None, 'amr_block': None}
        self.ok_buffer = [None] * 6
        self.nest = [self._fresh_nest() for _ in range(2)]
        self.scrap = 0
        self.active = set()

        p = self.create_publisher
        self.pub = {t: p(String, t, smt.qos(t)) for t in
                    (smt.LINE_STATE, smt.AMR_STATE, smt.ROBOT_STATE, smt.EVENT, smt.PANEL_INFO, smt.GROUND_TRUTH)}
        self.snap_pub = None
        if a.snapshot:
            from pcb_interfaces.msg import PcbImage
            self.PcbImage = PcbImage
            self.snap_pub = p(PcbImage, smt.SNAPSHOT, smt.qos('latch'))
        self.create_subscription(String, smt.DISPOSITION, self.on_disposition, smt.qos(smt.DISPOSITION))
        self.create_subscription(Bool, smt.ESTOP_STATE, self.on_estop, smt.qos('state'))
        self.create_service(Trigger, smt.SPAWN_PANEL, self.srv_spawn)
        self.create_service(Trigger, smt.AMR_SHIP, self.srv_ship)
        self.create_timer(1.0, self.publish_states)
        self.dirty = True
        self.create_timer(0.1, lambda: self.dirty and self.publish_states())

    # ---------------------------------------------------------------- 공통
    @staticmethod
    def _fresh_nest():
        return {'tripler': True, 'assembly_id': None, 'state': 'empty', 'fixed': False, 'slots': [None, None, None]}

    def wait(self, sec):
        """배속을 반영해 기다린다. 긴급 정지 동안은 시간이 흐르지 않는다."""
        left = sec / self.a.speed
        while left > 0:
            if not self.alive:
                raise Stop()
            if not self.estop:
                left -= 0.05
            time.sleep(0.05)

    def changed(self):
        self.dirty = True

    def emit(self, src, typ, **fields):
        with self.lock:
            self.seq[src] += 1
            d = smt.event(src, self.seq[src], typ, **fields)
        self.pub[smt.EVENT].publish(String(data=smt.dumps(d)))
        self.get_logger().info(f'[{src} #{d["seq"]}] {typ} {json.dumps(fields, ensure_ascii=False)}')

    def publish_states(self):
        with self.lock:
            self.dirty = False
            stage_steps = {'spawned': '02', 'to_aoi': '02', 'at_aoi': '03', 'shuttle': '04', 'cutting': '05', 'clamping': '05'}
            steps = sorted({stage_steps[p['stage']] for p in self.panels if p['stage'] in stage_steps})
            line = {
                'state': 'ESTOP' if self.estop else ('RUNNING' if self.panels or self.pick else 'IDLE'),
                'active_steps': steps, 'spawn_free': self.spawn_free(),
                'panels': [{'panel_id': p['panel_id'], 'stage': p['stage']} for p in self.panels],
                'pick_station': {'panel_id': self.pick['panel_id'] if self.pick else None,
                                 'clamped': self.pick is not None, 'pick_ready': bool(self.pick and self.pick['stage'] == 'pick_ready'),
                                 'picked': list(self.picked), 'frame_removed': self.frame_removed},
                'message': '',
            }
            amr = dict(self.amr, place_allowed={k: self.place_allowed(k)[0] for k in ('NG', 'REPAIR', 'PRODUCT')})
            robot = {'robots': {r: {k: v for k, v in st.items()} for r, st in self.robots.items()},
                     'zones': {z: (o if o in ('A', 'B') else None) for z, o in self.zones.items()},   # AMR 의 점유는 S2 state 로
                     'ok_buffer': list(self.ok_buffer),
                     'nest': json.loads(json.dumps(self.nest)), 'scrap_count': self.scrap, 'order': 'default'}
            for r in robot['robots'].values():
                if self.estop:
                    r['state'] = 'estop'
        self.pub[smt.LINE_STATE].publish(String(data=smt.dumps(line)))
        self.pub[smt.AMR_STATE].publish(String(data=smt.dumps(amr)))
        self.pub[smt.ROBOT_STATE].publish(String(data=smt.dumps(robot)))

    def set_robot(self, r, state, task, step=None, item=None, target=None):
        with self.lock:
            self.robots[r] = {'state': state, 'step': step, 'task': task, 'item': item, 'target': target}
            self.changed()

    def acquire(self, zone, who):
        with self.cv:
            while self.zones[zone] not in (None, who) or (zone == 'amr_block' and self.amr['state'] != 'docked'):
                self.cv.wait(0.1)
                if not self.alive:
                    raise Stop()
            self.zones[zone] = who
            if zone == 'amr_block':
                self.amr['robots_clear'] = False
            self.changed()

    def release(self, zone):
        with self.cv:
            self.zones[zone] = None
            if zone == 'amr_block':
                self.amr['robots_clear'] = True
            self.cv.notify_all()
            self.changed()

    # ---------------------------------------------------------------- ROS 입력
    def on_estop(self, msg):
        with self.lock:
            self.estop = bool(msg.data)
            self.changed()
        self.get_logger().warn(f'⑰ 긴급 정지 = {self.estop}')

    def on_disposition(self, msg):
        try:
            d = smt.loads(msg.data)
        except ValueError as e:
            self.get_logger().error(str(e))
            return
        probs = smt.check(smt.DISPOSITION, d)
        if probs:
            self.get_logger().error(f'S7 약속과 다름: {probs}')
            return
        with self.cv:
            for p in self.panels + ([self.pick] if self.pick else []):
                if p['panel_id'] == d['panel_id'] and p['disp'] is None:
                    p['disp'] = [u['disposition'] for u in sorted(d['units'], key=lambda u: u['unit_index'])]
                    self.get_logger().info(f'S7 패널 {d["panel_id"]} 처분 {p["disp"]} ({d["source"]})')
            self.cv.notify_all()

    def spawn_free(self):
        return not any(p['stage'] in ('spawned', 'to_aoi', 'at_aoi') for p in self.panels)

    def spawn(self):
        with self.lock:
            if self.estop:
                return False, '긴급 정지 중'
            if not self.spawn_free():
                return False, '스폰 자리(레일 시작 ~ AOI)에 패널이 있습니다'
            pid = self.next_panel
            self.next_panel += 1
            units = [random.choice([0, 0, 0, 0, 1, 2, 3]) for _ in range(6)] if self.a.units == 'random' \
                else [int(x) for x in self.a.units.split(',')]
            panel = {'panel_id': pid, 'stage': 'spawned', 'units': units, 'disp': None}
            self.panels.append(panel)
            self.changed()
        self.emit('line', 'panel_spawned', panel_id=pid)
        threading.Thread(target=self.run_line, args=(panel,), daemon=True).start()
        return True, pid

    def srv_spawn(self, req, res):
        ok, v = self.spawn()
        res.success = ok
        res.message = json.dumps({'panel_id': v}) if ok else v
        return res

    def srv_ship(self, req, res):
        with self.lock:
            if self.estop:
                res.success, res.message = False, '긴급 정지 중'
            elif self.amr['state'] != 'docked':
                res.success, res.message = False, f'AMR 이 {self.amr["state"]} 상태'
            elif not self.unshipped():
                res.success, res.message = False, 'AMR 트레이가 비어 있습니다'
            else:
                self.ship_req = 'manual'
                res.success, res.message = True, '반출 요청 받음 (두 팔이 물러나면 떠남)'
        return res

    # ---------------------------------------------------------------- 라인 02 ~ 05
    def stage(self, panel, st):
        with self.lock:
            panel['stage'] = st
            self.changed()

    def run_line(self, panel):
        try:
            pid = panel['panel_id']
            self.stage(panel, 'to_aoi')
            self.wait(3)
            self.stage(panel, 'at_aoi')
            self.wait(0.5)
            info = smt.EXAMPLES[smt.PANEL_INFO].copy()
            info.pop('v')
            info.pop('t')
            info['panel_id'] = pid
            self.pub[smt.PANEL_INFO].publish(String(data=smt.dumps(info)))
            if self.snap_pub:
                self.publish_snapshot(pid, info['image'])
            self.pub[smt.GROUND_TRUTH].publish(String(data=smt.dumps({'panel_id': pid, 'units': [
                {'unit_index': i, 'label': lb, **({'asset': ASSET[lb]} if ASSET[lb] else {})}
                for i, lb in enumerate(panel['units'])]})))
            self.emit('line', 'aoi_captured', panel_id=pid, stop_err_mm=round(random.uniform(0.1, 1.2), 2))
            if self.a.self_disposition:
                panel['disp'] = [smt.LABEL_TO_DISPOSITION[lb] for lb in panel['units']]
            self.wait(1)
            self.stage(panel, 'shuttle')
            self.wait(2)
            self.emit('line', 'panel_handed', panel_id=pid)
            self.stage(panel, 'cutting')
            self.wait(2)
            with self.cv:                                     # 픽업 스테이션이 빌 때까지
                while self.pick is not None:
                    self.cv.wait(0.1)
                    if not self.alive:
                        raise Stop()
                self.panels.remove(panel)
                self.pick = panel
                self.picked = [False] * 6
                self.frame_removed = False
                panel['stage'] = 'clamping'
                self.changed()
            self.wait(1.5)
            self.stage(panel, 'pick_ready')
            self.emit('line', 'pick_ready', panel_id=pid)
            threading.Thread(target=self.run_robot_a, args=(panel,), daemon=True).start()
        except Stop:
            pass

    def publish_snapshot(self, pid, img):
        from sensor_msgs.msg import Image
        m = self.PcbImage()
        m.pcb_id, m.line_id, m.board_type = pid, 1, smt.PANEL_BOARD_TYPE
        if self.a.image:                                   # 실제 사진 (Isaac --save-images 로 뽑은 PNG 등)
            import cv2
            rgb = cv2.cvtColor(cv2.imread(self.a.image, cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)
            h, w = rgb.shape[:2]
            m.image = Image(height=h, width=w, encoding='rgb8', is_bigendian=0, step=w * 3, data=rgb.tobytes())
        else:                                              # 회색 그림 (배관 시험용)
            w, h = img['width'], img['height']
            m.image = Image(height=h, width=w, encoding='rgb8', is_bigendian=0, step=w * 3, data=bytes([96]) * (w * h * 3))
        if self.a.depth:                                   # 32FC1, m (⑥ 약속 그대로)
            import numpy as np
            d = np.load(self.a.depth).astype('<f4')
            m.depth = Image(height=d.shape[0], width=d.shape[1], encoding='32FC1', is_bigendian=0,
                            step=d.shape[1] * 4, data=d.tobytes())
        self.snap_pub.publish(m)

    # ---------------------------------------------------------------- AMR (14)
    def unshipped(self):
        return [it for st in self.amr['slots'].values() for it in st['pockets'] if it and it not in self.shipped]

    def place_allowed(self, kind):
        a = self.amr
        if not a['docked'] or a['state'] != 'docked':
            return False, 'AMR 도킹 전', None, None
        if not a['locked']:
            return False, '트레이 잠금 전', None, None
        for s in smt.usable_amr_slots(kind):
            st = a['slots'][s]
            if st['present'] and None in st['pockets']:
                return True, '', s, st['pockets'].index(None)
        return False, f'{kind} 트레이 빈 포켓 없음', None, None

    def amr_loop(self):
        try:
            while self.alive:
                time.sleep(0.1)
                with self.cv:
                    full = any(not self.place_allowed(k)[0] for k in ('NG', 'REPAIR', 'PRODUCT')) and self.amr['state'] == 'docked' \
                        and bool(self.unshipped())            # 실어 갈 것이 없으면 떠나지 않는다 (하역 안 하는 AMR 이 계속 도는 것 방지)
                    if self.ship_req is None and full:
                        self.ship_req = 'full'
                    if self.ship_req is None:
                        continue
                    reason, self.ship_req = self.ship_req, None
                    sid = self.amr['shipment_id']
                self.emit('amr', 'ship_requested', shipment_id=sid, reason=reason)
                with self.cv:                                   # 두 팔이 물러날 때까지 (S12 / SR-16)
                    while self.zones['amr_block'] is not None:
                        self.cv.wait(0.1)
                    self.zones['amr_block'] = 'AMR'
                    items = [{'slot': s, 'pocket': i, 'item_id': it} for s, st in self.amr['slots'].items()
                             for i, it in enumerate(st['pockets']) if it]
                    self.amr.update(state='departing', reason=reason)
                    self.shipped |= {it['item_id'] for it in items}
                    self.changed()
                self.emit('amr', 'tray_locked', locked=True)
                self.emit('amr', 'amr_departed', shipment_id=sid, items=items)   # 실려 있는 것 전부 (전에 실어 간 것도)
                with self.lock:
                    self.amr.update(docked=False)
                for st, sec in (('departing', 1), ('away', 1), ('unloading', 2)):   # Isaac 답 A-5 의 상태 순서
                    with self.lock:
                        self.amr['state'] = st
                        self.changed()
                    self.wait(sec)
                self.emit('amr', 'amr_unloaded', shipment_id=sid)
                with self.lock:
                    self.amr['state'] = 'returning'
                    if not self.a.no_unload:
                        self.amr['slots'] = smt.empty_amr_slots()
                        self.shipped.clear()
                    self.changed()
                self.wait(1)
                with self.lock:
                    self.amr['state'] = 'arriving'
                    self.changed()
                self.wait(1)
                self.emit('amr', 'amr_returned', shipment_id=sid)
                with self.cv:
                    self.amr.update(state='docked', docked=True, locked=True, shipment_id=sid + 1, reason='')
                    refill = [] if self.a.no_tripler_supply else [i for i, t in enumerate(self.nest) if not t['tripler']]
                    for i in refill:
                        self.nest[i] = self._fresh_nest()
                    self.zones['amr_block'] = None
                    self.cv.notify_all()
                    self.changed()
                self.emit('amr', 'amr_docked')
                if refill or self.a.no_tripler_supply:
                    self.emit('amr', 'tripler_supplied', nest=refill)      # Isaac 은 보충하지 않아도 nest: [] 로 보낸다
        except Stop:
            pass

    def place_on_amr(self, who, kind, item, step):
        """AMR 에 놓을 자리가 날 때까지 기다렸다가 (slot, pocket) 을 차지한다."""
        told = False
        while True:
            with self.cv:
                ok, why, slot, pocket = self.place_allowed(kind)
                if ok and self.zones['amr_block'] in (None, who):
                    self.zones['amr_block'] = who
                    self.amr['robots_clear'] = False
                    self.changed()
                    return slot, pocket
            if not ok and not told:
                told = True
                self.set_robot(who, 'wait', f'AMR 기다림 ({why})', step, item if '-' in item else None)
                if who == 'A':
                    self.emit('robot', 'unit_deferred', robot='A', board_id=item, reason=why)
            self.wait(0.3)

    # ---------------------------------------------------------------- 로봇 A (06 ~ 09)
    def run_robot_a(self, panel):
        try:
            pid = panel['panel_id']
            while panel['disp'] is None:                        # S7 처분을 기다린다
                self.set_robot('A', 'wait', f'패널 {pid} 판정(S7) 기다림', '06')
                self.wait(0.5)
            order = sorted(range(6), key=lambda i: (panel['disp'][i] != 'OK', i))   # OK 먼저 (기본 순서)
            for i in order:
                d = panel['disp'][i]
                bid = smt.board_id(pid, i)
                step = '06' if d == 'OK' else '07'
                self.set_robot('A', 'busy', f'{bid} 집는 중', step, bid)
                self.wait(1)
                with self.lock:
                    self.picked[i] = True
                    self.changed()
                self.emit('robot', 'unit_picked', robot='A', board_id=bid)
                if d == 'OK':
                    while True:
                        self.acquire('ok_buffer', 'A')
                        if None in self.ok_buffer:
                            break
                        self.release('ok_buffer')
                        self.set_robot('A', 'wait', 'OK 버퍼 가득 (B 기다림)', step, bid)
                        self.wait(0.5)
                    k = self.ok_buffer.index(None)
                    self.set_robot('A', 'busy', 'OK 버퍼에 놓는 중', step, bid, f'ok_buffer p{k}')
                    self.wait(1)
                    with self.lock:
                        self.ok_buffer[k] = bid
                    self.release('ok_buffer')
                    self.emit('robot', 'unit_placed', robot='A', board_id=bid, disposition='OK', dest='ok_buffer',
                              slot=None, pocket=k)
                else:
                    slot, pocket = self.place_on_amr('A', d, bid, step)
                    self.set_robot('A', 'busy', f'{d} 를 AMR 에 놓는 중', step, bid, f'AMR {slot} p{pocket}')
                    self.wait(1.2)
                    with self.lock:
                        self.amr['slots'][slot]['pockets'][pocket] = bid
                    self.release('amr_block')
                    self.emit('robot', 'unit_placed', robot='A', board_id=bid, disposition=d, dest='amr',
                              slot=slot, pocket=pocket)
            self.set_robot('A', 'busy', '빈 프레임 → 스크랩함', '09')
            self.wait(1.5)
            with self.cv:
                self.scrap += 1
                self.frame_removed = True
                self.pick = None
                self.cv.notify_all()
                self.changed()
            self.emit('robot', 'frame_scrapped', robot='A', panel_id=pid)
            self.emit('line', 'frame_removed', panel_id=pid)
            self.set_robot('A', 'idle', '대기')
        except Stop:
            pass

    # ---------------------------------------------------------------- 로봇 B (10 ~ 13)
    def robot_b_loop(self):
        try:
            while self.alive:
                with self.lock:
                    n = next((i for i, t in enumerate(self.nest) if t['tripler']), None)
                if n is None:
                    self.set_robot('B', 'wait', 'Tripler 없음 (AMR 보충 기다림)', '10')
                    with self.lock:
                        if self.amr['state'] == 'docked' and self.ship_req is None and self.unshipped() \
                                and not self.a.no_tripler_supply:
                            self.ship_req = 'full'
                    self.wait(1)
                    continue
                with self.lock:                                  # 새 Tripler 는 OK 3 장을 채울 수 있을 때만 (팀 결정 9 번 기본값)
                    ok_buf = sum(1 for x in self.ok_buffer if x)
                    ok_pick = 0
                    if self.pick and self.pick['disp']:
                        ok_pick = sum(1 for i, d in enumerate(self.pick['disp']) if d == 'OK' and not self.picked[i])
                    more = bool(self.panels)                     # 라인에 패널이 더 있다
                if ok_buf + ok_pick < 3 and not more or not ok_buf:
                    self.set_robot('B', 'idle' if not ok_buf else 'wait',
                                   'OK 기다림' if not ok_buf else f'OK {ok_buf + ok_pick} 장뿐 · 3 장이 모여야 조립 시작', '10')
                    self.wait(0.5)
                    continue
                t = self.nest[n]
                with self.lock:
                    aid = self.next_asm
                    self.next_asm += 1
                    t.update(assembly_id=aid, state='assembling', fixed=True)
                self.set_robot('B', 'busy', f'Tripler {n} 확인 · 고정', '10')
                self.wait(1)
                self.emit('robot', 'tripler_fixed', robot='B', nest=n, assembly_id=aid)
                for slot in range(3):
                    step = '11' if slot < 2 else '12'
                    while not any(self.ok_buffer):
                        self.set_robot('B', 'wait', f'OK 기다림 (슬롯 {slot})', step)
                        self.wait(0.5)
                    self.acquire('ok_buffer', 'B')
                    k = next(i for i, b in enumerate(self.ok_buffer) if b)
                    bid = self.ok_buffer[k]
                    self.set_robot('B', 'busy', f'OK 버퍼 p{k} 에서 집는 중', step, bid)
                    self.wait(1)
                    with self.lock:
                        self.ok_buffer[k] = None
                    self.release('ok_buffer')
                    self.emit('robot', 'board_taken', robot='B', board_id=bid, pocket=k)
                    attempt = 0
                    while True:
                        attempt += 1
                        self.set_robot('B', 'busy', f'슬롯 {slot} 정렬 · 삽입 ({attempt})', step, bid, f'네스트 {n} 슬롯 {slot}')
                        self.wait(1.2)
                        ok = random.random() > 0.15 or attempt >= 3
                        exy = round(random.uniform(0.02, 0.25) if ok else random.uniform(0.31, 0.6), 2)
                        edeg = round(random.uniform(0.0, 0.4), 1)
                        self.emit('robot', 'insert_attempt', robot='B', assembly_id=aid, slot=slot, board_id=bid,
                                  ok=ok, err_xy_mm=exy, err_deg=edeg, attempt=attempt, depth_mm=6.0 if ok else 0.0)
                        if ok:
                            break
                    with self.lock:
                        t['slots'][slot] = {'board_id': bid, 'seated': True, 'err_xy_mm': exy, 'err_deg': edeg, 'attempts': attempt}
                        self.changed()
                boards = [s['board_id'] for s in t['slots']]
                with self.lock:
                    t['state'] = 'done'
                self.emit('robot', 'assembly_done', assembly_id=aid, nest=n, boards=boards, result='pass')
                slot, pocket = self.place_on_amr('B', 'PRODUCT', smt.assembly_item(aid), '13')
                self.set_robot('B', 'busy', '완제품을 AMR 에 놓는 중', '13', None, f'AMR {slot} p{pocket}')
                self.wait(1.5)
                with self.lock:
                    self.amr['slots'][slot]['pockets'][pocket] = smt.assembly_item(aid)
                    self.nest[n] = {'tripler': False, 'assembly_id': None, 'state': 'empty', 'fixed': False, 'slots': [None] * 3}
                self.release('amr_block')
                self.emit('robot', 'assembly_placed', robot='B', assembly_id=aid, slot=slot, pocket=pocket)
                self.set_robot('B', 'idle', '대기')
        except Stop:
            pass


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--speed', type=float, default=4.0)
    ap.add_argument('--units', default=','.join(map(str, DEMO_UNITS)))
    ap.add_argument('--self-disposition', action='store_true', help='S7 을 기다리지 않고 정답으로 처분 (시스템 모니터 없이)')
    ap.add_argument('--auto', type=int, default=0, help='S11 없이 혼자 패널 N 장을 낸다')
    ap.add_argument('--snapshot', action='store_true', help='⑥ /inspection/snapshot 도 낸다 (pcb_interfaces 필요)')
    ap.add_argument('--image', help='⑥ 에 실을 사진 파일 (없으면 회색). S5 의 image 크기는 예시값 그대로')
    ap.add_argument('--depth', help='⑥ depth 에 실을 .npy (m, float32)')
    ap.add_argument('--no-unload', action='store_true', help='AMR 이 하역하지 않고 실은 것을 그대로 싣고 돌아온다 (지금 Isaac)')
    ap.add_argument('--no-tripler-supply', action='store_true', help='Tripler 를 보충하지 않는다 (지금 Isaac, 조립체 최대 2 개)')
    ap.add_argument('--isaac-now', action='store_true', help='= --no-unload --no-tripler-supply (2026-12-01 Isaac 답 A-2)')
    a = ap.parse_args()
    if a.isaac_now:
        a.no_unload = a.no_tripler_supply = True
    rclpy.init()
    node = FakeCell(a)
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=node.amr_loop, daemon=True).start()
    threading.Thread(target=node.robot_b_loop, daemon=True).start()
    if a.auto:
        def auto():
            n = 0
            while n < a.auto and node.alive:
                ok, _ = node.spawn()
                n += ok
                time.sleep(1.0)
        threading.Thread(target=auto, daemon=True).start()
    node.get_logger().info(f'가짜 SMT 셀 시작 (배속 {a.speed}, 유닛 {a.units}, 자체 처분 {a.self_disposition})')
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.alive = False
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
