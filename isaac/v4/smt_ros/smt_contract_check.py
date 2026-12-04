#!/usr/bin/env python3
"""SMT 약속 검사기: /smt 토픽을 모두 구독해 JSON 칸, QoS, 박동, 사건 번호, 서비스가 약속대로인지 본다.

받기만 한다 (아무것도 발행하거나 부르지 않는다). 이 PC 안에서만:
    export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    python3 smt_contract_check.py --duration 60          # 60 초 듣고 보고서, 문제가 있으면 끝 코드 1
    python3 smt_contract_check.py --duration 60 -v       # 받은 것마다 한 줄
    python3 smt_contract_check.py --expect S1,S2,S3,S4,S5,S8,S11,S12   # 이 번호가 안 보이면 FAIL (Isaac 시험)
"""
import argparse
import collections
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String

import smt_contract as smt

STATE_GAP_LIMIT = smt.OFFLINE_AFTER_S


class Checker(Node):
    def __init__(self, a):
        super().__init__('smt_contract_check')
        self.a = a
        self.count = collections.Counter()
        self.problems = collections.defaultdict(list)      # 토픽 -> [글]
        self.last = {}
        self.max_gap = collections.defaultdict(float)
        self.seq = {}
        self.gaps = []
        self.event_types = collections.Counter()
        self.info_panels = {}                                # S5 panel_id -> 받은 시각
        self.snap_order = []
        for topic in smt.TOPICS:
            self.create_subscription(String, topic, lambda m, t=topic: self.on_msg(t, m), smt.qos(topic))
        try:
            from pcb_interfaces.msg import PcbImage
            self.create_subscription(PcbImage, smt.SNAPSHOT, self.on_snapshot, smt.qos('latch'))
            self.has_pcb = True
        except ImportError:
            self.has_pcb = False

    def on_msg(self, topic, msg):
        now = time.monotonic()
        self.count[topic] += 1
        if topic in self.last:
            self.max_gap[topic] = max(self.max_gap[topic], now - self.last[topic])
        self.last[topic] = now
        try:
            d = smt.loads(msg.data)
        except Exception as e:                                # noqa: BLE001 (JSON 오류, 버전 오류 모두)
            self.add(topic, f'읽지 못함: {e}')
            return
        probs = smt.check(topic, d)
        for p in probs:
            self.add(topic, p)
        if topic == smt.EVENT and not probs:
            self.event_types[d['type']] += 1
            src, seq = d['src'], d['seq']
            if src in self.seq and seq != self.seq[src] + 1:
                self.gaps.append(f'{src}: seq {self.seq[src]} 다음이 {seq}')
            self.seq[src] = seq
        if topic == smt.PANEL_INFO and not probs:
            self.info_panels[d['panel_id']] = now
        if self.a.verbose:
            extra = d.get('type') or d.get('state') or d.get('panel_id') or ''
            print(f'{smt.TOPICS[topic][0]:4} {topic:28} {extra}  {"OK" if not probs else probs[:2]}')

    def on_snapshot(self, m):
        self.count[smt.SNAPSHOT] += 1
        if m.board_type != smt.PANEL_BOARD_TYPE:
            return                                            # 예전 셀 사진
        if m.pcb_id not in self.info_panels:
            self.add(smt.SNAPSHOT, f'⑥ panel_id {m.pcb_id}: S5 panel_info 보다 먼저 왔다 (S5 를 먼저 보낼 것)')
        if self.a.verbose:
            print(f'⑥    {smt.SNAPSHOT:28} panel {m.pcb_id} {m.image.width}x{m.image.height} depth {m.depth.width}x{m.depth.height}')

    def add(self, topic, text):
        if len(self.problems[topic]) < 20:
            self.problems[topic].append(text)

    def qos_report(self):
        out = []
        want = {'state': (ReliabilityPolicy.RELIABLE, DurabilityPolicy.TRANSIENT_LOCAL),
                'latch': (ReliabilityPolicy.RELIABLE, DurabilityPolicy.TRANSIENT_LOCAL),
                'event': (ReliabilityPolicy.RELIABLE, DurabilityPolicy.VOLATILE),
                'default': (ReliabilityPolicy.RELIABLE, DurabilityPolicy.VOLATILE)}
        for topic, (no, kind, *_rest) in smt.TOPICS.items():
            pubs = [p for p in self.get_publishers_info_by_topic(topic) if p.node_name != self.get_name()]
            for p in pubs:
                rel, dur = p.qos_profile.reliability, p.qos_profile.durability
                if (rel, dur) != want[kind]:
                    out.append(f'{no} {topic}: {p.node_name} 의 QoS {rel.name}/{dur.name} (약속 {want[kind][0].name}/{want[kind][1].name})')
                if str(p.topic_type) != 'std_msgs/msg/String':
                    out.append(f'{no} {topic}: {p.node_name} 의 타입 {p.topic_type} (약속 std_msgs/msg/String)')
            if topic != smt.EVENT and len({p.node_name for p in pubs}) > 1:   # S4 는 라인·로봇이 따로 내도 된다 (src 별 seq)
                out.append(f'{no} {topic}: 발행 노드가 {len(pubs)} 개 ({", ".join(sorted({p.node_name for p in pubs}))})')
        return out

    def services_seen(self):
        names = dict(self.get_service_names_and_types())
        return {no: (name in names and 'std_srvs/srv/Trigger' in names[name]) for name, (no, *_r) in smt.SERVICES.items()}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--duration', type=float, default=30.0)
    ap.add_argument('--expect', default='', help='꼭 보여야 하는 번호 (예: S1,S2,S3,S4,S5,S8,S11,S12)')
    ap.add_argument('-v', '--verbose', action='store_true')
    a = ap.parse_args()
    rclpy.init()
    n = Checker(a)
    end = time.monotonic() + a.duration
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    qos_probs = n.qos_report()
    srv = n.services_seen()
    bad = 0
    print(f'\n===== SMT 약속 검사 (v{smt.VERSION}, {a.duration:.0f} 초) =====')
    for topic, (no, kind, frm, to, when) in smt.TOPICS.items():
        c = n.count[topic]
        probs = n.problems.get(topic, [])
        gap = n.max_gap.get(topic, 0.0)
        gap_bad = kind == 'state' and c > 1 and gap > STATE_GAP_LIMIT
        mark = 'FAIL' if probs or gap_bad else ('PASS' if c else ' -- ')
        bad += mark == 'FAIL'
        gap_txt = f', 최대 간격 {gap:.1f} s' + (f' (> {STATE_GAP_LIMIT} s)' if gap_bad else '') if kind == 'state' and c > 1 else ''
        print(f'{mark} {no:4} {topic:28} {c:5} 개{gap_txt}')
        for p in probs[:5]:
            print(f'       - {p}')
    if n.has_pcb:
        c = n.count[smt.SNAPSHOT]
        probs = n.problems.get(smt.SNAPSHOT, [])
        bad += bool(probs)
        print(f'{"FAIL" if probs else ("PASS" if c else " -- ")} ⑥    {smt.SNAPSHOT:28} {c:5} 개')
        for p in probs[:5]:
            print(f'       - {p}')
    for no, ok in srv.items():
        print(f'{"PASS" if ok else " -- "} {no:4} 서비스 {"보임" if ok else "안 보임"}')
    if n.event_types:
        print('사건: ' + ', '.join(f'{k} {v}' for k, v in sorted(n.event_types.items())))
    unused = sorted(set(smt.EVENT_FIELDS) - set(n.event_types))
    if unused:
        print('안 나온 사건: ' + ', '.join(unused))
    for g in n.gaps:
        print(f'FAIL 사건 번호 빠짐: {g}')
        bad += 1
    for q in qos_probs:
        print(f'FAIL {q}')
        bad += 1
    seen = {smt.TOPICS[t][0] for t in smt.TOPICS if n.count[t]} | {k for k, v in srv.items() if v}
    for want in [x.strip() for x in a.expect.split(',') if x.strip()]:
        if want not in seen:
            print(f'FAIL {want} 이(가) 보이지 않음')
            bad += 1
    print('결과:', 'PASS' if not bad else f'FAIL ({bad})')
    n.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if not bad else 1)


if __name__ == '__main__':
    main()
