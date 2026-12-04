#!/usr/bin/env python3
"""Isaac 의 SMT 연결 층을 이 PC 안에서 시험한다 (팀이 준 smt_contract_check.py 를 받기 전에 쓰는 임시 검사기)

    Isaac:  isaac_python run_scene_v4.py --ros --self-disposition      (도메인 99, LOCALHOST)
    검사:   source /opt/ros/jazzy/setup.bash
            python3 smt_ros/smt_local_check.py --spawn 1 --duration 400 [--ship] [--disposition] [--estop-at 30]

하는 일: /smt 토픽과 ⑥ 을 받아 smt_contract.check 로 검사하고, 토픽별 개수 / 사건 순서 / 마지막 상태를 출력한다.
    --spawn N        S11 을 N 번 부른다 (거절되면 1 초 뒤 다시)
    --disposition    S8 정답을 받으면 그대로 처분해 S7 로 보낸다 (시스템 모니터 흉내. Isaac 을 --self-disposition 없이 켰을 때)
    --ship           조립체가 AMR 에 놓이면 (assembly_placed) S12 를 부른다
    --estop-at T     시작 T 초 뒤 ⑰ 을 true 로, 5 초 뒤 false 로 보낸다
    --until TYPE     그 사건이 오면 끝낸다 (기본: --ship 이면 amr_docked 두 번째, 아니면 assembly_placed)
"""
import argparse
import json
import sys
import time
from pathlib import Path

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

sys.path.insert(0, str(Path(__file__).resolve().parent))
import smt_contract as smt

parser = argparse.ArgumentParser()
parser.add_argument("--spawn", type=int, default=1)
parser.add_argument("--duration", type=float, default=400.0, help="벽시계 초")
parser.add_argument("--disposition", action="store_true")
parser.add_argument("--ship", action="store_true")
parser.add_argument("--estop-at", type=float, default=0.0)
parser.add_argument("--until", default="")
args = parser.parse_args()

rclpy.init()
node = rclpy.create_node("smt_local_check")
count, bad, events, last = {}, [], [], {}
snapshots = []


def on(topic):
    def cb(msg):
        count[topic] = count.get(topic, 0) + 1
        try:
            d = smt.loads(msg.data)
        except ValueError as e:
            bad.append((topic, str(e)))
            return
        problems = smt.check(topic, d)
        if problems:
            bad.append((topic, problems[:3]))
        last[topic] = d
        if topic == smt.EVENT:
            events.append(d)
            print(f"  사건 {d['src']:5s} #{d['seq']:<3d} {d['type']:16s} " + json.dumps({k: v for k, v in d.items() if k not in ('v', 't', 'src', 'seq', 'type')}, ensure_ascii=False)[:150], flush=True)
        if topic == smt.GROUND_TRUTH and args.disposition:
            units = [dict(unit_index=u["unit_index"], disposition=smt.LABEL_TO_DISPOSITION[u["label"]], label=u["label"], confidence=1.0, reason="truth") for u in d["units"]]
            pub_disp.publish(String(data=smt.dumps(dict(panel_id=d["panel_id"], source="truth", units=units))))
            print(f"  -> S7 처분 보냄 (패널 {d['panel_id']})", flush=True)
    return cb


for topic in (smt.LINE_STATE, smt.AMR_STATE, smt.ROBOT_STATE, smt.EVENT, smt.PANEL_INFO, smt.GROUND_TRUTH):
    node.create_subscription(String, topic, on(topic), smt.qos(topic))
from pcb_interfaces.msg import PcbImage

node.create_subscription(PcbImage, smt.SNAPSHOT, lambda m: snapshots.append((m.pcb_id, m.board_type, m.image.width, m.image.height, m.image.encoding, m.depth.width, m.depth.encoding)), smt.qos("latch"))
pub_disp = node.create_publisher(String, smt.DISPOSITION, smt.qos(smt.DISPOSITION))
pub_estop = node.create_publisher(Bool, smt.ESTOP_STATE, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
spawn, ship = node.create_client(Trigger, smt.SPAWN_PANEL), node.create_client(Trigger, smt.AMR_SHIP)

t0 = time.time()
spawned, next_spawn, pending, shipped, estop_phase = 0, 3.0, None, False, 0
until = args.until or ("amr_docked" if args.ship else "assembly_placed")
print(f"검사 시작: S11 {args.spawn} 번, 끝나는 사건 {until}, 최대 {args.duration:.0f} 초", flush=True)
while rclpy.ok() and time.time() - t0 < args.duration:
    rclpy.spin_once(node, timeout_sec=0.1)
    now = time.time() - t0
    if pending is not None and pending[1].done():
        res = pending[1].result()
        print(f"  {pending[0]} 응답: success={res.success} message={res.message}", flush=True)
        if pending[0] == "S11" and res.success:
            spawned += 1
        pending = None
    if pending is None and spawned < args.spawn and now >= next_spawn and spawn.service_is_ready():
        pending, next_spawn = ("S11", spawn.call_async(Trigger.Request())), now + 2.0
    if args.ship and not shipped and pending is None and any(e["type"] == "assembly_placed" for e in events) and ship.service_is_ready():
        pending, shipped = ("S12", ship.call_async(Trigger.Request())), True
    if args.estop_at and estop_phase == 0 and now >= args.estop_at:
        pub_estop.publish(Bool(data=True)); estop_phase = 1
        print("  -> ⑰ 긴급 정지 true", flush=True)
    if estop_phase == 1 and now >= args.estop_at + 5.0:
        pub_estop.publish(Bool(data=False)); estop_phase = 2
        print("  -> ⑰ 긴급 정지 false", flush=True)
    if any(e["type"] == until for e in events) and (until != "amr_docked" or shipped):
        t_end = time.time()
        while time.time() - t_end < 2.5:                          # 마지막 상태를 받는다
            rclpy.spin_once(node, timeout_sec=0.1)
        break

print("\n--- 토픽별 받은 수")
for topic in (smt.LINE_STATE, smt.AMR_STATE, smt.ROBOT_STATE, smt.EVENT, smt.PANEL_INFO, smt.GROUND_TRUTH):
    print(f"  {smt.TOPICS[topic][0]:4s} {topic:28s} {count.get(topic, 0)}")
print(f"  ⑥   {smt.SNAPSHOT:28s} {len(snapshots)}  {snapshots[:2]}")
print("--- 사건 순서:", " -> ".join(e["type"] for e in events))
seq_ok = all([e["seq"] for e in events if e["src"] == src] == list(range(1, 1 + sum(e["src"] == src for e in events))) for src in ("line", "amr", "robot"))
print("--- seq 가 src 마다 1 부터 빠짐없이:", seq_ok)
if smt.AMR_STATE in last:
    s = last[smt.AMR_STATE]
    print("--- 마지막 S2:", s["state"], {k: v["pockets"] for k, v in s["slots"].items() if any(v["pockets"])})
if smt.ROBOT_STATE in last:
    s = last[smt.ROBOT_STATE]
    print("--- 마지막 S3: OK 버퍼", s["ok_buffer"], "| 네스트", [(n["state"], n["assembly_id"], n["tripler"]) for n in s["nest"]], "| 스크랩", s["scrap_count"],
          "| A", s["robots"]["A"]["state"], s["robots"]["A"]["task"], "| B", s["robots"]["B"]["state"], s["robots"]["B"]["task"])
if smt.PANEL_INFO in last:
    s = last[smt.PANEL_INFO]
    print("--- S5:", s["image"], "유닛 0", s["units"][0], "피듀셜", s["fiducials_px"])
print(f"--- 약속과 다른 것 {len(bad)} 건", bad[:5])
need = [smt.LINE_STATE, smt.AMR_STATE, smt.ROBOT_STATE, smt.EVENT, smt.PANEL_INFO, smt.GROUND_TRUTH]
ok = not bad and seq_ok and all(count.get(tp, 0) > 0 for tp in need) and snapshots and any(e["type"] == until for e in events)
print("결과:", "PASS" if ok else "FAIL")
node.destroy_node()
rclpy.shutdown()
sys.exit(0 if ok else 1)
