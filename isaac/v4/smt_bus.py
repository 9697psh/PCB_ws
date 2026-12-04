"""[미니 SMT 셀] 셀 메시지 버스 (4 차, 2026-12-04)

사용자: "실제 상황처럼 로봇끼리의 통신을 해도 되고, 아니면 카메라 위치 좌표 정보를 주고 받는것처럼 시스템과 진행해도 되고"
-> 셀 안의 장치 (라인, 스카라 A, 스카라 B, 로봇 B, 트레이 레인, 카메라) 가 이 버스로 짧은 JSON 메시지를 주고받는다.
   - 같은 프로세스 안에서는 구독 함수를 바로 부른다 (시뮬레이션 스텝과 같은 시각)
   - ROS 를 켜면 /smt/cell_msgs (std_msgs/String, JSON) 로도 낸다 (팀 약속 smt_contract 와는 따로. 시험용)
   - 모든 메시지는 BUS.log 에 남고 끝날 때 docs/perf/<이름>_bus.jsonl 로 쓴다

메시지 (kind):
  panel_seen     스카라 A 카메라: 픽업 스테이션 패널 자세 (x, y, yaw) 와 실제와의 차이
  ok_drop        스카라 A -> 스카라 B: 정상 보드를 내리막에 놓았다 (board_id, 놓은 자리, 시각). B 는 이것으로 미리 집는 구간 쪽으로 간다
  track_new      컨베이어 카메라 (스카라 B): 새 보드 추적 (벨트 좌표 s = x - 엔코더, y, yaw)
  sb_pick        스카라 B: 집음 (모듈, 추적 번호, 동시 집기 여부)
  sb_place       스카라 B: 정상 트레이 칸에 놓음
  tray_full      트레이 레인: 정상 트레이 6 칸이 참 -> 로봇 B
  tray_ready     트레이 레인: 빈 트레이가 채우는 자리에 들어옴 -> 스카라 B
  asm_done       로봇 B: 조립체 완성 (Tripler, 보드 3 장)
  zone_lock      작업 구역 잠금 / 풀림 (AMR 블록 등)
"""

import json

LOG = []
_SUBS = {}
_ROS = {"pub": None, "String": None}
_NOW = {"f": lambda: 0.0}


def set_clock(f):
    _NOW["f"] = f


def attach_ros(node):
    """ROS 노드가 있으면 /smt/cell_msgs 로도 낸다"""
    try:
        from std_msgs.msg import String
        _ROS["String"] = String
        _ROS["pub"] = node.create_publisher(String, "/smt/cell_msgs", 50)
    except Exception as e:  # noqa: BLE001
        print(f"[smt_bus] ROS 발행기를 만들지 못했다: {e}")


def subscribe(kind, fn):
    _SUBS.setdefault(kind, []).append(fn)


def publish(sender, kind, **data):
    msg = dict(t=round(float(_NOW["f"]()), 3), sender=sender, kind=kind, **data)
    LOG.append(msg)
    for fn in _SUBS.get(kind, []) + _SUBS.get("*", []):
        fn(msg)
    if _ROS["pub"] is not None:
        m = _ROS["String"]()
        m.data = json.dumps(msg, ensure_ascii=False)
        _ROS["pub"].publish(m)
    return msg


def dump(path):
    with open(path, "w", encoding="utf-8") as f:
        for m in LOG:
            f.write(json.dumps(m, ensure_ascii=False) + "\n")
    return len(LOG)


def counts():
    out = {}
    for m in LOG:
        out[m["kind"]] = out.get(m["kind"], 0) + 1
    return out
