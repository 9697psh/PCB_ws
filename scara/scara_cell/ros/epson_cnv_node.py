"""[ROS 2 노드] Epson 컨베이어 트래킹 에뮬레이터 — SPEL+ 공식 예제(RC+ 8.0 Conveyor Tracking "Sample Program")의 흐름을 그대로 따른다

실제 Epson 컨트롤러가 하는 일 (큐 + 엔코더 래치 + 트래킹 동작)을 흉내 내서, 실제 장비로 옮길 SPEL+ 프로그램
(spel/PickParts.prg)과 같은 순서로 동작하는지 시뮬레이션에서 먼저 확인한다. 동작 계산(만날 시각, 따라가기, 놓기)은
scara_picker_node 와 같은 코드를 쓰고, "무엇을 언제 집는가"만 Epson 방식이다.

  Epson (SPEL+)                                         이 노드
  ----------------------------------------------------  -----------------------------------------------------------
  On trigger  (카메라 촬영 + 엔코더 래치)              시뮬레이터의 /conveyor/latch (촬영 순간 엔코더, stamp = 영상)
  Cnv_QueAdd 1, Cnv_Point(1, x, y)                      que_add(): 래치 엔코더 기준 큐 위치로 저장. 이미 있는 부품과
                                                        CNV_QUE_REJECT 안이면 거부 (평균하지 않음)
  Wait Cnv_QueLen(1, CNV_QUELEN_PICKUPAREA) > 0         집는 구역(상류~하류 한계) 안의 부품이 생길 때까지 대기
  Jump Cnv_QueGet(1)                                    큐 맨 앞 (가장 먼저 들어온 = 가장 하류) 부품을 따라가며 접근
  On vacuum : Wait                                      따라가며 흡착 대기 (jump_track)
  Jump P1 (U = 트레이 각도)                             jump_place
  Cnv_QueRemove 1, 0                                    que_remove()
  OnErr 4406 (구역 밖) -> Cnv_QueRemove, EResume       Cnv4406: 끝내기 전에 하류 한계를 넘으면 큐에서 지우고 다음

받는 것 / 내는 것: scara_picker_node 와 같다 (+ /conveyor/latch).
실행: ros/run_nodes.sh epson   (또는 python3 ros/epson_cnv_node.py --ros-args -p use_sim_time:=true)
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import rclpy  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402

import cell_config as C  # noqa: E402
import scara_kin as K  # noqa: E402
import scara_picker_node as base  # noqa: E402
from scara_picker_node import LEAD, Picker  # noqa: E402


class Cnv4406(Exception):
    """Epson 오류 4406: The specified queue data is outside the set area"""


class EpsonCnv(Picker):
    NODE_NAME = "epson_cnv"

    def __init__(self):
        super().__init__()
        self.latches = {}                     # (sec, nanosec) -> 래치 엔코더
        # 비전 PC 쪽 전처리: 같은 부품을 register_after 번 본 뒤 (벨트 좌표로 평균해서) 한 번만 Cnv_QueAdd 한다.
        # 1 = 공식 예제처럼 처음 검출을 바로 등록 (시험 20261203_162733: 처음 검출 오차가 최대 약 1 mm 라 밀봉 실패 11/24)
        self.declare_parameter("register_after", 8)
        self.register_after = int(self.get_parameter("register_after").value)
        self.pending = []                     # 아직 큐에 넣지 않은 부품 (평균 중)
        self.create_subscription(JointState, "/conveyor/latch", self.on_latch, 50)
        self.next_id = 0
        self.stats.update(que_add=0, que_reject=0, err4406=0, downstream=0)
        self.get_logger().info(f"Epson 컨베이어 트래킹 에뮬레이터: 큐 + 엔코더 래치 + Cnv_QueGet 따라가기, 등록 전 평균 {self.register_after} 번")

    # ---------------- 큐 (Cnv_Que*) ----------------
    def on_latch(self, m):
        self.latches[(m.header.stamp.sec, m.header.stamp.nanosec)] = m.position[0]
        if len(self.latches) > 300:
            for k in sorted(self.latches)[:100]:
                del self.latches[k]

    def on_poses(self, msg):
        """비전 결과 -> Cnv_QueAdd 1, Cnv_Point(1, x, y) (+ U).  큐 위치 = x - 래치 엔코더"""
        key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        latch = self.latches.get(key)
        if latch is None:                     # 래치 메시지가 아직 안 왔으면 엔코더 기록에서 보간 (실제 장비라면 래치가 항상 있다)
            latch = self.enc_at(key[0] + key[1] * 1e-9)
            if latch is None:
                return
        for p in msg.poses:
            yaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
            self.observe(p.position.x - latch, p.position.y, yaw)
        # 시야(관심 구역) 끝을 지나는데 아직 덜 본 부품은 지금까지의 평균으로 등록
        t = key[0] + key[1] * 1e-9
        for pd in list(self.pending):
            if pd["s"] + latch > C.VIS_ROI_X[1] - 0.02:
                self.pending.remove(pd)
                self.que_add(pd["s"], pd["y"], pd["yaw"], pd["n"])

    def observe(self, s, y, u):
        """비전 PC 전처리: 이미 큐에 있으면 거부, 평균 중인 부품이면 평균에 더하고, N 번 차면 큐에 등록"""
        if self.register_after <= 1:
            self.que_add(s, y, u)
            return
        for e in self.tracks:
            if not e["done"] and math.hypot(e["s"] - s, e["y"] - y) < C.CNV_QUE_REJECT:
                e["n"] += 1
                self.stats["que_reject"] += 1
                return
        for pd in self.pending:
            if math.hypot(pd["s"] - s, pd["y"] - y) < C.TRACK_MATCH_DIST:
                n = pd["n"]
                pd["s"], pd["y"] = (pd["s"] * n + s) / (n + 1), (pd["y"] * n + y) / (n + 1)
                pd["yaw"] += K.wrap(u - pd["yaw"]) / (n + 1)
                pd["n"] = n + 1
                if pd["n"] >= self.register_after:
                    self.pending.remove(pd)
                    self.que_add(pd["s"], pd["y"], pd["yaw"], pd["n"])
                return
        self.pending.append(dict(s=s, y=y, yaw=u, n=1))

    def que_add(self, s, y, u, n=1):
        for e in self.tracks:
            if not e["done"] and math.hypot(e["s"] - s, e["y"] - y) < C.CNV_QUE_REJECT:
                e["n"] += 1                   # 같은 부품을 다시 본 것: 거부 (위치는 처음 값 그대로)
                self.stats["que_reject"] += 1
                return False
        self.tracks.append(dict(id=self.next_id, s=s, y=y, yaw=u, n=n, claimed=False, done=False))
        self.next_id += 1
        self.stats["que_add"] += 1
        return True

    def x_of(self, e, t):
        return self.predict(e, t)[0]

    def que_len_pickup(self, t):
        """Cnv_QueLen(1, CNV_QUELEN_PICKUPAREA): 집는 구역 안에 있는 큐 항목 수"""
        return sum(1 for e in self.tracks if not e["done"] and C.CNV_UPSTREAM <= self.x_of(e, t) <= C.CNV_DOWNSTREAM)

    def que_get(self, t):
        """Cnv_QueGet(1) = 큐 맨 앞 (가장 먼저 들어온 항목 = 직선 컨베이어에서 가장 하류)"""
        live = [e for e in self.tracks if not e["done"]]
        return live[0] if live else None

    def que_remove(self, e):
        """Cnv_QueRemove 1, 0"""
        e["done"] = True
        self.tracks = [x for x in self.tracks if not x["done"]]

    def purge_downstream(self, t):
        """하류 한계를 넘은 항목 (집으러 가지 못한 것) 은 큐에서 뺀다"""
        for e in list(self.tracks):
            if not e["done"] and not e["claimed"] and self.x_of(e, t) > C.CNV_DOWNSTREAM:
                self.stats["downstream"] += 1
                self.get_logger().warn(f"하류 한계를 지남: 큐 {e['id']} (x {self.x_of(e, t):.3f})")
                self.que_remove(e)

    # ---------------- SPEL+ 프로그램 PickParts 와 같은 흐름 ----------------
    def run(self):
        while self.q_meas is None or not self.enc or self.now() <= 0.0:
            yield
        self.get_logger().info("준비 완료: PickParts 시작 (Cnv_Mode 1,1)")
        while True:
            # WaitParts:  Wait Cnv_QueLen(1, CNV_QUELEN_PICKUPAREA) > 0
            while self.que_len_pickup(self.now()) == 0:
                self.purge_downstream(self.now())
                yield
            e = self.que_get(self.now())
            try:
                # Jump Cnv_QueGet(1): 지금부터 계획. 내려가기·흡착·올라오기를 마치기 전에 하류 한계를 넘으면 4406
                t_s = self.now() + LEAD
                q_s, qd_s = self.cmd_state(t_s)
                plan = self.plan_intercept(e, t_s, q_s)
                if plan is None:
                    raise Cnv4406(f"큐 {e['id']} x {self.x_of(e, t_s):.3f}")
                e["claimed"] = True
                res = yield from self.jump_track(e, plan, t_s, q_s, qd_s)
            except Cnv4406 as err:                     # OnErr: If ErrNum = 4406 Then Cnv_QueRemove 1, 0 : EResume WaitParts
                self.stats["err4406"] += 1
                self.get_logger().warn(f"오류 4406 (구역 밖): {err} -> Cnv_QueRemove")
                self.que_remove(e)
                continue
            if not res["ok"]:                          # 흡착 실패: 진공 끄고 큐에서 지운다
                self.que_remove(e)
                continue
            # Jump P1 (놓는 점, U = 트레이 각도)
            yield from self.wait_until(res["t_lift_end"] - LEAD)
            slot = yield from self.wait_slot()
            yield from self.jump_place(slot, res["rel"], res["bg"], res["t_lift_end"], e["id"])
            self.que_remove(e)                         # Cnv_QueRemove 1, 0


def main():
    rclpy.init()
    node = EpsonCnv()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.get_logger().info(f"끝: {node.stats}")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
