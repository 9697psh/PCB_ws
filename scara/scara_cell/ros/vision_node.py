"""[ROS 2 노드] PCB 비전: 카메라 영상 -> PCB 위치/방향 (월드 좌표)

받는 것
    /camera/color/image_raw     sensor_msgs/Image (rgb8)
    /camera/color/camera_info   sensor_msgs/CameraInfo     내부 파라미터 K
    TF  world <- camera_color_optical_frame               카메라 장착 보정값 (외부 파라미터)
내는 것
    /vision/pcb_poses           geometry_msgs/PoseArray    header.stamp = 촬영 시각, frame_id = world
                                                           position = 보드 원점, orientation = z 축 회전 (yaw: 보드 +y = USB 쪽 방향)
    /tf                         world -> pcb_det_<n>       검출마다 프레임 (RViz 로 보기용, publish_tf 파라미터)
    /vision/debug_image         sensor_msgs/Image          검출 결과를 그린 영상 (debug_every 장마다 1 장)

실제 RealSense 로 바꿔도 이 노드는 그대로 쓴다 (realsense-ros 가 같은 토픽/프레임을 낸다).
실행: ros/run_nodes.sh 가 같이 띄운다.  python3 ros/vision_node.py --ros-args -p use_sim_time:=true
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import Pose, PoseArray, TransformStamped  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402
from tf2_ros import Buffer, TransformListener  # noqa: E402

import cell_config as C  # noqa: E402
import vision  # noqa: E402


class VisionNode(Node):
    def __init__(self):
        super().__init__("pcb_vision")
        self.declare_parameter("plane_z", C.BELT_TOP_Z + C.PCB_BOTTOM_BELOW_ORIGIN + 0.0011)   # 보드 윗면 높이 (m)
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("debug_every", 5)
        self.declare_parameter("debug_dir", "")          # 검출 사진 저장 폴더 (처음 10 장 + 그 뒤 debug_save_every 장마다)
        self.declare_parameter("debug_save_every", 50)
        self.debug_dir = str(self.get_parameter("debug_dir").value)
        self.debug_save_every = int(self.get_parameter("debug_save_every").value)
        self.saved = 0
        if self.debug_dir:
            Path(self.debug_dir).mkdir(parents=True, exist_ok=True)
        self.plane_z = float(self.get_parameter("plane_z").value)
        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.debug_every = int(self.get_parameter("debug_every").value)
        self.K, self.cam, self.n = None, None, 0
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.create_subscription(CameraInfo, "/camera/color/camera_info", self.on_info, 10)
        self.create_subscription(Image, "/camera/color/image_raw", self.on_image, 2)
        self.pub_poses = self.create_publisher(PoseArray, "/vision/pcb_poses", 10)
        self.pub_tf = self.create_publisher(TFMessage, "/tf", 10)
        self.pub_dbg = self.create_publisher(Image, "/vision/debug_image", 2)
        self.get_logger().info("PCB 비전 시작: 영상을 기다린다")

    def on_info(self, msg):
        self.K = list(msg.k)

    def camera_model(self, frame):
        """camera_info 와 TF (world <- 광학 프레임) 로 카메라 모델을 만든다 (한 번만: 고정 카메라)"""
        if self.cam is None and self.K is not None:
            try:
                tf = self.tf_buf.lookup_transform("world", frame, Time())
            except Exception as e:                       # 고정 TF 가 아직 안 왔다
                self.get_logger().warn(f"TF world <- {frame} 없음: {e}", throttle_duration_sec=2.0)
                return None
            r, t = tf.transform.rotation, tf.transform.translation
            self.cam = vision.CameraModel.from_ros(self.K, (r.x, r.y, r.z, r.w), (t.x, t.y, t.z))
            self.get_logger().info(f"카메라 모델 준비: fx {self.K[0]:.1f}, 위치 ({t.x:.3f}, {t.y:.3f}, {t.z:.3f}), "
                                   f"{self.cam.mm_per_pixel(self.plane_z):.2f} mm/화소")
        return self.cam

    def on_image(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t + 0.5 < getattr(self, "_last_t", 0.0):         # 시뮬레이터 재시작: 예전 TF 기록과 충돌하지 않게 새로 만든다
            self.get_logger().warn(f"시각이 뒤로 감 ({self._last_t:.2f} -> {t:.2f} s): TF 버퍼와 카메라 모델을 새로 만든다")
            self.tf_buf = Buffer()
            self.tf_listener = TransformListener(self.tf_buf, self)
            self.cam = None
        self._last_t = t
        cam = self.camera_model(msg.header.frame_id)
        if cam is None:
            return
        img = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.width, 3)
        self.n += 1
        save = bool(self.debug_dir) and (self.saved < 10 or self.n % self.debug_save_every == 0)
        dbg = img.copy() if save or (self.debug_every > 0 and self.n % self.debug_every == 0) else None
        dets = [d for d in vision.detect(img, self.plane_z, cam, debug=dbg) if d["full"]]
        pa = PoseArray()
        pa.header.stamp, pa.header.frame_id = msg.header.stamp, "world"
        tfs = []
        for k, d in enumerate(dets):
            p = Pose()
            p.position.x, p.position.y, p.position.z = d["x"], d["y"], C.BELT_TOP_Z + C.PCB_BOTTOM_BELOW_ORIGIN
            p.orientation.z, p.orientation.w = math.sin(d["yaw"] / 2), math.cos(d["yaw"] / 2)
            pa.poses.append(p)
            if self.publish_tf:
                t = TransformStamped()
                t.header.stamp, t.header.frame_id, t.child_frame_id = msg.header.stamp, "world", f"pcb_det_{k}"
                t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = p.position.x, p.position.y, p.position.z
                t.transform.rotation = p.orientation
                tfs.append(t)
        self.pub_poses.publish(pa)
        if tfs:
            self.pub_tf.publish(TFMessage(transforms=tfs))
        if dbg is not None and save and dets:
            import cv2
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            cv2.imwrite(str(Path(self.debug_dir) / f"vision_{self.n:05d}_t{t:06.2f}.png"), cv2.cvtColor(dbg, cv2.COLOR_RGB2BGR))
            self.saved += 1
        if dbg is not None:
            m = Image()
            m.header = msg.header
            m.height, m.width, m.encoding, m.step = dbg.shape[0], dbg.shape[1], "rgb8", dbg.shape[1] * 3
            m.data = dbg.tobytes()
            self.pub_dbg.publish(m)


def main():
    rclpy.init()
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
