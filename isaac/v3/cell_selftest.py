"""[Pico W 셀] 자체 점검 (run_scene.py --test 가 부른다)

씬이 시나리오대로 "구동되는지"를 실제로 돌려서 확인한다:
    1) 배치      로봇 / 트레이 / AMR 이 계획한 자리에 있는가
    2) 벨트      보드가 정해진 속도로 실려 오는가
    3) 검사 박스 보드가 박스 가운데에서 멈추고, 카메라에 찍히고, 검출 위치가 실제 위치와 맞고, 벨트가 다시 가는가
    4) 트레이    잠금(부착) 상태에서는 안 움직이고, 풀면(분리) 떨어지며, 다시 잠글 수 있는가
    5) 팔+흡착   보드가 스토퍼 앞(흡착 위치)에 멈추고, 팔이 집어 트레이 포켓 안에 놓는가
    6) AMR       ROS 토픽이 나오고 (검사 사진은 보드마다 1 장씩 /inspection/snapshot 으로 보냈는가) /cmd_vel 로 움직이며, 주행 중 트레이와 보드가 제자리에 있는가
"""

from pathlib import Path

import numpy as np
import omni.usd
from pxr import Gf, Usd, UsdGeom

import cell_config as cfg

DT = 1.0 / 60.0


def world_pose(path):
    """prim 의 월드 위치(np.array 3)와 yaw(deg)"""
    stage = omni.usd.get_context().get_stage()
    m = omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(path))
    pos = np.array(m.ExtractTranslation())
    x_axis = m.TransformDir(Gf.Vec3d(1, 0, 0))
    return pos, float(np.degrees(np.arctan2(x_axis[1], x_axis[0])))


def run(app, world, cell, args, pick_and_place):
    results = []

    def check(name, ok, detail):
        results.append((name, bool(ok)))
        print(f"[selftest] {'PASS' if ok else 'FAIL'}  {name}: {detail}", flush=True)

    def step(seconds=DT):
        for _ in range(max(1, int(round(seconds / DT)))):
            world.step(render=True)

    def run_task(task):
        try:
            for _ in task:
                world.step(render=True)
        except RuntimeError as e:
            print(f"[selftest] 오류: {e}", flush=True)

    # ---------- 사진 (전체 보기 + 가까이 보기) ----------
    cameras = {}
    if args.shots:
        from isaacsim.sensors.camera import Camera

        stage = omni.usd.get_context().get_stage()
        rx, ry = cfg.ROBOT_XY
        bx = cfg.INSPECT_POINT[0]
        extra = {
            "box": (Gf.Vec3d(bx - 0.75, ry + 0.75, 1.65), Gf.Vec3d(bx + 0.05, ry - 0.5, 1.0)),
            "close": (Gf.Vec3d(rx + 0.62, ry + 0.45, 1.75), Gf.Vec3d(rx + 0.0, ry - 0.42, 0.85)),
            "tray": (Gf.Vec3d(rx + 0.30, ry + 0.80, 0.68), Gf.Vec3d(rx, ry + 0.60, 0.40)),
            "top": (Gf.Vec3d(rx - 0.5, ry + 0.2, 6.5), Gf.Vec3d(rx - 0.5, ry + 0.21, 0.0)),
        }
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            for name, (eye, target) in extra.items():
                cam = UsdGeom.Camera.Define(stage, f"/World/Cell/SelftestCamera_{name}")
                cam.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse())
                cam.CreateFocalLengthAttr(18.0)
                cam.CreateClippingRangeAttr(Gf.Vec2f(0.02, 200.0))
        paths = {"overview": cfg.OVERVIEW_CAMERA_PRIM, "gripper": cfg.GRIPPER_CAMERA_PRIM}
        paths.update({name: f"/World/Cell/SelftestCamera_{name}" for name in extra})
        for name, path in paths.items():
            cameras[name] = Camera(prim_path=path, resolution=(1280, 720))
            cameras[name].initialize()
        Path(args.shots).mkdir(parents=True, exist_ok=True)

    def shot(tag, names=("overview", "close")):
        if not cameras:
            return
        from PIL import Image

        step(4 * DT)
        for name in names:
            rgba = cameras[name].get_rgba()
            if rgba is not None and len(rgba):
                Image.fromarray(np.asarray(rgba)[:, :, :3].astype(np.uint8)).save(
                    str(Path(args.shots) / f"{tag}_{name}.png")
                )

    boards = [f"{cfg.PARTS_PRIM}/picow_{i:02d}" for i in range(cfg.PART_COUNT)]

    # ============================================================
    # 1) 배치
    # ============================================================
    x0 = world_pose(boards[0])[0][0] if boards else 0.0
    step(1.0)
    x1 = world_pose(boards[0])[0][0] if boards else 0.0
    base, _ = world_pose(cfg.ROBOT_PRIM + "/base_link")
    expect_base = np.array([cfg.ROBOT_XY[0], cfg.ROBOT_XY[1], cfg.PEDESTAL_HEIGHT])
    check("로봇 받침대 위 고정", np.linalg.norm(base - expect_base) < 0.002, f"base_link {np.round(base, 3)}")
    tcp_err = np.linalg.norm(cell.tcp_position() - np.array(cell.tcp_cmd))
    q_err = np.degrees(np.abs(cell.robot.get_joint_positions()[cell.arm_idx] - cell.q_cmd)).max()
    check("팔 대기 자세 유지", tcp_err < 0.002 and q_err < 0.2,
          f"컵 끝 {np.round(cell.tcp_position(), 3)}, 명령과 차이 {tcp_err * 1000:.2f} mm, 관절 최대 오차 {q_err:.3f} deg")
    seat, _ = cfg.tray_seat_world(cfg.AMR_DOCK)
    tray, _ = world_pose(cfg.TRAY_PRIM)
    check("트레이가 거치대 위", np.linalg.norm(tray - np.array(seat)) < 0.003, f"트레이 {np.round(tray, 4)}")
    reach = np.linalg.norm(tray[:2] - base[:2])
    check("트레이가 팔 닿는 거리", reach < 0.68, f"로봇 축에서 수평 {reach:.3f} m")
    shot("1_start", ("overview", "close", "top"))

    # ============================================================
    # 2) 벨트 속도
    # ============================================================
    if boards:
        speed = (x1 - x0) / 1.0
        check("벨트가 보드를 실어 나름", abs(speed - cfg.BELT_SPEED) < 0.2 * cfg.BELT_SPEED,
              f"보드 속도 {speed:.3f} m/s (설정 {cfg.BELT_SPEED})")

    # ============================================================
    # 3) 검사 박스: 정지 -> 촬영 -> 검출 -> 다시 출발
    # ============================================================
    if boards:
        for _ in range(int(15.0 / DT)):
            if boards[0] in cell.inspection_results:
                break
            step()
        res = cell.inspection_results.get(boards[0], {})
        image = cell.last_inspection_image
        bxy = res.get("board_xy", (0.0, 0.0))
        true_mm = np.array([bxy[0] - cfg.INSPECT_POINT[0], bxy[1] - cfg.INSPECT_POINT[1]]) * 1000.0
        check("검사 박스: 보드가 촬영 위치에 정지", bool(res) and np.abs(true_mm).max() < 4.0,
              f"촬영 위치에서 x {true_mm[0]:+.2f} mm, y {true_mm[1]:+.2f} mm")
        w, h = cfg.INSPECT_CAMERA_RESOLUTION
        ok_image = image is not None and image.shape == (h, w, 3) and 15 < image.mean() < 200 and image.max() > 80
        check("검사 카메라 촬영", ok_image,
              "사진 없음" if image is None else f"사진 {image.shape[1]} x {image.shape[0]}, 평균 밝기 {image.mean():.0f}, 최대 {image.max()}")
        found = bool(res.get("found"))
        seen_mm = np.array(res.get("offset_mm", (999.0, 999.0)))
        size_mm = np.array(res.get("size_px", (0, 0))) * cfg.INSPECT_M_PER_PIXEL * 1000.0
        board_mm = np.array(cfg.BOARD_SIZE[:2]) * 1000.0
        check("검출 위치 / 크기가 실제와 일치", found and np.abs(seen_mm - true_mm).max() < 1.5 and np.abs(size_mm - board_mm).max() < 2.0,
              f"검출 {seen_mm} mm (실제 {np.round(true_mm, 2)}), 크기 {np.round(size_mm, 1)} mm (실제 {board_mm})")
        if cameras and image is not None:
            from PIL import Image

            Image.fromarray(image).save(str(Path(args.shots) / "3_inspect_camera.png"))
        shot("3_inspect", ("box",))
        step(0.5)
        moved = world_pose(boards[0])[0][0] - bxy[0]
        check("검사 뒤 벨트 다시 출발", moved > 0.02, f"검사 후 보드가 {moved * 1000:.0f} mm 더 감")

    # ============================================================
    # 4) 트레이 잠금 / 분리
    # ============================================================
    def tray_offset():
        """트레이가 거치대 자리에서 벗어난 거리 (m). 거치대 prim 의 원점 = 트레이 자리"""
        return float(np.linalg.norm(world_pose(cfg.TRAY_PRIM)[0] - world_pose(cfg.TRAY_MOUNT_PRIM)[0]))

    cell.tray.set_linear_velocity(np.array([0.0, 0.0, 1.0]))      # 위로 툭 쳐 본다
    step(0.1)
    check("잠금 상태: 트레이가 안 떨어짐", tray_offset() < 0.001, f"쳐도 {tray_offset() * 1000:.2f} mm")
    cell.lock_tray(False)
    step(0.2)
    cell.tray.set_linear_velocity(np.array([0.0, 0.0, 1.0]))
    step(0.1)
    lifted = tray_offset()
    check("분리 상태: 트레이가 들림", lifted > 0.02, f"같은 힘에 {lifted * 1000:.1f} mm 뜸")
    step(1.0)
    landed = tray_offset()
    check("분리 상태: 거치대 턱 안에 다시 안착", landed < 0.003, f"떨어진 뒤 자리에서 {landed * 1000:.2f} mm")
    cell.lock_tray(True)
    step(0.5)
    check("다시 잠금", tray_offset() < 0.001, f"자리에서 {tray_offset() * 1000:.2f} mm")

    # ============================================================
    # 5) 스토퍼 앞 정지 + 팔/흡착으로 트레이에 옮기기
    # ============================================================
    placed = []
    if boards:
        for _ in range(int(30.0 / DT)):
            pos, _ = world_pose(boards[0])
            if abs(pos[0] - cfg.PICK_POINT[0]) < 0.003:
                break
            step()
        step(0.5)
        pos, yaw = world_pose(boards[0])
        d = pos - np.array([cfg.PICK_POINT[0], cfg.PICK_POINT[1], cfg.PICK_POINT[2] - cfg.BOARD_SIZE[2] / 2])
        check("보드가 스토퍼 앞에 정지", np.abs(d).max() < 0.003 and abs(yaw) < 3.0,
              f"흡착 위치와의 차이 {np.round(d * 1000, 2)} mm, yaw {yaw:.2f} deg")
        shot("2_at_stopper", ("close",))

        for i, pocket in enumerate(["pocket_0_0", "pocket_1_4"][: len(boards)]):
            cell.last_ok = False
            task = pick_and_place(cell, pocket)
            frames = 0
            try:
                for _ in task:
                    world.step(render=True)
                    frames += 1
                    if i == 0 and frames in (int(3.2 / DT), int(8.6 / DT)):
                        shot(f"3_pick_place_{frames}", ("close", "tray", "gripper"))
            except RuntimeError as e:
                cell.last_result = str(e)
            check(f"집어서 {pocket} 에 놓기", cell.last_ok, cell.last_result)
            if cell.last_ok:
                placed.append((boards[i], pocket))
        shot("4_placed", ("overview", "close", "tray"))
        seen = [b for b in boards if cell.inspection_results.get(b, {}).get("found")]
        check("모든 보드가 검사를 거침", len(seen) == len(boards), f"검출된 보드 {len(seen)} / {len(boards)}")

    def boards_in_pockets():
        worst = 0.0
        for board, pocket in placed:
            err = world_pose(board)[0] - cell.pocket_position(pocket)
            worst = max(worst, abs(err[0]), abs(err[1]))
        return worst

    # ============================================================
    # 6) AMR: ROS 토픽 + /cmd_vel 주행
    # ============================================================
    if args.no_ros:
        print("[selftest] --no-ros: AMR 점검은 건너뜀", flush=True)
    else:
        import rclpy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import LaserScan
        from tf2_msgs.msg import TFMessage

        if not rclpy.ok():
            rclpy.init()
        node = rclpy.create_node("picow_cell_selftest")
        count = {"clock": 0, "odom": 0, "front_scan": 0, "back_scan": 0, "tf": 0}
        last = {}

        def counter(key):
            def cb(msg):
                count[key] += 1
                last[key] = msg
            return cb

        node.create_subscription(Clock, "/clock", counter("clock"), 10)
        node.create_subscription(Odometry, "/chassis/odom", counter("odom"), 10)
        node.create_subscription(LaserScan, "/front_2d_lidar/scan", counter("front_scan"), 10)
        node.create_subscription(LaserScan, "/back_2d_lidar/scan", counter("back_scan"), 10)
        node.create_subscription(TFMessage, "/tf", counter("tf"), 10)
        cmd_pub = node.create_publisher(Twist, "/cmd_vel", 10)

        def drive(linear, angular, seconds):
            msg = Twist()
            msg.linear.x, msg.angular.z = float(linear), float(angular)
            worst = 0.0
            for _ in range(int(seconds / DT)):
                cmd_pub.publish(msg)
                world.step(render=True)
                rclpy.spin_once(node, timeout_sec=0.0)
                worst = max(worst, tray_offset())
            return worst

        drive(0.0, 0.0, 1.5)                                      # 토픽이 나오는지 먼저 본다
        check("ROS 토픽 발행", all(v > 0 for v in count.values()), f"받은 메시지 수 {count}")
        # 검사 사진: 찍을 때마다 1 장씩 /inspection/snapshot (PcbImage) 로 보낸다 (run_scene.TeamLink)
        link = getattr(cell.on_inspected, "__self__", None)
        if link is not None:
            m = link.last_snapshot
            ok_img = m is not None and (m.image.width, m.image.height) == tuple(cfg.INSPECT_CAMERA_RESOLUTION) \
                and m.image.encoding == "rgb8"
            check("검사 사진 ROS 송신 (보드마다 1 장)", ok_img and link.snapshots == len(cell.inspection_results),
                  f"{cfg.TOPIC_SNAPSHOT}: 보낸 사진 {link.snapshots} 장 / 찍은 보드 {len(cell.inspection_results)} 개, "
                  + (f"{m.image.width} x {m.image.height}, {m.image.encoding}, pcb_id {m.pcb_id}" if m else "사진 없음"))
        for key, prim_name in [("front_scan", "Lidar_Front"), ("back_scan", "Lidar_Rear")]:
            if key not in last:
                continue
            scan = last[key]
            ranges = np.array(scan.ranges)
            angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
            valid = np.isfinite(ranges) & (ranges > 0.05)
            # 스캔 점을 월드 좌표로 바꿔서, 트레이 거치대 자리(반경 12 cm)에 찍힌 점이 있는지 본다
            #   (iw_hub 라이다는 원본 예제에서도 자기 몸 모서리를 0.40 m 거리에 본다. 그건 정상이라 따지지 않는다)
            stage = omni.usd.get_context().get_stage()
            m = omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(f"{cfg.AMR_PRIM}/chassis/{prim_name}/RPLidar_S2E"))
            mount_xy = world_pose(cfg.TRAY_MOUNT_PRIM)[0][:2]
            on_mount = 0
            for r, ang in zip(ranges[valid], angles[valid]):
                hit = m.Transform(Gf.Vec3d(float(r * np.cos(ang)), float(r * np.sin(ang)), 0.0))
                on_mount += int(np.hypot(hit[0] - mount_xy[0], hit[1] - mount_xy[1]) < 0.12)
            check(f"{prim_name}: 거치대가 라이다에 잡히지 않음", valid.sum() > 0 and on_mount == 0,
                  f"거치대 자리에 찍힌 점 {on_mount}개 / 전체 {int(valid.sum())}개, 최소 거리 {ranges[valid].min():.2f} m")

        # (가) 잠근 채 직진
        start, _ = world_pose(cfg.AMR_BASE_LINK_PRIM)
        worst = drive(0.4, 0.0, 3.0)
        worst = max(worst, drive(0.0, 0.0, 1.5))
        end, yaw = world_pose(cfg.AMR_BASE_LINK_PRIM)
        moved = end - start
        check("/cmd_vel 직진", 0.8 < moved[0] < 1.4 and abs(moved[1]) < 0.05,
              f"3 초 동안 x {moved[0]:+.2f} m, y {moved[1]:+.3f} m (명령 0.4 m/s)")
        check("주행 중 트레이 고정 (잠금)", worst < 0.001, f"자리에서 최대 {worst * 1000:.2f} mm")
        if placed:
            check("주행 후 보드가 포켓 안", boards_in_pockets() < 0.002, f"포켓 중심에서 최대 {boards_in_pockets() * 1000:.2f} mm")
        shot("5_after_drive", ("overview",))

        # (나) 잠금을 풀고 제자리 회전 + 후진: 턱만으로 버티는지
        cell.lock_tray(False)
        _, yaw0 = world_pose(cfg.AMR_BASE_LINK_PRIM)
        worst = drive(0.0, 0.6, 2.0)
        worst = max(worst, drive(-0.3, 0.0, 2.0), drive(0.0, 0.0, 1.5))
        _, yaw1 = world_pose(cfg.AMR_BASE_LINK_PRIM)
        turned = (yaw1 - yaw0 + 180.0) % 360.0 - 180.0
        check("/cmd_vel 회전", 40.0 < turned < 85.0, f"2 초 동안 {turned:+.1f} deg (명령 0.6 rad/s = 68.8 deg)")
        check("주행 중 트레이 유지 (분리 상태, 턱만)", worst < 0.004, f"자리에서 최대 {worst * 1000:.2f} mm")
        cell.lock_tray(True)
        drive(0.0, 0.0, 0.5)
        if "odom" in last:
            p = last["odom"].pose.pose.position
            check("오도메트리", abs(p.x) > 0.3, f"/chassis/odom 위치 ({p.x:.2f}, {p.y:.2f})")
        node.destroy_node()

    failed = [name for name, ok in results if not ok]
    print(f"[selftest] 결과: {len(results) - len(failed)}/{len(results)} PASS"
          + (f", 실패: {failed}" if failed else ""), flush=True)
    return not failed
