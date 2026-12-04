"""[Pico W 셀] 데모 녹화 (run_scene.py --record DIR 가 부른다)

찍는 내용: 벨트가 보드를 실어 온다 -> 검사 박스에서 멈춰 찍힌다 -> 팔이 집어 트레이에 담는다 (보드 수만큼)
           -> AMR 이 트레이를 싣고 떠난다 (/cmd_vel)
결과:      DIR/picow_cell_demo.mp4   왼쪽 전체 보기 (왼쪽 위 작은 화면 = 검사 박스 카메라), 오른쪽 위 컨베이어, 오른쪽 아래 트레이
           DIR/picow_cell_demo.gif   같은 화면을 2 배속 / 작게
           DIR/frames/               원본 사진 (지워도 된다)
ffmpeg 가 없으면 사진만 남는다.
"""

import os
import shutil
import subprocess
from pathlib import Path

import numpy as np
import omni.usd
from PIL import Image
from pxr import Gf, Usd, UsdGeom

import cell_config as cfg

FPS = 30                    # 영상 프레임 수 (물리는 60 Hz -> 두 걸음에 한 장)
DRIVE_SPEED = 0.4           # 마지막에 AMR 이 떠나는 속도 (m/s)
DRIVE_SECONDS = 5.0


def run(app, world, cell, args, demo):
    from isaacsim.sensors.camera import Camera

    out = Path(args.record).resolve()
    frames = out / "frames"
    if frames.exists():
        shutil.rmtree(frames)
    stage = omni.usd.get_context().get_stage()
    rx, ry = cfg.ROBOT_XY

    # ---------- 카메라 3 대 (session layer 에만 만든다 -> 씬 파일은 그대로) ----------
    views = {   # 이름: (눈 위치, 바라보는 점, 해상도)
        "wide": (Gf.Vec3d(rx + 2.5, ry + 2.9, 2.5), Gf.Vec3d(rx - 0.1, ry + 0.25, 0.55), (1280, 720)),
        "belt": (Gf.Vec3d(rx + 0.62, ry + 0.45, 1.75), Gf.Vec3d(rx + 0.0, ry - 0.42, 0.85), (640, 360)),
        "tray": (Gf.Vec3d(rx + 0.30, ry + 0.80, 0.68), Gf.Vec3d(rx, ry + 0.60, 0.40), (640, 360)),
    }
    cameras = {}
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for name, (eye, target, _) in views.items():
            cam = UsdGeom.Camera.Define(stage, f"{cfg.CELL_PRIM}/RecordCamera_{name}")
            cam.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse())
            cam.CreateFocalLengthAttr(18.0)
            cam.CreateClippingRangeAttr(Gf.Vec2f(0.02, 200.0))
    for name, (_, _, resolution) in views.items():
        cameras[name] = Camera(prim_path=f"{cfg.CELL_PRIM}/RecordCamera_{name}", resolution=resolution)
        cameras[name].initialize()
        (frames / name).mkdir(parents=True)
    (frames / "inspect").mkdir(parents=True)                      # 검사 박스 카메라 (PicowCell 이 이미 갖고 있다)

    count = {"step": 0, "frame": 0}

    def step():
        """시뮬레이션 한 걸음. 두 걸음마다 카메라 3 대의 사진을 저장한다"""
        world.step(render=True)
        count["step"] += 1
        if count["step"] % round(1.0 / (FPS * world.get_physics_dt())):
            return
        images = {"inspect": cell.inspection_image()}
        for name, camera in cameras.items():
            rgba = camera.get_rgba()
            images[name] = None if rgba is None or not len(rgba) else np.asarray(rgba)[:, :, :3].astype(np.uint8)
        if any(image is None for image in images.values()):
            return                                                # 렌더러가 아직 준비 중
        for name, image in images.items():
            Image.fromarray(image).save(str(frames / name / f"{count['frame']:05d}.jpg"), quality=92)
        count["frame"] += 1

    # ---------- 1) 팔 데모 ----------
    try:
        for _ in demo(cell):
            step()
    except RuntimeError as e:
        print(f"[record] 데모 오류: {e}", flush=True)

    # ---------- 2) AMR 이 트레이를 싣고 떠난다 ----------
    if args.no_ros:
        print("[record] --no-ros: AMR 주행 장면은 건너뜀", flush=True)
        for _ in range(60):
            step()
    else:
        import rclpy
        from geometry_msgs.msg import Twist

        if not rclpy.ok():
            rclpy.init()
        node = rclpy.create_node("picow_cell_record")
        cmd_pub = node.create_publisher(Twist, "/cmd_vel", 10)
        for speed, seconds in [(0.0, 1.0), (DRIVE_SPEED, DRIVE_SECONDS), (0.0, 1.0)]:
            msg = Twist()
            msg.linear.x = speed
            for _ in range(int(seconds / world.get_physics_dt())):
                cmd_pub.publish(msg)
                step()
        node.destroy_node()
    print(f"[record] 사진 {count['frame']} 장 x 카메라 {len(cameras) + 1} 대: {frames}", flush=True)

    # ---------- 3) 영상 만들기 ----------
    ffmpeg = shutil.which("ffmpeg")
    if not ffmpeg or not count["frame"]:
        print("[record] ffmpeg 가 없어서 사진만 남겼습니다", flush=True)
        return
    env = {k: v for k, v in os.environ.items() if k not in ("LD_LIBRARY_PATH", "PYTHONPATH", "PYTHONHOME")}
    mp4, gif = out / "picow_cell_demo.mp4", out / "picow_cell_demo.gif"
    inputs = []
    for name in ("wide", "belt", "tray", "inspect"):
        inputs += ["-framerate", str(FPS), "-i", str(frames / name / "%05d.jpg")]
    layout = (                                                    # 왼쪽 전체(+검사 카메라 작은 화면) | 오른쪽 위 컨베이어 / 아래 트레이
        "[3:v]scale=352:264,pad=360:272:4:4:color=white[small];[0:v][small]overlay=16:16[left];"
        "[1:v][2:v]vstack[right];[left][right]hstack[v]"
    )
    jobs = [
        [ffmpeg, "-y", *inputs, "-filter_complex", layout, "-map", "[v]",
         "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "22", str(mp4)],
        [ffmpeg, "-y", "-i", str(mp4), "-filter_complex",
         "setpts=PTS/2,fps=12,scale=800:-2:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];[b][p]paletteuse=dither=bayer",
         str(gif)],
    ]
    for job in jobs:
        done = subprocess.run(job, env=env, capture_output=True, text=True)
        if done.returncode:
            print(f"[record] ffmpeg 실패: {done.stderr[-400:]}", flush=True)
            return
    print(f"[record] 영상: {mp4}\n[record] GIF:  {gif}", flush=True)
