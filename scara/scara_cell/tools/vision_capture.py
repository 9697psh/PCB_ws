"""비전 시험용 사진: 카메라 아래 벨트에 보드를 정해진/무작위 자세로 놓고 찍는다. 정답(json)과 같이 저장.
실행: ~/isaacsim/python.sh ~/scara_cell/tools/vision_capture.py --out ~/scara_cell/out/vis --n 6
"""
import argparse, json, math, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
ap = argparse.ArgumentParser(); ap.add_argument("--out", required=True); ap.add_argument("--n", type=int, default=6); ap.add_argument("--seed", type=int, default=0)
args, _ = ap.parse_known_args()
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
import numpy as np, omni.usd
from isaacsim.core.api import World
from isaacsim.core.prims import SingleRigidPrim
import omni.replicator.core as rep
from PIL import Image
import cell_config as C, cell_scene

world = World(stage_units_in_meters=1.0, physics_dt=C.PHYSICS_DT, rendering_dt=C.RENDER_DT)
stage = omni.usd.get_context().get_stage()
world.scene.add_default_ground_plane(z_position=C.FLOOR_Z)
cell_scene.build_all(stage)
rng = np.random.default_rng(args.seed)
out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
rp = rep.create.render_product(C.VISION_CAM_PRIM, C.CAM_RES)
ann = rep.AnnotatorRegistry.get_annotator("rgb"); ann.attach(rp)
gt = []
XC, YC = (C.VIS_ROI_X[0] + C.VIS_ROI_X[1]) / 2, (C.BELT_Y[0] + C.BELT_Y[1]) / 2
xs = np.linspace(XC - 0.15, XC + 0.15, 4)
paths = [f"/World/PCBs/b{i}" for i in range(4)]
for i, p in enumerate(paths):
    cell_scene.add_pcb(stage, p, (xs[i], YC, C.BELT_TOP_Z + 0.002), 0.0)
world.reset()
bodies = []
for p in paths:
    r = SingleRigidPrim(p); r.initialize(); bodies.append(r)
for shot in range(args.n):
    # 같은 보드 4 개를 새 자세로 옮긴다 (첫 장은 0 / 90 / 180 / 270 deg)
    for i, r in enumerate(bodies):
        yaw = math.radians([0, 90, 180, 270][i]) if shot == 0 else math.radians(rng.choice(C.SPAWN_YAW_BASES_DEG) + rng.uniform(-C.SPAWN_YAW_JITTER_DEG, C.SPAWN_YAW_JITTER_DEG))
        pos = np.array([xs[i] + rng.uniform(-0.01, 0.01), YC + rng.uniform(-0.025, 0.025), C.BELT_TOP_Z + C.PCB_BOTTOM_BELOW_ORIGIN + 0.0005])
        r.set_world_pose(position=pos, orientation=np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]))
        r.set_linear_velocity(np.zeros(3)); r.set_angular_velocity(np.zeros(3))
    for _ in range(30):
        world.step(render=False)
    rep.orchestrator.step(rt_subframes=4, pause_timeline=False, delta_time=0.0)
    img = np.asarray(ann.get_data())[:, :, :3]
    Image.fromarray(img).save(out / f"shot_{shot}.png")
    boards = []
    for p, r in zip(paths, bodies):
        pos, q = r.get_world_pose(); w, qx, qy, qz = [float(v) for v in q]
        boards.append(dict(path=p, x=float(pos[0]), y=float(pos[1]), z=float(pos[2]), yaw=math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))))
    gt.append(dict(shot=shot, boards=boards))
    print("[vis] shot", shot, "saved", flush=True)
(out / "gt.json").write_text(json.dumps(gt, indent=1))
app.close()
