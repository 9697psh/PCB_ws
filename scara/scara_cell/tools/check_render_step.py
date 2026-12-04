"""화면 모드 버그 확인: world.step(render=True/False) 한 번에 물리가 얼마나 진행되는가 (벨트 위 PCB 이동 거리로 잰다)
실행: ~/isaacsim/python.sh ~/scara_cell/tools/check_render_step.py OUT.json"""
import json, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
import numpy as np, omni.usd
from isaacsim.core.api import World
from isaacsim.core.prims import SingleRigidPrim
import cell_config as C, cell_scene
world = World(stage_units_in_meters=1.0, physics_dt=C.PHYSICS_DT, rendering_dt=C.RENDER_DT)
stage = omni.usd.get_context().get_stage()
world.scene.add_default_ground_plane(z_position=C.FLOOR_Z)
cell_scene.build_all(stage)
cell_scene.add_pcb(stage, "/World/PCBs/probe", (-0.70, -0.215, C.BELT_TOP_Z + 0.001), 0.0)
world.reset()
r = SingleRigidPrim("/World/PCBs/probe"); r.initialize()
for _ in range(120): world.step(render=False)          # 벨트 속도에 올라타게
res = {}
for mode in (False, True):
    x0 = float(r.get_world_pose()[0][0]); t0 = world.current_time
    N = 120
    for _ in range(N): world.step(render=mode)
    x1 = float(r.get_world_pose()[0][0]); t1 = world.current_time
    res[f"render={mode}"] = dict(loops=N, clock_assumed_s=round(N * C.PHYSICS_DT, 4), sim_time_advanced_s=round(t1 - t0, 4),
                                 pcb_moved_m=round(x1 - x0, 4), expected_by_clock_m=round(N * C.PHYSICS_DT * C.BELT_SPEED, 4))
    print("[check]", mode, res[f"render={mode}"], flush=True)
Path(sys.argv[1]).write_text(json.dumps(res, indent=1))
app.close()
