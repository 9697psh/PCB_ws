"""[Pico W 셀] 정상 보드만 벨트에 올려서 실행 (YOLO 촬영용)

PicoW_normal.step 하나뿐이라 벨트 위 3 개가 모두 같은 보드다.
보드가 검사 박스 가운데에 오면 벨트가 서고, 박스 카메라가 찍은 사진이 captures/normal/ 에 png 로 저장된다.
(나머지 동작은 run_scene.py 와 같다. 이 파일은 옵션만 정해서 run_scene.py 를 실행한다)

먼저 한 번: isaac_python build_pcb_assets.py      (STEP -> USD 변환)

실행 (새 터미널, ros_set 하지 말 것):
    isaac_ros
    cd ~/pcb_ws/isaac/picow_cell
    isaac_python run_normal.py                              # 화면으로 보면서
    isaac_python run_normal.py --headless --quit-when-inspected   # 화면 없이 3 개를 찍고 종료
    isaac_python run_normal.py --amr-at-dock --demo         # 찍은 뒤 팔이 트레이로 옮기는 것까지
    isaac_python run_normal.py --variants 2,3,1             # 올릴 보드 번호를 바꿔서
run_scene.py 의 다른 옵션(--no-ros 등)도 그대로 붙여 쓸 수 있다. 뒤에 직접 준 옵션이 아래 기본값보다 우선한다.
"""

import runpy
import sys
from pathlib import Path

PCB_KIND = "normal"                      # 보드 종류 (cell_config.PCB_KINDS)
VARIANTS = "1"                  # 벨트에 올릴 보드 번호. 정상은 1 번 하나뿐이다 (3 개 모두 같은 보드가 올라간다)
SAVE_DIR = "captures/normal"             # 검사 사진을 저장할 폴더 (이 파일이 있는 폴더 기준)

HERE = Path(__file__).resolve().parent
sys.argv = [sys.argv[0], "--pcb", PCB_KIND, "--variants", VARIANTS, "--save-images", str(HERE / SAVE_DIR)] + sys.argv[1:]
runpy.run_path(str(HERE / "run_scene.py"), run_name="__main__")
