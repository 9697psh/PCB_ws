#!/bin/bash
# pcb_interfaces 를 Isaac Sim 내장 Python 3.11 용으로 빌드한다 -> ~/pcb_ws/install_isaac
# (시스템 ROS Jazzy 는 Python 3.12 라서, 보통 빌드(install/) 는 Isaac 안에서 import 되지 않는다)
# 정의 파일(msg / srv / action)을 고치면 보통 빌드와 이것을 둘 다 다시 한다:
#   cd ~/pcb_ws && colcon build                     # 다른 노드용 (Python 3.12)
#   bash ~/pcb_ws/isaac/build_interfaces_isaac.sh   # Isaac 용 (Python 3.11)
set -e
WS="$HOME/pcb_ws"
IPY="$HOME/isaacsim/kit/python/bin/python3"
NUMPY_INC=$(ls -d "$HOME"/isaacsim/extscache/omni.kit.pip_archive-*/pip_prebundle/numpy/core/include | head -1)

source /opt/ros/jazzy/setup.bash
# 코드 생성기(rosidl, lark, empy)는 순수 파이썬이라 3.11 로도 돈다
export PYTHONPATH=/opt/ros/jazzy/lib/python3.12/site-packages:/usr/lib/python3/dist-packages
export LD_LIBRARY_PATH="$HOME/isaacsim/kit/python/lib:$LD_LIBRARY_PATH"

cd "$WS"
rm -rf build_isaac install_isaac
colcon build --packages-select pcb_interfaces --build-base build_isaac --install-base install_isaac \
    --cmake-args -DPython3_EXECUTABLE="$IPY" \
                 -DPython3_INCLUDE_DIR="$HOME/isaacsim/kit/python/include/python3.11" \
                 -DPython3_NumPy_INCLUDE_DIR="$NUMPY_INC" \
                 -DPython3_FIND_STRATEGY=LOCATION
echo "완료: $WS/install_isaac (source ~/pcb_ws/isaac/isaac_env.sh 후 isaac_python 으로 실행)"
