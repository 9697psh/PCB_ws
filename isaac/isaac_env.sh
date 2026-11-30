# Isaac Sim 셀을 실행하기 전에 source 한다 (isaac_ros 대신). ros_set(/opt/ros/jazzy) 은 하지 말 것
#   source ~/pcb_ws/isaac/isaac_env.sh
# 하는 일: Isaac 내장 ROS2 bridge 라이브러리 + Python 3.11 용으로 빌드한 pcb_interfaces 를 경로에 넣는다

_PCB_WS="$HOME/pcb_ws"
for _lib in "$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib" "$_PCB_WS/install_isaac/pcb_interfaces/lib"; do
    case ":$LD_LIBRARY_PATH:" in
        *":$_lib:"*) ;;
        *) export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}$_lib" ;;
    esac
done
if [ ! -d "$_PCB_WS/install_isaac/pcb_interfaces" ]; then
    echo "pcb_interfaces (Python 3.11) 가 아직 없습니다: bash $_PCB_WS/isaac/build_interfaces_isaac.sh"
fi
echo "Isaac 셀 환경 준비됨 (ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0})"
unset _PCB_WS _lib
