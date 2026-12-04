"""통로 가중치 지도를 Nav2 global costmap 에 주는 노드 둘 (run_nav2.sh 가 켠다)

    ros2 launch nav/lane_filter.launch.py mask:=/.../nav/pcb_factory_v4_lanes.yaml
    lane_mask_server          통로 지도 그림 -> /lane_mask (OccupancyGrid)
    lane_filter_info_server   "이 그림은 비용으로 쓴다" -> /costmap_filter_info
global costmap 의 lane_filter (nav2_params.yaml) 가 둘을 받아 통로 밖 칸의 비용을 올린다.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mask"),
        Node(package="nav2_map_server", executable="map_server", name="lane_mask_server",
             parameters=[{"yaml_filename": LaunchConfiguration("mask"), "topic_name": "/lane_mask", "frame_id": "map"}]),
        Node(package="nav2_map_server", executable="costmap_filter_info_server", name="lane_filter_info_server",
             parameters=[{"type": 0, "filter_info_topic": "/costmap_filter_info", "mask_topic": "/lane_mask",
                          "base": 0.0, "multiplier": 1.0}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_lanes",
             parameters=[{"autostart": True, "node_names": ["lane_mask_server", "lane_filter_info_server"], "bond_timeout": 0.0}]),
    ])
