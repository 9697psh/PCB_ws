from glob import glob

from setuptools import find_packages, setup

package_name = "pcb_inspection_ros"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        # 모델 가중치도 같이 설치 → install/pcb_inspection_ros/share/pcb_inspection_ros/weights/
        #   weights/ 를 패키지 맨 위(weights/) 또는 코드 폴더(pcb_inspection_ros/weights/) 어디에 둬도 된다
        ("share/" + package_name + "/weights",
         glob("weights/*.pt") + glob(package_name + "/weights/*.pt")
         + glob("weights/*.png") + glob(package_name + "/weights/*.png")),   # 위치 맞추기 기준 사진
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="rokey",
    maintainer_email="rokey@todo.todo",
    description="비전 PC 판정 노드: /inspection/snapshot (PcbImage) → PatchCore → YOLO → /vision/result (PcbResult)",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            # ros2 run pcb_inspection_ros inspection_node
            "inspection_node = pcb_inspection_ros.inspection_node:main",
        ],
    },
)
