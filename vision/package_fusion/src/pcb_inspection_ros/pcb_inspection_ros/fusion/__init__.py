"""세그(YOLO) + 깊이 융합 판정 코드 (fusion_model.pt 를 읽는 쪽)

~/share/picow_cell_smt_20261201/ 의 vision_fusion.py, vision_depth.py, vision_patch_yolo.py 를
2026-12-01 에 고치지 않고 그대로 복사했다 (모델을 만든 코드와 같은 판정이 나오게).
원본이 바뀌면 다시 복사한다. ROS 쪽 연결은 ../fusion_judge.py.
세 파일은 서로를 'import vision_depth' 처럼 부르므로, 쓰는 쪽에서 이 폴더를 sys.path 에 넣는다.
"""
