# ⑥ /inspection/snapshot  Isaac Sim -> 비전 PC, 웹 (RELIABLE + TRANSIENT_LOCAL, depth 10)
int32 pcb_id
uint8 line_id                # 벨트 번호 1 ~ 3
string board_type            # 보드 종류 (예: picow). 비전이 모델을 고를 때 쓴다
sensor_msgs/Image image
