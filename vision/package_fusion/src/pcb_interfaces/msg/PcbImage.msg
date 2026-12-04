# ⑥ /inspection/snapshot  Isaac Sim -> 비전 PC, 웹 (RELIABLE + TRANSIENT_LOCAL, depth 10)
int32 pcb_id
uint8 line_id                # 벨트 번호 1 ~ 3
string board_type            # 보드 종류 (예: picow). 비전이 모델을 고를 때 쓴다
sensor_msgs/Image image      # 색 사진 (rgb8 등)
sensor_msgs/Image depth      # image 와 같은 순간의 깊이: 32FC1 (float32 little endian), 단위 m, image 와 같은 크기로 픽셀 1:1.
                             # 카메라 면에서 물체까지의 수직 거리. 안 보낼 때는 비어 있다 -> 받는 쪽은 depth.width == 0 을 먼저 확인
