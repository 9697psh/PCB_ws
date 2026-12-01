# ⑥ /inspection/snapshot  Isaac Sim -> 비전 PC, 웹 (RELIABLE + TRANSIENT_LOCAL, depth 10)
int32 pcb_id
uint8 line_id                # 벨트 번호 1 ~ 3
string board_type            # 보드 종류 (예: picow). 비전이 모델을 고를 때 쓴다
sensor_msgs/Image image
sensor_msgs/Image depth      # (선택, 2026-11-30 추가. Isaac 쪽 제안) image 와 같은 순간의 깊이: encoding 32FC1, 단위 m,
                             # image 와 크기가 같고 픽셀이 1:1 로 겹친다. header 는 image.header 와 같다.
                             # 깊이를 안 보낼 때는 비어 있다 (depth.width = depth.height = 0) -> 받는 쪽은 비었는지 먼저 확인한다
