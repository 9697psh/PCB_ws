# ⑮ /conveyor/route  cell_manager -> Isaac Sim: 분기에서 이 PCB 를 어느 쪽으로
uint8 ROUTE_BRANCH=0         # 정상: 분기 벨트로 -> 정상 트레이
uint8 ROUTE_PICK=1           # 불량: 로봇팔 앞으로
int32 pcb_id
uint8 line_id
uint8 route
uint8 label                  # 판정 (기록용)
