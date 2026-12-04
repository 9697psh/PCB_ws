string state                 # IDLE, RUNNING, WAIT_AMR, DONE, STOPPED, ERROR, ESTOP
int32 target_count
int32 processed
int32[4] label_counts        # 라벨별 수: 0 정상, 1 폐기(파손), 2 수리(누락), 3 수리(조립불량)
int32[4] tray_counts         # 라벨 번호 칸: 0 / 2 / 3 = AMR 트레이, 1 = 폐기 상자
int32 tray_capacity
int32 current_pcb_id         # 0 = 없음
int8 current_label           # -1 = 아직 판정 전
float32 current_confidence
string current_stage
string robot_stage
string current_board_type
uint8 current_line_id        # 0 = 없음
LineStatus[] lines           # 벨트마다 하나
bool estop                   # 긴급 정지 중
int32 job_id                 # 지금(마지막) 작업 번호. 이력: 웹 history.html#job=<번호>
EquipmentAlert[] alerts      # 설비 점검 경고 (같은 벨트 불량 누적, 구동 동안)
