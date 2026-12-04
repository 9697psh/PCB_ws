# 설비 점검 경고: 같은 벨트에서 불량(종류 무관)이 쌓임 (CellStatus.alerts 에 실린다)
int32 alert_id
uint8 line_id                # 이 벨트
int32 count                  # 이 벨트 불량 수 (마지막 확인 뒤부터)
int32[4] label_counts        # 그중 결함별 수 (0 정상 칸은 항상 0, 1 폐기(파손), 2 수리(누락), 3 수리(조립불량))
int32[] pcb_ids              # 불량이 나온 PCB
string time                  # 경고가 처음 뜬 시각 (HH:MM:SS)
string message               # 사람이 읽는 한 줄
bool acknowledged            # 작업자가 확인함 (⑱ /cell/alert_ack). 확인하면 그 벨트는 0 부터 다시 센다
