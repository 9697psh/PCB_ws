# CellStatus.lines 의 한 칸: 벨트 하나의 상태
uint8 line_id
bool belt_running            # 구간 하나라도 돌면 true
bool[3] zone_running         # MAIN, PICK, BRANCH
int32 current_pcb_id         # 0 = 없음
string board_type
string stage                 # current_stage 와 같은 글자
